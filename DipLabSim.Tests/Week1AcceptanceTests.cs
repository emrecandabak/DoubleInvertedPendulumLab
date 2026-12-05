using System;
using System.IO;
using System.Linq;
using System.Runtime.ExceptionServices;
using System.Threading;
using DipLabSim.Core;
using DipLabSim.Physics;
using DipLabSim.UI.ViewModels;
using DipLabSim.UI.Views;
using Xunit;

namespace DipLabSim.Tests;

public class UiAcceptanceTests
{
    // FactAttribute alone does not select STA. Every WPF integration assertion runs
    // on a real STA thread and rethrows failures on the xUnit test thread.
    private static void Sta(Action action)
    {
        Exception? failure = null;
        var thread = new Thread(() => { try { action(); } catch (Exception ex) { failure = ex; } });
        thread.SetApartmentState(ApartmentState.STA);
        thread.Start(); thread.Join();
        if (failure != null) ExceptionDispatchInfo.Capture(failure).Throw();
    }
    [Fact]
    public void ModelsShareParametersWhenSwitching() => Sta(() =>
    {
        using var vm = new MainViewModel();
        Assert.IsType<NonlinearEulerLagrangePlant>(vm.CurrentPlant);
        vm.CurrentPlant.SetParameter("L1", 0.7);
        vm.CurrentPlant.SetParameter("l1", 0.3);
        vm.CurrentPlant.SetParameter("b", 0.2);
        vm.CurrentPlant = vm.AvailablePlants[1];
        Assert.IsType<NewtonEulerPlant>(vm.CurrentPlant);
        Assert.Equal(0.7, vm.L1);
        Assert.Equal(0.3, vm.CurrentPlant.GetParameter("l1"));
        Assert.Equal(0.2, vm.CurrentPlant.GetParameter("b"));
        Assert.Equal(vm.CurrentPlant.GetParameterDescriptors().Count, vm.ParameterItems.Count);
    });
    [Fact]
    public void FourSolversAndBothDisturbanceTargetsAreAvailable() => Sta(() =>
    {
        using var vm = new MainViewModel();
        Assert.Equal(4, vm.AvailableSolvers.Count);
        Assert.IsType<Rk4Solver>(vm.SelectedSolver);
        Assert.Contains(DisturbanceTarget.LowerLinkTip, vm.DisturbanceTargets);
        Assert.Contains(DisturbanceTarget.UpperLinkTip, vm.DisturbanceTargets);
        vm.SelectedSolver = vm.AvailableSolvers[3];
        vm.SelectedStep = 0.002;
        Assert.True(vm.IsPaused);
    });
    [Fact]
    public void PresetsResetStateAndTime() => Sta(() =>
    {
        using var vm = new MainViewModel();
        vm.SetHangingPresetCommand.Execute(null);
        Assert.Equal(Math.PI, vm.CurrentState.Theta1);
        Assert.Equal(Math.PI, vm.CurrentState.Theta2);
        vm.SetUprightPresetCommand.Execute(null);
        Assert.Equal(PendulumState.Zero, vm.CurrentState);
        vm.SetPerturbedPresetCommand.Execute(null);
        Assert.Equal(0.05, vm.CurrentState.Theta1);
        vm.ManualCartForce = 4;
        vm.ResetSimulationCommand.Execute(null);
        Assert.Equal(0, vm.ManualCartForce);
        Assert.Equal(0, vm.CurrentState.Time);
    });
    [Fact]
    public void ParameterEditsRespectGeometryAndRejectNonFiniteInput() => Sta(() =>
    {
        using var vm = new MainViewModel();
        var length = vm.ParameterItems.First(p => p.Key == "L1");
        var com = vm.ParameterItems.First(p => p.Key == "l1");
        length.ValueString = "0.1";
        Assert.Equal(0.1, vm.L1);
        Assert.Equal(0.1, com.Value);
        com.Value = 999;
        Assert.Equal(0.1, com.Value);
        length.ValueString = "NaN";
        Assert.Equal(0.1, length.Value);
    });
    [Fact]
    public void CartForceSliderOnlySetsForceForButtonsAndDoesNotApplyDirectly() => Sta(() =>
    {
        using var vm = new MainViewModel();
        Assert.Equal(5, vm.CartForce);
        Assert.Equal(0, vm.ManualCartForce);
        vm.CartForce = 12;
        Assert.Equal(0, vm.ManualCartForce);

        vm.CartLeftCommand.Execute(null);
        Assert.Equal(-12, vm.ManualCartForce);

        vm.CartRightCommand.Execute(null);
        Assert.Equal(12, vm.ManualCartForce);

        vm.StopCartForceCommand.Execute(null);
        Assert.Equal(0, vm.ManualCartForce);
    });
    [Fact]
    public void MomentaryCartForceCommandsRequireRunningAndApplyPulse() => Sta(() =>
    {
        using var vm = new MainViewModel();
        vm.PulseCartLeftCommand.Execute(null);
        Assert.Contains("Press Play", vm.StatusMessage);
        vm.TogglePlayPauseCommand.Execute(null);
        Assert.True(vm.IsRunning);
        vm.PulseCartLeftCommand.Execute(null);
        Assert.Contains("Momentary cart force", vm.StatusMessage);
        vm.PulseCartLeftCommand.Execute(null);
        Assert.Contains("Momentary cart force", vm.StatusMessage);
        vm.PulseCartRightCommand.Execute(null);
        Assert.Contains("Momentary cart force", vm.StatusMessage);
    });
    [Fact]
    public void IntegratedLqrAndCascadePidControllersAreSelectableAndConfigurable() => Sta(() =>
    {
        using var vm = new MainViewModel();
        Assert.Equal(4, vm.AvailableControllers.Count);
        Assert.Contains(vm.AvailableControllers, c => c is LqrController);
        Assert.Contains(vm.AvailableControllers, c => c is CascadePidController);
        Assert.Contains(vm.AvailableControllers, c => c is SwingUpSupervisorController);
        Assert.Contains(vm.AvailableControllers, c => c is OpenLoopController);

        Assert.IsType<LqrController>(vm.SelectedController);
        Assert.True(vm.HasControllerParameters);
        var qx = vm.ControllerParameterItems.First(p => p.Key == "Qx");
        double defaultQx = qx.Value;
        qx.Value = 25.0;
        Assert.Equal(25.0, vm.SelectedController.GetParameter("Qx"));
        vm.ResetControllerParametersToDefaultCommand.Execute(null);
        Assert.Equal(defaultQx, qx.Value);

        vm.SelectedController = vm.AvailableControllers.First(c => c is CascadePidController);
        Assert.True(vm.HasControllerParameters);
        Assert.Contains(vm.ControllerParameterItems, p => p.Key == "KpX");
        Assert.Contains(vm.ControllerParameterItems, p => p.Key == "Kp2");
        Assert.Contains(vm.ControllerParameterItems, p => p.Key == "Kp1");

        double defaultKp1 = vm.ControllerParameterItems.First(p => p.Key == "Kp1").Value;
        vm.CurrentPlant.SetParameter("M", 3.0);
        vm.AutoCalculateControllerParametersCommand.Execute(null);
        double updatedKp1 = vm.ControllerParameterItems.First(p => p.Key == "Kp1").Value;
        Assert.NotEqual(defaultKp1, updatedKp1);

        vm.SelectedController = vm.AvailableControllers.First(c => c is SwingUpSupervisorController);
        string[] supervisorKeys = ["Alpha", "Beta", "HorizonTh", "Rho", "DwellTime", "MaxForce"];
        Assert.Equal(supervisorKeys, vm.ControllerParameterItems.Select(p => p.Key).ToArray());
        Assert.Contains("V/c_sat", vm.ControllerGainsSummary);

        vm.SelectedController = vm.AvailableControllers.First(c => c is OpenLoopController);
        Assert.False(vm.HasControllerParameters);
    });
    [Fact]
    public void EverySettingShowsHelpText() => Sta(() =>
    {
        using var vm = new MainViewModel();
        Assert.All(vm.ParameterItems, p => Assert.True(p.HasHelp, p.Key));
        Assert.All(vm.ParameterItems, p => Assert.Contains("Range:", p.HelpToolTip));
        // COM distance is limited by the current link length, not the descriptor's 1.5 m maximum.
        Assert.Contains("0.001 – 0.5 m", vm.ParameterItems.First(p => p.Key == "l1").HelpToolTip);
        foreach (var controller in vm.AvailableControllers)
        {
            Assert.Contains(controller.Name, vm.ControllerOverview);
            vm.SelectedController = controller;
            Assert.All(vm.ControllerParameterItems, p => Assert.True(p.HasHelp, $"{controller.Name}: {p.Key}"));
        }
        foreach (var plant in vm.AvailablePlants)
            Assert.Contains(plant.Name, vm.PlantOverview);
    });

    [Fact]
    public void TelemetryScopeManualYZoomPersistsAcrossFramesAndResetsToAuto() => Sta(() =>
    {
        var scope = new TelemetryScopeControl();
        Assert.True(scope.IsAutoScaleY(ScopeChannel.Cart));
        Assert.True(scope.IsAutoScaleY(ScopeChannel.Angles));
        Assert.True(scope.IsAutoScaleY(ScopeChannel.Control));

        var initialAngles = scope.GetYLimits(ScopeChannel.Angles);
        double initialSpan = initialAngles.Top - initialAngles.Bottom;

        // Zooming in Angles narrows its Y range and switches only Angles to manual mode.
        scope.ZoomInY(ScopeChannel.Angles);
        Assert.False(scope.IsAutoScaleY(ScopeChannel.Angles));
        Assert.True(scope.IsAutoScaleY(ScopeChannel.Cart));
        Assert.True(scope.IsAutoScaleY(ScopeChannel.Control));

        var zoomedIn = scope.GetYLimits(ScopeChannel.Angles);
        double zoomedInSpan = zoomedIn.Top - zoomedIn.Bottom;
        Assert.True(zoomedInSpan < initialSpan);

        // Incoming frames with large angles must not override the user's manual Y zoom.
        scope.AddFrame(new SimulationFrame(
            new PendulumState(0.05, 0.2, 8.0, -7.5, 0, 0, 0),
            PendulumState.Zero, 15.0, 0.0));
        var afterFrame = scope.GetYLimits(ScopeChannel.Angles);
        Assert.Equal(zoomedIn.Bottom, afterFrame.Bottom, 9);
        Assert.Equal(zoomedIn.Top, afterFrame.Top, 9);

        // Zoom out widens Y range.
        scope.ZoomOutY(ScopeChannel.Angles);
        var zoomedOut = scope.GetYLimits(ScopeChannel.Angles);
        Assert.True((zoomedOut.Top - zoomedOut.Bottom) > zoomedInSpan);

        // ClearData preserves manual Y zoom on Angles.
        scope.ClearData();
        Assert.False(scope.IsAutoScaleY(ScopeChannel.Angles));
        var afterClear = scope.GetYLimits(ScopeChannel.Angles);
        Assert.Equal(zoomedOut.Bottom, afterClear.Bottom, 9);
        Assert.Equal(zoomedOut.Top, afterClear.Top, 9);

        // ResetAutoY returns to automatic Y scaling.
        scope.ResetAutoY(ScopeChannel.Angles);
        Assert.True(scope.IsAutoScaleY(ScopeChannel.Angles));
        var resetLimits = scope.GetYLimits(ScopeChannel.Angles);
        Assert.Equal(-Math.PI, resetLimits.Bottom, 6);
        Assert.Equal(Math.PI, resetLimits.Top, 6);
    });

    [Fact]
    public void TelemetryScopeExportsValidCompositePng() => Sta(() =>
    {
        var scope = new TelemetryScopeControl();
        scope.AddFrame(new SimulationFrame(
            new PendulumState(0.1, 0.15, 0.08, -0.04, 0, 0, 0),
            PendulumState.Zero, 4.2, 0.0));
        scope.AddFrame(new SimulationFrame(
            new PendulumState(0.2, 0.25, 0.05, -0.02, 0, 0, 0),
            PendulumState.Zero, -2.5, 1.0));
        scope.ZoomInY(ScopeChannel.Angles);

        string tempPath = Path.Combine(Path.GetTempPath(), $"diplabsim_scope_test_{Guid.NewGuid():N}.png");
        try
        {
            scope.ExportPng(tempPath, width: 800, panelHeight: 240);
            Assert.True(File.Exists(tempPath));
            byte[] bytes = File.ReadAllBytes(tempPath);
            Assert.True(bytes.Length > 1000);
            // Standard PNG signature: 89 50 4E 47 0D 0A 1A 0A
            byte[] expectedSignature = [0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A];
            Assert.Equal(expectedSignature, bytes.Take(8).ToArray());
        }
        finally
        {
            if (File.Exists(tempPath)) File.Delete(tempPath);
        }
    });

    [Fact]
    public void BalanceIndicatorRequiresSustainedUprightEquilibriumWhileRunning() => Sta(() =>
    {
        using var vm = new MainViewModel();
        Assert.False(vm.IsBalanced);

        // Upright while paused must not turn on the green LED.
        vm.UpdateBalanceState(new PendulumState(1.0, 0, 0, 0, 0, 0, 0), isRunning: false);
        Assert.False(vm.IsBalanced);

        // Perturbed initial angle (0.05 rad > 0.035 rad) is not balanced.
        vm.UpdateBalanceState(new PendulumState(0.1, 0, 0.05, -0.03, 0, 0, 0), isRunning: true);
        Assert.False(vm.IsBalanced);

        // Within tolerance (including 2*pi wrapped upright after swing-up), but hold time < 0.5 s.
        vm.UpdateBalanceState(new PendulumState(1.0, 0.4, 2 * Math.PI + 0.02, -2 * Math.PI - 0.01, 0.05, 0.04, -0.03), isRunning: true);
        Assert.False(vm.IsBalanced);
        vm.UpdateBalanceState(new PendulumState(1.4, 0.4, 2 * Math.PI + 0.01, -2 * Math.PI - 0.01, 0.02, 0.02, -0.01), isRunning: true);
        Assert.False(vm.IsBalanced);

        // Reaches 0.5 s hold duration -> green LED turns ON.
        vm.UpdateBalanceState(new PendulumState(1.5, 0.4, 2 * Math.PI + 0.01, -2 * Math.PI - 0.01, 0.01, 0.01, 0.0), isRunning: true);
        Assert.True(vm.IsBalanced);

        // Disturbance violates angular velocity tolerance -> LED turns OFF immediately.
        vm.UpdateBalanceState(new PendulumState(1.6, 0.4, 2 * Math.PI + 0.01, -2 * Math.PI - 0.01, 0.01, 0.30, 0.0), isRunning: true);
        Assert.False(vm.IsBalanced);

        // Recovers for another 0.5 s -> LED turns ON again, then pausing turns it OFF.
        vm.UpdateBalanceState(new PendulumState(2.0, 0.4, 0.0, 0.0, 0.0, 0.0, 0.0), isRunning: true);
        Assert.False(vm.IsBalanced);
        vm.UpdateBalanceState(new PendulumState(2.5, 0.4, 0.0, 0.0, 0.0, 0.0, 0.0), isRunning: true);
        Assert.True(vm.IsBalanced);

        vm.UpdateBalanceState(new PendulumState(2.6, 0.4, 0.0, 0.0, 0.0, 0.0, 0.0), isRunning: false);
        Assert.False(vm.IsBalanced);
    });
}
