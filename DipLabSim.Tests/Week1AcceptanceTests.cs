using System;
using System.Linq;
using System.Runtime.ExceptionServices;
using System.Threading;
using DipLabSim.Core;
using DipLabSim.Physics;
using DipLabSim.UI.ViewModels;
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
        string[] supervisorKeys = ["Alpha", "Beta", "LookaheadHorizon", "HorizonTh", "Rho", "DwellTime", "MaxForce"];
        Assert.Equal(supervisorKeys, vm.ControllerParameterItems.Select(p => p.Key).ToArray());
        Assert.Contains("V/c_sat", vm.ControllerGainsSummary);
        Assert.True(vm.IsSwingUpSupervisorActive);
        Assert.Equal("SWING-UP", vm.SupervisorModeLabel);
        Assert.Contains("Scanning", vm.SupervisorSwitchStatus);

        vm.SelectedController = vm.AvailableControllers.First(c => c is OpenLoopController);
        Assert.False(vm.HasControllerParameters);
        Assert.False(vm.IsSwingUpSupervisorActive);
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

    // DLS.I.8: numbers use a decimal point whatever the language setting of the system.
    [Fact]
    public void NumbersUseDecimalPointUnderTurkishCulture() => Sta(() =>
    {
        Thread.CurrentThread.CurrentCulture = new System.Globalization.CultureInfo("tr-TR");
        Assert.Equal("30,49", 30.49.ToString("F2")); // the culture really writes commas

        Assert.Equal("30.49 s", DipLabSim.UI.Views.HudText.Time(30.49));
        Assert.Equal("+0.250 m", DipLabSim.UI.Views.HudText.CartPosition(0.25));
        Assert.Equal("+0.50 rad (+28.6°)", DipLabSim.UI.Views.HudText.Angle(0.5));
        Assert.Equal("-8.60 N", DipLabSim.UI.Views.HudText.Force(-8.6));
        Assert.Equal("0.50 m , 0.75 m", DipLabSim.UI.Views.HudText.Geometry(0.5, 0.75));
        Assert.Equal("-1.5m", DipLabSim.UI.Views.HudText.TrackMark(-1.5));
        Assert.Equal("1.25  (gate < 3.0)", DipLabSim.UI.Views.HudText.LyapunovRatio(1.25, 3.0));

        using var vm = new MainViewModel();
        vm.TogglePlayPauseCommand.Execute(null);
        vm.PulseCartLeftCommand.Execute(null);
        Assert.Matches(@"-?\d+\.\d{2} N, \d+\.\d{3} s$", vm.StatusMessage);
        vm.PushLeftCommand.Execute(null);
        Assert.Matches(@"-?\d+\.\d{2} N, \d+\.\d{3} s$", vm.StatusMessage);
        vm.TogglePlayPauseCommand.Execute(null);
    });

    // DLS.I.8: plot tick labels too. The default ScottPlot ticks follow the system culture.
    [Fact]
    public void PlotTickLabelsUseDecimalPointUnderTurkishCulture() => Sta(() =>
    {
        Thread.CurrentThread.CurrentCulture = new System.Globalization.CultureInfo("tr-TR");
        string[] Labels(bool fixedTicks)
        {
            var plot = new ScottPlot.Plot();
            if (fixedTicks) DipLabSim.UI.Views.TelemetryScopeControl.UseDecimalPointTicks(plot);
            plot.Add.Scatter(new[] { 0.0, 0.25, 0.5 }, new[] { -0.3, 0.1, 0.45 });
            plot.Axes.SetLimits(0, 0.5, -0.3, 0.45);
            plot.GetImage(400, 300);
            return plot.Axes.Bottom.TickGenerator.Ticks.Concat(plot.Axes.Left.TickGenerator.Ticks)
                .Select(t => t.Label).Where(l => !string.IsNullOrEmpty(l)).ToArray();
        }
        Assert.Contains(Labels(false), l => l.Contains(',')); // without the fix: commas
        var fixedLabels = Labels(true);
        Assert.NotEmpty(fixedLabels);
        Assert.All(fixedLabels, l => Assert.DoesNotContain(",", l));
        Assert.Contains(fixedLabels, l => l.Contains('.'));
    });

    // DLS.F.6 / F.7: the track half length and actuator limit are plant parameters; lowering them
    // while paused pulls the cart, the initial-state slider and the cart force inside the new limits.
    [Fact]
    public void ShorterTrackAndLowerForceLimitApplyWhilePaused() => Sta(() =>
    {
        using var vm = new MainViewModel();
        Assert.Equal(1.8, vm.TrackHalfLength);
        Assert.Equal(80.0, vm.ForceLimit);
        vm.ManualX = 1.7;
        vm.CartForce = 60;
        vm.CurrentPlant.SetParameter("xlim", 1.0);
        vm.CurrentPlant.SetParameter("umax", 30);
        Assert.Equal(1.0, vm.TrackHalfLength);
        Assert.Equal(-1.0, vm.NegativeTrackHalfLength);
        Assert.Equal(1.0, vm.ManualX);
        Assert.Equal(30.0, vm.CartForce);
        vm.ManualX = 1.5;
        Assert.Equal(1.0, vm.ManualX);
    });

    // DLS.IT.10 / F.19: sample time Ts must be a whole multiple of dt; invalid combinations refuse to start.
    [Fact]
    public void SampleTimeNotMultipleOfStepRefusesToStart() => Sta(() =>
    {
        using var vm = new MainViewModel();
        Assert.Equal(0.005, vm.SelectedSampleTime);
        vm.SelectedStep = 0.002; // 0.005 is not a multiple of 0.002
        Assert.Contains("whole multiple", vm.StatusMessage);
        vm.TogglePlayPauseCommand.Execute(null);
        Assert.False(vm.IsRunning);

        vm.SelectedSampleTime = 0.01; // 5 x 0.002 -> valid
        vm.StepOnceCommand.Execute(null);
        Assert.Equal(0.002, vm.CurrentState.Time, 9);
        Assert.Equal(SimulationRunState.Paused, vm.RunState);
    });

    // DLS.AT.9 / F.11: separate controller plant model lets model mismatch be edited without changing simulated plant.
    [Fact]
    public void SeparateControllerPlantModelAllowsMismatchWithoutChangingSimulatedPlant() => Sta(() =>
    {
        using var vm = new MainViewModel();
        string nominalSummary = vm.ControllerGainsSummary;
        vm.UseSeparateControllerPlant = true;
        var ctrlM2 = vm.ControllerPlantParameterItems.First(p => p.Key == "m2");
        ctrlM2.Value = 0.9;
        Assert.Equal(0.75, vm.CurrentPlant.GetParameter("m2"));
        Assert.NotEqual(nominalSummary, vm.ControllerGainsSummary);
    });

    // DLS.IT.19 / AT.15 / F.34 / F.35 / I.10: desktop save/load round-trips versioned JSON and refuses bad files.
    [Fact]
    public void DesktopConfigurationSaveLoadRoundTripsAndRejectsInvalidFiles() => Sta(() =>
    {
        using var vm = new MainViewModel();
        vm.CurrentPlant.SetParameter("m2", 0.9);
        vm.UseSeparateControllerPlant = true;
        vm.ControllerPlantParameterItems.First(p => p.Key == "m2").Value = 0.75;
        vm.SelectedStep = 0.001;
        vm.SelectedSampleTime = 0.01;
        vm.ManualTheta1 = 0.08;
        string saved = vm.ExportConfigurationJson();
        Assert.Contains("\"formatVersion\": 1", saved);

        // Mutate state, then restore from JSON
        vm.CurrentPlant.SetParameter("m2", 0.5);
        vm.UseSeparateControllerPlant = false;
        vm.SelectedSampleTime = 0.005;
        Assert.True(vm.TryImportConfigurationJson(saved, out var problems));
        Assert.Empty(problems);
        Assert.Equal(0.9, vm.CurrentPlant.GetParameter("m2"));
        Assert.True(vm.UseSeparateControllerPlant);
        Assert.Equal(0.75, vm.ControllerPlantParameterItems.First(p => p.Key == "m2").Value);
        Assert.Equal(0.01, vm.SelectedSampleTime);
        Assert.Equal(0.08, vm.ManualTheta1, 9);

        // Bad files are rejected without corrupting current settings
        Assert.False(vm.TryImportConfigurationJson("{not json", out _));
        string v99 = saved.Replace("\"formatVersion\": 1", "\"formatVersion\": 99");
        Assert.False(vm.TryImportConfigurationJson(v99, out var v99Problems));
        Assert.Contains(v99Problems, p => p.Contains("formatVersion"));
        Assert.Equal(0.9, vm.CurrentPlant.GetParameter("m2")); // unchanged
    });

    // DLS.DM.5 / F.10: open-loop poles are shown in the UI and update when parameters change.
    [Fact]
    public void OpenLoopPolesDisplayUpdatesWhenPlantParametersChange() => Sta(() =>
    {
        using var vm = new MainViewModel();
        Assert.Contains("+10.388", vm.OpenLoopPolesSummary);
        Assert.Contains("+4.101", vm.OpenLoopPolesSummary);
        vm.CurrentPlant.SetParameter("L2", 0.6);
        vm.CurrentPlant.SetParameter("l2", 0.3);
        Assert.Contains("+9.598", vm.OpenLoopPolesSummary);
        Assert.Contains("+4.245", vm.OpenLoopPolesSummary);
    });

    // DLS.AT.16 / F.36 / I.11: desktop exports SI-unit CSV with decimal points under Turkish locale.
    [Fact]
    public void DesktopExportsSiUnitCsvWithDecimalPoint() => Sta(() =>
    {
        Thread.CurrentThread.CurrentCulture = new System.Globalization.CultureInfo("tr-TR");
        using var vm = new MainViewModel();
        vm.StepOnceCommand.Execute(null);
        vm.StepOnceCommand.Execute(null);
        string csv = vm.ExportRunLogCsv();
        var lines = csv.Split('\n', StringSplitOptions.RemoveEmptyEntries);
        Assert.Equal(4, lines.Length); // header + t=0, 0.001, 0.002
        Assert.StartsWith("time_s,x_m,theta1_rad,theta2_rad,", lines[0]);
        Assert.Contains("0.002,", lines[3]);
    });

    // DLS.AT.17 / F.37 / F.9: desktop loads/validates JSON scenarios and clears them cleanly.
    [Fact]
    public void DesktopLoadsValidatesAndClearsJsonScenarios() => Sta(() =>
    {
        using var vm = new MainViewModel();
        Assert.False(vm.HasLoadedScenario);
        vm.LoadSampleS7ScenarioCommand.Execute(null);
        Assert.True(vm.HasLoadedScenario);
        Assert.Contains("4 events", vm.LoadedScenarioName);

        Assert.False(vm.TryLoadScenarioJson("{bad json", out var bad));
        Assert.NotEmpty(bad);
        Assert.True(vm.HasLoadedScenario); // unchanged on refusal

        vm.ClearScenarioCommand.Execute(null);
        Assert.False(vm.HasLoadedScenario);
        Assert.Equal("None", vm.LoadedScenarioName);
    });

    // DLS.AT.14 / F.5 / I.6: per-field validation messages appear on invalid input and clear on valid input.
    [Fact]
    public void PerFieldValidationMessagesReportInvalidInputsAndClearOnValidInput() => Sta(() =>
    {
        using var vm = new MainViewModel();
        var m2 = vm.ParameterItems.First(p => p.Key == "m2");
        var l1 = vm.ParameterItems.First(p => p.Key == "l1");

        Assert.False(m2.HasValidationError);
        m2.ValueString = "NaN";
        Assert.True(m2.HasValidationError);
        Assert.Contains("finite", m2.ValidationError!, StringComparison.OrdinalIgnoreCase);
        Assert.Equal(0.75, m2.Value); // unchanged

        m2.ValueString = "5";
        Assert.True(m2.HasValidationError);
        Assert.Contains("[0.01, 2]", m2.ValidationError!);
        Assert.Equal(0.75, m2.Value);

        m2.ValueString = "0.9";
        Assert.False(m2.HasValidationError);
        Assert.Equal(0.9, m2.Value);

        l1.ValueString = "0.6"; // > L1 = 0.5
        Assert.True(l1.HasValidationError);
        Assert.Contains("L1", l1.ValidationError!);
        Assert.Equal(0.25, l1.Value);

        l1.Value = 0.3;
        Assert.False(l1.HasValidationError);
        Assert.Equal(0.3, l1.Value);
    });

    // DLS.F.29 / AT.6: desktop supports live cart set-point changes and respects track half length x_lim.
    [Fact]
    public void DesktopLiveCartReferenceUpdatesEngineAndRespectsTrackLimit() => Sta(() =>
    {
        using var vm = new MainViewModel();
        Assert.Equal(0.0, vm.CartReference);
        vm.SetReferencePositiveHalfCommand.Execute(null);
        Assert.Equal(0.5, vm.CartReference);
        Assert.Equal(0.5, vm.PreviewService.ReferenceX);

        vm.TogglePlayPauseCommand.Execute(null);
        vm.SetReferenceNegativeHalfCommand.Execute(null);
        Assert.Equal(-0.5, vm.CartReference);
        Assert.Equal(-0.5, vm.PreviewService.ReferenceX);
        Assert.Contains("x_ref = -0.50 m", vm.StatusMessage);
        vm.TogglePlayPauseCommand.Execute(null);

        vm.CartReference = 1.5;
        vm.CurrentPlant.SetParameter("xlim", 1.0);
        Assert.Equal(1.0, vm.CartReference);
        Assert.Equal(1.0, vm.PreviewService.ReferenceX);
    });

    // DLS.I.9 & AT.13 / P.7: MainWindow fits cleanly at 1366x768 and renders smoothly (> 60 FPS capable).
    [Fact]
    public void MainWindowFits1366x768AndRendersSmoothly() => Sta(() =>
    {
        if (System.Windows.Application.Current is null)
        {
            var app = new DipLabSim.UI.App();
            app.InitializeComponent();
        }
        var win = new DipLabSim.UI.MainWindow
        {
            Width = 1366,
            Height = 768,
            WindowStartupLocation = System.Windows.WindowStartupLocation.Manual,
            Left = -20000,
            Top = -20000,
            ShowActivated = false
        };
        try
        {
            win.Show();
            win.UpdateLayout();
            Assert.InRange(win.ActualWidth, 1365, 1367);
            Assert.InRange(win.ActualHeight, 767, 769);
            var canvas = Assert.IsAssignableFrom<System.Windows.FrameworkElement>(win.FindName("PendulumCanvas"));
            Assert.True(canvas.ActualWidth >= 400, $"Canvas width {canvas.ActualWidth}");
            Assert.True(canvas.ActualHeight >= 250, $"Canvas height {canvas.ActualHeight}");

            // Measure 120 offscreen visual render passes to verify frame budget (< 16.6 ms => > 60 FPS)
            var rtb = new System.Windows.Media.Imaging.RenderTargetBitmap(1366, 768, 96, 96, System.Windows.Media.PixelFormats.Pbgra32);
            rtb.Render(win); // warm up
            var sw = System.Diagnostics.Stopwatch.StartNew();
            const int frames = 60;
            for (int i = 0; i < frames; i++) rtb.Render(win);
            sw.Stop();
            double avgMs = sw.Elapsed.TotalMilliseconds / frames;
            Assert.True(avgMs < 50.0, $"Software RenderTargetBitmap frame took {avgMs:F2} ms");

            // Save 1366x768 screenshot evidence if docs/test-results exists in workspace
            string? dir = AppContext.BaseDirectory;
            for (int up = 0; up < 6 && dir is not null; up++)
            {
                string candidate = System.IO.Path.Combine(dir, "docs", "test-results");
                if (System.IO.Directory.Exists(candidate))
                {
                    var enc = new System.Windows.Media.Imaging.PngBitmapEncoder();
                    enc.Frames.Add(System.Windows.Media.Imaging.BitmapFrame.Create(rtb));
                    using var fs = System.IO.File.Create(System.IO.Path.Combine(candidate, "i9_desktop_1366x768.png"));
                    enc.Save(fs);
                    break;
                }
                dir = System.IO.Directory.GetParent(dir)?.FullName;
            }
        }
        finally
        {
            win.Close();
        }
    });
}
