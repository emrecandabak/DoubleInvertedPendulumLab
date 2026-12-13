using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.ComponentModel;
using System.Globalization;
using System.Windows.Data;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using DipLabSim.Core;
using DipLabSim.Physics;
using DipLabSim.UI.Services;

namespace DipLabSim.UI.ViewModels;

public sealed partial class MainViewModel : ObservableObject, IDisposable
{
    private readonly SimulationService _simulation;
    private bool _synchronizing;
    private readonly DoublePendulumPlant _model1 = new NonlinearEulerLagrangePlant();
    private readonly DoublePendulumPlant _model2 = new NewtonEulerPlant();
    private readonly LqrController _lqrController = new();
    private readonly CascadePidController _cascadePidController = new();
    private readonly SwingUpSupervisorController _swingUpSupervisor = new();
    private readonly OpenLoopController _openLoopController = new();

    [ObservableProperty] private DoublePendulumPlant _currentPlant;
    [ObservableProperty] private IOdeSolver _selectedSolver;
    [ObservableProperty] private IController _selectedController;
    [ObservableProperty] private double _selectedStep = 0.001;
    [ObservableProperty] private double _selectedSpeed = 1;
    [ObservableProperty] private bool _isRunning;
    [ObservableProperty] private double _simulatedTime;
    [ObservableProperty] private double _currentX;
    [ObservableProperty] private double _currentTheta1;
    [ObservableProperty] private double _currentTheta2;
    [ObservableProperty] private double _currentDx;
    [ObservableProperty] private double _currentDTheta1;
    [ObservableProperty] private double _currentDTheta2;
    [ObservableProperty] private double _controlForceU;
    [ObservableProperty] private double _disturbanceForce;
    [ObservableProperty] private DisturbanceTarget _activeDisturbanceTarget;
    [ObservableProperty] private double _manualX;
    [ObservableProperty] private double _manualTheta1 = 0.05;
    [ObservableProperty] private double _manualTheta2 = -0.03;
    [ObservableProperty] private double _cartForce = 5;
    [ObservableProperty] private double _cartPulseDuration = 0.1;
    [ObservableProperty] private double _manualCartForce;
    [ObservableProperty] private double _pushMagnitude = 2;
    [ObservableProperty] private double _pushDuration = 0.1;
    [ObservableProperty] private DisturbanceTarget _selectedDisturbanceTarget = DisturbanceTarget.UpperLinkTip;
    [ObservableProperty] private string _statusMessage = "Ready";
    [ObservableProperty] private string _supervisorModeLabel = "SWING-UP";
    [ObservableProperty] private string _supervisorSwitchStatus = "Scanning (+0.40 s)";
    [ObservableProperty] private double _supervisorLyapunovRatio;
    [ObservableProperty] private double _supervisorPreGateAlpha = 5.0;
    [ObservableProperty] private bool _supervisorHasPredictedWindow;
    [ObservableProperty] private double _supervisorPredictedWindowTime = double.NaN;

    public ObservableCollection<DoublePendulumPlant> AvailablePlants { get; } = new();
    public ObservableCollection<IOdeSolver> AvailableSolvers { get; } = new()
        { new ForwardEulerSolver(), new HeunSolver(), new Rk4Solver(), new BackwardEulerSolver() };
    public ObservableCollection<IController> AvailableControllers { get; } = new();
    public double[] AvailableSteps { get; } = [0.0001, 0.0005, 0.001, 0.002, 0.005, 0.01];
    public double[] AvailableSpeeds { get; } = [0.25, 0.5, 1, 2];
    public DisturbanceTarget[] DisturbanceTargets { get; } = Enum.GetValues<DisturbanceTarget>();
    public ObservableCollection<ParameterItemViewModel> ParameterItems { get; } = new();
    public ICollectionView ParameterItemsView { get; }
    public ObservableCollection<ParameterItemViewModel> ControllerParameterItems { get; } = new();
    public ICollectionView ControllerParameterItemsView { get; }
    public bool HasControllerParameters => ControllerParameterItems.Count > 0;
    public bool IsSwingUpSupervisorActive => SelectedController is SwingUpSupervisorController;
    public string ControllerGainsSummary => SelectedController switch
    {
        LqrController lqr => lqr.GainsSummary,
        CascadePidController pid => pid.GainsSummary,
        SwingUpSupervisorController supervisor => supervisor.GainsSummary,
        _ => "Open-loop mode (u = 0 N)"
    };
    /// <summary>"?" text for the controller selector: what each available controller does.</summary>
    public string ControllerOverview => BuildOverview(Help.HelpTexts.ControllerIntro, AvailableControllers);
    /// <summary>"?" text for the plant selector: what each available model is.</summary>
    public string PlantOverview => BuildOverview(Help.HelpTexts.Plant, AvailablePlants);
    public SimulationService PreviewService => _simulation;
    public PendulumState CurrentState => _simulation.CurrentState;
    public bool IsPaused => !IsRunning;
    public double L1 => CurrentPlant.GetParameter("L1");
    public double L2 => CurrentPlant.GetParameter("L2");
    /// <summary>Track half length x_lim (m) of the rig, DLS.F.6.</summary>
    public double TrackHalfLength => CurrentPlant.TrackHalfLength;
    public double NegativeTrackHalfLength => -CurrentPlant.TrackHalfLength;
    /// <summary>Actuator force limit u_max (N) of the rig, DLS.F.7; also bounds the manual cart force (F.8).</summary>
    public double ForceLimit => CurrentPlant.ForceLimit;
    public double ManualTheta1Deg => ManualTheta1 * 180 / Math.PI;
    public double ManualTheta2Deg => ManualTheta2 * 180 / Math.PI;

    public MainViewModel()
    {
        // Set backing fields before hooks; UI is the composition root.
        _currentPlant = _model1;
        _selectedSolver = AvailableSolvers[2];
        _selectedController = _lqrController;
        AvailablePlants.Add(_model1);
        AvailablePlants.Add(_model2);
        AvailableControllers.Add(_lqrController);
        AvailableControllers.Add(_cascadePidController);
        AvailableControllers.Add(_swingUpSupervisor);
        AvailableControllers.Add(_openLoopController);

        ParameterItemsView = CollectionViewSource.GetDefaultView(ParameterItems);
        ParameterItemsView.GroupDescriptions.Add(new PropertyGroupDescription(nameof(ParameterItemViewModel.Category)));

        ControllerParameterItemsView = CollectionViewSource.GetDefaultView(ControllerParameterItems);
        ControllerParameterItemsView.GroupDescriptions.Add(new PropertyGroupDescription(nameof(ParameterItemViewModel.Category)));

        _simulation = new SimulationService(_currentPlant, _selectedSolver, _selectedController);
        _simulation.FrameAvailable += OnFrame;
        _simulation.StateChanged += OnEngineStateChanged;
        _model1.ParametersChanged += OnPlantParametersChanged;
        _model2.ParametersChanged += OnPlantParametersChanged;
        RebuildParameterItems();
        RebuildControllerParameterItems();
        ResetSimulation();
    }

    partial void OnIsRunningChanged(bool value) => OnPropertyChanged(nameof(IsPaused));
    partial void OnCurrentPlantChanged(DoublePendulumPlant value)
    {
        _simulation.Pause();
        // Both modelling routes always share one physical parameter set.
        var previous = ReferenceEquals(value, _model1) ? _model2 : _model1;
        foreach (var p in previous.GetParameterDescriptors())
            if (p.Key != "l1" && p.Key != "l2") value.SetParameter(p.Key, previous.GetParameter(p.Key));
        value.SetParameter("l1", previous.GetParameter("l1"));
        value.SetParameter("l2", previous.GetParameter("l2"));
        RebuildParameterItems();
        Configure();
        OnPropertyChanged(nameof(L1)); OnPropertyChanged(nameof(L2));
        RigLimitsChanged();
    }
    partial void OnSelectedSolverChanged(IOdeSolver value) => Configure();
    partial void OnSelectedStepChanged(double value) => Configure();
    partial void OnSelectedControllerChanged(IController value)
    {
        _simulation.Pause();
        RebuildControllerParameterItems();
        OnPropertyChanged(nameof(IsSwingUpSupervisorActive));
        Configure();
    }
    partial void OnSelectedSpeedChanged(double value) => _simulation.SpeedMultiplier = value;
    private void RigLimitsChanged()
    {
        OnPropertyChanged(nameof(TrackHalfLength)); OnPropertyChanged(nameof(NegativeTrackHalfLength));
        OnPropertyChanged(nameof(ForceLimit));
        if (Math.Abs(ManualX) > TrackHalfLength) ManualX = Math.Clamp(ManualX, -TrackHalfLength, TrackHalfLength);
        if (CartForce > ForceLimit) CartForce = ForceLimit;
        if (Math.Abs(ManualCartForce) > ForceLimit) ManualCartForce = Math.Clamp(ManualCartForce, -ForceLimit, ForceLimit);
        // A paused cart that is now outside a shorter track is put at its end, not left to jump there on Play.
        _simulation.KeepCartOnTrack(TrackHalfLength);
    }
    partial void OnCartForceChanged(double value)
    {
        if (!double.IsFinite(value)) { CartForce = 5; return; }
        double clamped = Math.Clamp(Math.Abs(value), 0, ForceLimit);
        if (clamped != value) CartForce = clamped;
    }
    partial void OnCartPulseDurationChanged(double value)
    {
        if (!double.IsFinite(value)) { CartPulseDuration = 0.1; return; }
        double clamped = Math.Clamp(value, 0.001, 5);
        if (clamped != value) CartPulseDuration = clamped;
    }
    partial void OnManualCartForceChanged(double value)
    {
        if (!double.IsFinite(value)) { ManualCartForce = 0; return; }
        double bounded = Math.Clamp(value, -ForceLimit, ForceLimit);
        if (bounded != value) { ManualCartForce = bounded; return; }
        _simulation.ManualForce = bounded;
    }
    partial void OnManualXChanged(double value)
    {
        if (double.IsFinite(value) && Math.Abs(value) > TrackHalfLength) { ManualX = Math.Clamp(value, -TrackHalfLength, TrackHalfLength); return; }
        UpdateManualState();
    }
    partial void OnManualTheta1Changed(double value) { OnPropertyChanged(nameof(ManualTheta1Deg)); UpdateManualState(); }
    partial void OnManualTheta2Changed(double value) { OnPropertyChanged(nameof(ManualTheta2Deg)); UpdateManualState(); }

    private void Configure()
    {
        _simulation.Configure(CurrentPlant, SelectedSolver, SelectedController, SelectedStep);
        foreach (var item in ControllerParameterItems) item.RefreshFromPlant();
        OnPropertyChanged(nameof(ControllerGainsSummary));
        UpdateSupervisorTelemetry();
        ManualCartForce = 0;
        StatusMessage = $"{SelectedController.Name} | {CurrentPlant.Name} | {SelectedSolver.Name}";
    }
    private void UpdateManualState()
    {
        if (!_synchronizing && !IsRunning)
            _simulation.SetManualState(ManualX, ManualTheta1, ManualTheta2);
    }
    private void RebuildParameterItems()
    {
        ParameterItems.Clear();
        foreach (var p in CurrentPlant.GetParameterDescriptors()) ParameterItems.Add(new(CurrentPlant, p));
    }
    private void RebuildControllerParameterItems()
    {
        foreach (var oldItem in ControllerParameterItems)
            oldItem.PropertyChanged -= OnControllerParameterItemChanged;
        ControllerParameterItems.Clear();
        foreach (var p in SelectedController.GetParameterDescriptors())
        {
            var vm = new ParameterItemViewModel(SelectedController, p);
            vm.PropertyChanged += OnControllerParameterItemChanged;
            ControllerParameterItems.Add(vm);
        }
        OnPropertyChanged(nameof(HasControllerParameters));
        OnPropertyChanged(nameof(ControllerGainsSummary));
    }
    private void OnControllerParameterItemChanged(object? sender, PropertyChangedEventArgs e)
    {
        if (e.PropertyName == nameof(ParameterItemViewModel.Value))
        {
            OnPropertyChanged(nameof(ControllerGainsSummary));
            UpdateSupervisorTelemetry();
        }
    }
    private static string BuildOverview(string intro, IEnumerable<IConfigurableComponent> components)
    {
        var text = new System.Text.StringBuilder(intro);
        foreach (var c in components)
            text.Append("\n\n• ").Append(c.Name).Append(": ").Append(c.Description);
        return text.ToString();
    }
    private Dictionary<string, double> GetCurrentPlantParametersDictionary()
    {
        var descriptors = CurrentPlant.GetParameterDescriptors();
        var dict = new Dictionary<string, double>(descriptors.Count, StringComparer.Ordinal);
        foreach (var d in descriptors) dict[d.Key] = CurrentPlant.GetParameter(d.Key);
        return dict;
    }
    private void OnPlantParametersChanged()
    {
        foreach (var item in ParameterItems) item.RefreshFromPlant();
        OnPropertyChanged(nameof(L1)); OnPropertyChanged(nameof(L2));
        RigLimitsChanged();
        if (!IsRunning)
        {
            SelectedController.Initialize(GetCurrentPlantParametersDictionary());
            foreach (var item in ControllerParameterItems) item.RefreshFromPlant();
            OnPropertyChanged(nameof(ControllerGainsSummary));
        }
    }
    private void OnFrame(SimulationFrame frame)
    {
        SimulatedTime = frame.State.Time; CurrentX = frame.State.X;
        CurrentTheta1 = frame.State.Theta1; CurrentTheta2 = frame.State.Theta2;
        CurrentDx = frame.State.Dx; CurrentDTheta1 = frame.State.DTheta1; CurrentDTheta2 = frame.State.DTheta2;
        ControlForceU = frame.ControlForceU; DisturbanceForce = frame.DisturbanceForce;
        ActiveDisturbanceTarget = frame.DisturbanceTarget;
        OnPropertyChanged(nameof(CurrentState));
        // Supervisor mode, predictive window and V/c_sat change while running.
        if (SelectedController is SwingUpSupervisorController)
        {
            OnPropertyChanged(nameof(ControllerGainsSummary));
            UpdateSupervisorTelemetry();
        }
    }
    private void UpdateSupervisorTelemetry()
    {
        if (SelectedController is not SwingUpSupervisorController supervisor)
        {
            SupervisorModeLabel = string.Empty;
            SupervisorSwitchStatus = string.Empty;
            SupervisorLyapunovRatio = 0;
            SupervisorHasPredictedWindow = false;
            SupervisorPredictedWindowTime = double.NaN;
            return;
        }
        SupervisorModeLabel = supervisor.Mode switch
        {
            SupervisorMode.Balance => "BALANCE",
            SupervisorMode.Capture => "CAPTURE",
            _ => "SWING-UP"
        };
        SupervisorSwitchStatus = supervisor.SwitchStatusSummary;
        SupervisorLyapunovRatio = supervisor.LyapunovRatio;
        SupervisorPreGateAlpha = supervisor.GetParameter("Alpha");
        SupervisorHasPredictedWindow = supervisor.HasPredictedSwitchWindow;
        SupervisorPredictedWindowTime = supervisor.PredictedWindowTime;
    }
    private void OnEngineStateChanged()
    {
        IsRunning = _simulation.IsRunning;
        StatusMessage = _simulation.Fault ?? (IsRunning ? $"Running — {SelectedController.Name}" : "Paused — edit initial state, model, controller or solver");
    }
    [RelayCommand] private void TogglePlayPause()
    {
        if (IsRunning) _simulation.Pause();
        else { _simulation.ManualForce = ManualCartForce; _simulation.Start(); }
    }
    [RelayCommand] private void ResetSimulation()
    {
        _simulation.Reset(new(0, ManualX, ManualTheta1, ManualTheta2, 0, 0, 0));
        ManualCartForce = 0;
        UpdateSupervisorTelemetry();
        StatusMessage = "Reset to initial state (zero velocities); Play to simulate";
    }
    [RelayCommand] private void StopCartForce() => ManualCartForce = 0;
    [RelayCommand] private void CartLeft() => ManualCartForce = -ValidCartForce();
    [RelayCommand] private void CartRight() => ManualCartForce = ValidCartForce();
    [RelayCommand] private void PulseCartLeft() => ApplyCartPulse(-1);
    [RelayCommand] private void PulseCartRight() => ApplyCartPulse(1);
    private void ApplyCartPulse(int sign)
    {
        if (!IsRunning) { StatusMessage = "Press Play before applying a momentary cart force."; return; }
        double force = sign * ValidCartForce();
        double duration = ValidCartPulseDuration();
        _simulation.PulseCart(force, duration);
        StatusMessage = string.Create(CultureInfo.InvariantCulture, $"Momentary cart force: {force:F2} N, {duration:F3} s");
    }
    private double ValidCartForce() => double.IsFinite(CartForce) ? Math.Clamp(Math.Abs(CartForce), 0, ForceLimit) : 5;
    private double ValidCartPulseDuration() => double.IsFinite(CartPulseDuration) ? Math.Clamp(CartPulseDuration, 0.001, 5) : 0.1;
    [RelayCommand] private void PushLeft() => ApplyPush(-1);
    [RelayCommand] private void PushRight() => ApplyPush(1);
    private double ValidMagnitude() => double.IsFinite(PushMagnitude) ? Math.Clamp(PushMagnitude, 0, 30) : 2;
    private void ApplyPush(int sign)
    {
        if (!IsRunning) { StatusMessage = "Press Play before applying a link disturbance."; return; }
        double duration = double.IsFinite(PushDuration) ? Math.Clamp(PushDuration, 0.001, 5) : 0.1;
        _simulation.Push(SelectedDisturbanceTarget, sign * ValidMagnitude(), duration);
        StatusMessage = string.Create(CultureInfo.InvariantCulture, $"Push: {SelectedDisturbanceTarget}, {sign * ValidMagnitude():F2} N, {duration:F3} s");
    }
    private void Preset(double x, double t1, double t2)
    {
        if (IsRunning) return;
        _synchronizing = true;
        ManualX = x; ManualTheta1 = t1; ManualTheta2 = t2;
        _synchronizing = false;
        ResetSimulation();
    }
    [RelayCommand] private void SetUprightPreset() => Preset(0, 0, 0);
    [RelayCommand] private void SetHangingPreset() => Preset(0, Math.PI, Math.PI);
    [RelayCommand] private void SetPerturbedPreset() => Preset(0, 0.05, -0.03);
    [RelayCommand] private void ZeroManualState() => SetUprightPreset();
    [RelayCommand] private void ResetParametersToDefault()
    {
        if (IsRunning) return;
        CurrentPlant.ResetToDefaults();
        Configure();
    }
    [RelayCommand] private void AutoCalculateControllerParameters()
    {
        if (IsRunning) return;
        var dict = GetCurrentPlantParametersDictionary();
        if (SelectedController is LqrController lqr)
            lqr.AutoCalculateOptimalParameters(dict);
        else if (SelectedController is CascadePidController pid)
            pid.AutoCalculateOptimalParameters(dict);
        else if (SelectedController is SwingUpSupervisorController supervisor)
            supervisor.AutoCalculateOptimalParameters(dict);
        foreach (var item in ControllerParameterItems) item.RefreshFromPlant();
        OnPropertyChanged(nameof(ControllerGainsSummary));
        StatusMessage = $"Auto-calculated optimal {SelectedController.Name} parameters for current plant model";
    }
    [RelayCommand] private void ResetControllerParametersToDefault()
    {
        if (IsRunning) return;
        if (SelectedController is LqrController lqr) lqr.ResetParametersToDefaults();
        else if (SelectedController is CascadePidController pid) pid.ResetParametersToDefaults();
        else if (SelectedController is SwingUpSupervisorController supervisor) supervisor.ResetParametersToDefaults();
        foreach (var item in ControllerParameterItems) item.RefreshFromPlant();
        OnPropertyChanged(nameof(ControllerGainsSummary));
        Configure();
    }
    public void Dispose()
    {
        foreach (var oldItem in ControllerParameterItems)
            oldItem.PropertyChanged -= OnControllerParameterItemChanged;
        _model1.ParametersChanged -= OnPlantParametersChanged;
        _model2.ParametersChanged -= OnPlantParametersChanged;
        _simulation.FrameAvailable -= OnFrame;
        _simulation.StateChanged -= OnEngineStateChanged;
        _simulation.Dispose();
        _lqrController.Dispose();
        _cascadePidController.Dispose();
        _swingUpSupervisor.Dispose();
        _openLoopController.Dispose();
    }
}
