using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.ComponentModel;
using System.Globalization;
using System.IO;
using System.Windows.Data;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using DipLabSim.Core;
using DipLabSim.Engine;
using DipLabSim.Physics;
using DipLabSim.UI.Services;
using Microsoft.Win32;

namespace DipLabSim.UI.ViewModels;

public sealed partial class MainViewModel : ObservableObject, IDisposable
{
    private readonly SimulationService _simulation;
    private bool _synchronizing;
    private string? _configurationError;
    private SimulationScenario? _loadedScenario;
    private readonly DoublePendulumPlant _model1 = new NonlinearEulerLagrangePlant();
    private readonly DoublePendulumPlant _model2 = new NewtonEulerPlant();
    private readonly DoublePendulumPlant _controllerPlant = new NonlinearEulerLagrangePlant();
    private readonly LqrController _lqrController = new();
    private readonly CascadePidController _cascadePidController = new();
    private readonly SwingUpSupervisorController _swingUpSupervisor = new();
    private readonly OpenLoopController _openLoopController = new();

    [ObservableProperty] private DoublePendulumPlant _currentPlant;
    [ObservableProperty] private IOdeSolver _selectedSolver;
    [ObservableProperty] private IController _selectedController;
    [ObservableProperty] private double _selectedStep = 0.001;
    [ObservableProperty] private double _selectedSampleTime = SimulationLoop.DefaultSampleTime;
    [ObservableProperty] private double _selectedSpeed = 1;
    [ObservableProperty] private bool _useSeparateControllerPlant;
    [ObservableProperty] private bool _isRunning;
    [ObservableProperty] private SimulationRunState _runState = SimulationRunState.Ready;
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
    [ObservableProperty] private double _cartReference;
    [ObservableProperty] private double _cartForce = 5;
    [ObservableProperty] private double _cartPulseDuration = 0.1;
    [ObservableProperty] private double _manualCartForce;
    [ObservableProperty] private double _pushMagnitude = 2;
    [ObservableProperty] private double _pushDuration = 0.1;
    [ObservableProperty] private DisturbanceTarget _selectedDisturbanceTarget = DisturbanceTarget.UpperLinkTip;
    [ObservableProperty] private string _statusMessage = "Ready";
    [ObservableProperty] private string _openLoopPolesSummary = string.Empty;
    [ObservableProperty] private string _loadedScenarioName = "None";
    [ObservableProperty] private bool _hasLoadedScenario;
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
    public double[] AvailableSampleTimes { get; } = [0.001, 0.002, 0.005, 0.01, 0.02, 0.05];
    public double[] AvailableSpeeds { get; } = [0.25, 0.5, 1, 2];
    public DisturbanceTarget[] DisturbanceTargets { get; } = Enum.GetValues<DisturbanceTarget>();
    public ObservableCollection<ParameterItemViewModel> ParameterItems { get; } = new();
    public ICollectionView ParameterItemsView { get; }
    public ObservableCollection<ParameterItemViewModel> ControllerPlantParameterItems { get; } = new();
    public ICollectionView ControllerPlantParameterItemsView { get; }
    public ObservableCollection<ParameterItemViewModel> ControllerParameterItems { get; } = new();
    public ICollectionView ControllerParameterItemsView { get; }
    public bool HasControllerParameters => ControllerParameterItems.Count > 0;
    public bool IsSwingUpSupervisorActive => SelectedController is SwingUpSupervisorController;
    public bool IsFaultOrLinksLost => RunState is SimulationRunState.LinksLost or SimulationRunState.StoppedOnFault;
    public string RunStateBadgeText => RunState switch
    {
        SimulationRunState.Running => "▶ RUNNING",
        SimulationRunState.Paused => "⏸ PAUSED",
        SimulationRunState.Completed => "✓ COMPLETE",
        SimulationRunState.Stopped => "⏹ STOPPED",
        SimulationRunState.LinksLost => "⚠ LINKS LOST",
        SimulationRunState.StoppedOnFault => "⚠ FAULT",
        _ => "⏹ READY"
    };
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

        ControllerPlantParameterItemsView = CollectionViewSource.GetDefaultView(ControllerPlantParameterItems);
        ControllerPlantParameterItemsView.GroupDescriptions.Add(new PropertyGroupDescription(nameof(ParameterItemViewModel.Category)));

        ControllerParameterItemsView = CollectionViewSource.GetDefaultView(ControllerParameterItems);
        ControllerParameterItemsView.GroupDescriptions.Add(new PropertyGroupDescription(nameof(ParameterItemViewModel.Category)));

        _simulation = new SimulationService(_currentPlant, _selectedSolver, _selectedController);
        _simulation.FrameAvailable += OnFrame;
        _simulation.StateChanged += OnEngineStateChanged;
        _model1.ParametersChanged += OnPlantParametersChanged;
        _model2.ParametersChanged += OnPlantParametersChanged;
        _controllerPlant.ParametersChanged += OnControllerPlantParametersChanged;
        RebuildParameterItems();
        RebuildControllerPlantParameterItems();
        RebuildControllerParameterItems();
        RefreshOpenLoopPoles();
        ResetSimulation();
    }

    partial void OnIsRunningChanged(bool value) => OnPropertyChanged(nameof(IsPaused));
    partial void OnRunStateChanged(SimulationRunState value)
    {
        OnPropertyChanged(nameof(RunStateBadgeText));
        OnPropertyChanged(nameof(IsFaultOrLinksLost));
    }
    partial void OnCurrentPlantChanged(DoublePendulumPlant value)
    {
        if (_synchronizing) return;
        _simulation.Pause();
        // Both modelling routes always share one physical parameter set.
        var previous = ReferenceEquals(value, _model1) ? _model2 : _model1;
        CopyPlantParameters(previous, value);
        RebuildParameterItems();
        Configure();
        RefreshOpenLoopPoles();
        OnPropertyChanged(nameof(L1)); OnPropertyChanged(nameof(L2));
        RigLimitsChanged();
    }
    partial void OnSelectedSolverChanged(IOdeSolver value) { if (!_synchronizing) Configure(); }
    partial void OnSelectedStepChanged(double value) { if (!_synchronizing) Configure(); }
    partial void OnSelectedSampleTimeChanged(double value) { if (!_synchronizing) Configure(); }
    partial void OnUseSeparateControllerPlantChanged(bool value)
    {
        if (_synchronizing) return;
        if (value)
        {
            CopyPlantParameters(CurrentPlant, _controllerPlant);
            foreach (var item in ControllerPlantParameterItems) item.RefreshFromPlant();
        }
        Configure();
    }
    partial void OnSelectedControllerChanged(IController value)
    {
        if (_synchronizing) return;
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
        if (Math.Abs(CartReference) > TrackHalfLength) CartReference = Math.Clamp(CartReference, -TrackHalfLength, TrackHalfLength);
        if (CartForce > ForceLimit) CartForce = ForceLimit;
        if (Math.Abs(ManualCartForce) > ForceLimit) ManualCartForce = Math.Clamp(ManualCartForce, -ForceLimit, ForceLimit);
        // A paused cart that is now outside a shorter track is put at its end, not left to jump there on Play.
        _simulation.KeepCartOnTrack(TrackHalfLength);
    }
    partial void OnCartReferenceChanged(double value)
    {
        if (!double.IsFinite(value)) { CartReference = 0; return; }
        double bounded = Math.Clamp(value, -TrackHalfLength, TrackHalfLength);
        if (bounded != value) { CartReference = bounded; return; }
        _simulation.ReferenceX = bounded;
        if (IsRunning)
            StatusMessage = string.Create(CultureInfo.InvariantCulture, $"Live cart reference updated: x_ref = {bounded:F2} m");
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
        var controllerPlantDict = UseSeparateControllerPlant ? GetPlantParametersDictionary(_controllerPlant) : null;
        try
        {
            _simulation.Configure(CurrentPlant, SelectedSolver, SelectedController, SelectedStep, SelectedSampleTime, controllerPlantDict);
            _configurationError = null;
        }
        catch (ArgumentException ex)
        {
            _configurationError = ex.Message;
            StatusMessage = ex.Message;
            return;
        }

        foreach (var item in ControllerParameterItems) item.RefreshFromPlant();
        OnPropertyChanged(nameof(ControllerGainsSummary));
        UpdateSupervisorTelemetry();
        ManualCartForce = 0;
        RunState = _simulation.RunState;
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
    private void RebuildControllerPlantParameterItems()
    {
        ControllerPlantParameterItems.Clear();
        foreach (var p in _controllerPlant.GetParameterDescriptors())
            ControllerPlantParameterItems.Add(new(_controllerPlant, p));
    }
    private static void CopyPlantParameters(DoublePendulumPlant source, DoublePendulumPlant target)
    {
        foreach (var p in source.GetParameterDescriptors())
            if (p.Key != "l1" && p.Key != "l2") target.SetParameter(p.Key, source.GetParameter(p.Key));
        target.SetParameter("l1", source.GetParameter("l1"));
        target.SetParameter("l2", source.GetParameter("l2"));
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
    private static Dictionary<string, double> GetPlantParametersDictionary(DoublePendulumPlant plant)
    {
        var descriptors = plant.GetParameterDescriptors();
        var dict = new Dictionary<string, double>(descriptors.Count, StringComparer.Ordinal);
        foreach (var d in descriptors) dict[d.Key] = plant.GetParameter(d.Key);
        return dict;
    }
    private Dictionary<string, double> GetCurrentPlantParametersDictionary() =>
        GetPlantParametersDictionary(CurrentPlant);
    private Dictionary<string, double> GetActiveControllerPlantParametersDictionary() =>
        GetPlantParametersDictionary(UseSeparateControllerPlant ? _controllerPlant : CurrentPlant);
    private void OnPlantParametersChanged()
    {
        foreach (var item in ParameterItems) item.RefreshFromPlant();
        RefreshOpenLoopPoles();
        OnPropertyChanged(nameof(L1)); OnPropertyChanged(nameof(L2));
        RigLimitsChanged();
        if (!IsRunning && !UseSeparateControllerPlant)
        {
            if (SelectedController is ISampledController sampled && SelectedSampleTime >= SimulationLoop.MinSampleTime && SelectedSampleTime <= SimulationLoop.MaxSampleTime)
                sampled.SampleTime = SelectedSampleTime;
            SelectedController.Initialize(GetCurrentPlantParametersDictionary());
            foreach (var item in ControllerParameterItems) item.RefreshFromPlant();
            OnPropertyChanged(nameof(ControllerGainsSummary));
        }
    }
    private void OnControllerPlantParametersChanged()
    {
        foreach (var item in ControllerPlantParameterItems) item.RefreshFromPlant();
        if (!IsRunning && UseSeparateControllerPlant)
        {
            var dict = GetPlantParametersDictionary(_controllerPlant);
            _simulation.SetControllerPlantParameters(dict);
            foreach (var item in ControllerParameterItems) item.RefreshFromPlant();
            OnPropertyChanged(nameof(ControllerGainsSummary));
            UpdateSupervisorTelemetry();
        }
    }
    private void OnFrame(SimulationFrame frame)
    {
        SimulatedTime = frame.State.Time; CurrentX = frame.State.X;
        CurrentTheta1 = frame.State.Theta1; CurrentTheta2 = frame.State.Theta2;
        CurrentDx = frame.State.Dx; CurrentDTheta1 = frame.State.DTheta1; CurrentDTheta2 = frame.State.DTheta2;
        ControlForceU = frame.ControlForceU; DisturbanceForce = frame.DisturbanceForce;
        ActiveDisturbanceTarget = frame.DisturbanceTarget;
        if (frame.RunState == SimulationRunState.LinksLost) RunState = SimulationRunState.LinksLost;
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
        RunState = _simulation.RunState;
        if (_simulation.Fault is not null)
            StatusMessage = _simulation.Fault;
        else if (RunState == SimulationRunState.LinksLost)
            StatusMessage = "Links lost (|θ| > 30°) — cart force switched off (u = 0 N). Press Reset to restart.";
        else if (_configurationError is not null)
            StatusMessage = _configurationError;
        else
            StatusMessage = IsRunning
                ? $"Running — {SelectedController.Name}"
                : RunState == SimulationRunState.Ready
                    ? "Ready — edit initial state, model, controller or solver"
                    : "Paused — edit initial state, model, controller or solver";
    }
    [RelayCommand] private void TogglePlayPause()
    {
        if (IsRunning)
        {
            _simulation.Pause();
        }
        else
        {
            if (_configurationError is not null)
            {
                StatusMessage = _configurationError;
                return;
            }
            if (_simulation.Fault is not null)
            {
                StatusMessage = _simulation.Fault;
                return;
            }
            _simulation.ManualForce = ManualCartForce;
            _simulation.Start();
        }
    }
    [RelayCommand] private void StepOnce()
    {
        if (IsRunning) return;
        if (_configurationError is not null)
        {
            StatusMessage = _configurationError;
            return;
        }
        try
        {
            _simulation.ManualForce = ManualCartForce;
            _simulation.StepOnce();
        }
        catch (Exception ex)
        {
            RunState = _simulation.RunState;
            StatusMessage = _simulation.Fault ?? ex.Message;
        }
    }
    [RelayCommand] private void ResetSimulation()
    {
        _simulation.Reset(new(0, ManualX, ManualTheta1, ManualTheta2, 0, 0, 0));
        ManualCartForce = 0;
        RunState = _simulation.RunState;
        UpdateSupervisorTelemetry();
        StatusMessage = _configurationError ?? "Reset to initial state (zero velocities); Play to simulate";
    }
    [RelayCommand] private void CopyPlantToControllerModel()
    {
        if (IsRunning) return;
        CopyPlantParameters(CurrentPlant, _controllerPlant);
        foreach (var item in ControllerPlantParameterItems) item.RefreshFromPlant();
        if (UseSeparateControllerPlant)
        {
            _simulation.SetControllerPlantParameters(GetPlantParametersDictionary(_controllerPlant));
            foreach (var item in ControllerParameterItems) item.RefreshFromPlant();
            OnPropertyChanged(nameof(ControllerGainsSummary));
            UpdateSupervisorTelemetry();
        }
        StatusMessage = "Copied simulated plant parameters into controller model";
    }
    private void RefreshOpenLoopPoles()
    {
        try { OpenLoopPolesSummary = OpenLoopAnalysis.FormatPoles(CurrentPlant); }
        catch { OpenLoopPolesSummary = "Open-loop poles: unavailable"; }
    }
    public string ExportRunLogCsv()
    {
        if (IsRunning) throw new InvalidOperationException("Pause before exporting CSV.");
        return _simulation.ExportLogCsv();
    }
    [RelayCommand] private void ExportCsv()
    {
        if (IsRunning) { StatusMessage = "Pause before exporting CSV."; return; }
        var dialog = new SaveFileDialog
        {
            Title = "Export Logged Signals (CSV)",
            Filter = "CSV files (*.csv)|*.csv|All files (*.*)|*.*",
            DefaultExt = ".csv",
            FileName = "diplabsim-run.csv"
        };
        if (dialog.ShowDialog() != true) return;
        try
        {
            File.WriteAllText(dialog.FileName, ExportRunLogCsv());
            StatusMessage = $"Exported {_simulation.LoggedSampleCount} samples to {Path.GetFileName(dialog.FileName)}";
        }
        catch (Exception ex)
        {
            StatusMessage = $"Could not export CSV: {ex.Message}";
        }
    }
    public bool TryLoadScenarioJson(string json, out IReadOnlyList<string> problems)
    {
        if (IsRunning)
        {
            problems = ["Pause before loading a scenario."];
            StatusMessage = problems[0];
            return false;
        }
        if (!SimulationScenario.TryDeserialize(json, out var scenario, out var errorList, TrackHalfLength, ForceLimit) || scenario is null)
        {
            problems = errorList;
            StatusMessage = $"Scenario file refused: {string.Join(" ", errorList)}";
            return false;
        }
        _loadedScenario = scenario;
        _simulation.SetScenario(scenario);
        LoadedScenarioName = $"{scenario.Name} ({scenario.Events.Count} events)";
        HasLoadedScenario = true;
        StatusMessage = $"Loaded scenario: {LoadedScenarioName}";
        problems = Array.Empty<string>();
        return true;
    }
    [RelayCommand] private void LoadScenario()
    {
        if (IsRunning) return;
        var dialog = new OpenFileDialog
        {
            Title = "Load JSON Scenario",
            Filter = "JSON files (*.json)|*.json|All files (*.*)|*.*",
            DefaultExt = ".json"
        };
        if (dialog.ShowDialog() != true) return;
        try
        {
            string json = File.ReadAllText(dialog.FileName);
            TryLoadScenarioJson(json, out _);
        }
        catch (Exception ex)
        {
            StatusMessage = $"Could not load scenario: {ex.Message}";
        }
    }
    [RelayCommand] private void LoadSampleS7Scenario()
    {
        if (IsRunning) return;
        TryLoadScenarioJson(SimulationScenario.CreateReferenceS7().Serialize(), out _);
    }
    [RelayCommand] private void ClearScenario()
    {
        if (IsRunning) return;
        _loadedScenario = null;
        _simulation.SetScenario(null);
        LoadedScenarioName = "None";
        HasLoadedScenario = false;
        StatusMessage = "Cleared loaded scenario";
    }
    [RelayCommand] private void SaveConfiguration()
    {
        var dialog = new SaveFileDialog
        {
            Title = "Save Simulation Configuration",
            Filter = "JSON files (*.json)|*.json|All files (*.*)|*.*",
            DefaultExt = ".json",
            FileName = "diplabsim-parameters.json"
        };
        if (dialog.ShowDialog() != true) return;
        try
        {
            File.WriteAllText(dialog.FileName, ExportConfigurationJson());
            StatusMessage = $"Saved configuration to {Path.GetFileName(dialog.FileName)}";
        }
        catch (Exception ex)
        {
            StatusMessage = $"Could not save configuration: {ex.Message}";
        }
    }
    [RelayCommand] private void LoadConfiguration()
    {
        if (IsRunning) return;
        var dialog = new OpenFileDialog
        {
            Title = "Load Simulation Configuration",
            Filter = "JSON files (*.json)|*.json|All files (*.*)|*.*",
            DefaultExt = ".json"
        };
        if (dialog.ShowDialog() != true) return;
        try
        {
            string json = File.ReadAllText(dialog.FileName);
            if (TryImportConfigurationJson(json, out var problems))
                StatusMessage = $"Loaded configuration from {Path.GetFileName(dialog.FileName)}";
            else
                StatusMessage = $"Configuration file refused: {string.Join(" ", problems)}";
        }
        catch (Exception ex)
        {
            StatusMessage = $"Could not load configuration: {ex.Message}";
        }
    }

    public string ExportConfigurationJson()
    {
        int plantIdx = ReferenceEquals(CurrentPlant, _model2) ? 1 : 0;
        int solverIdx = SelectedSolver switch
        {
            ForwardEulerSolver => 0,
            HeunSolver => 1,
            BackwardEulerSolver => 3,
            _ => 2
        };
        int ctrlIdx = SelectedController switch
        {
            CascadePidController => 1,
            SwingUpSupervisorController => 2,
            OpenLoopController => 3,
            _ => 0
        };
        double outputInterval = Math.Max(0.01, SelectedStep);
        outputInterval = Math.Round(outputInterval / SelectedStep) * SelectedStep;

        var cfg = new SimulationConfiguration
        {
            FormatVersion = SimulationConfiguration.CurrentFormatVersion,
            StepSize = SelectedStep,
            SampleTime = SelectedSampleTime,
            FinalTime = 120.0,
            OutputInterval = outputInterval,
            Reference = CartReference,
            PlantModel = plantIdx,
            Solver = solverIdx,
            Controller = ctrlIdx,
            InitialX = ManualX,
            InitialTheta1 = ManualTheta1,
            InitialTheta2 = ManualTheta2,
            PlantParameters = GetCurrentPlantParametersDictionary(),
            ControllerPlantParameters = UseSeparateControllerPlant ? GetPlantParametersDictionary(_controllerPlant) : null,
            LqrParameters = ReadComponentDictionary(_lqrController),
            CascadePidParameters = ReadComponentDictionary(_cascadePidController),
            SwingUpParameters = ReadComponentDictionary(_swingUpSupervisor),
            Scenario = _loadedScenario
        };
        return cfg.Serialize();
    }

    public bool TryImportConfigurationJson(string json, out IReadOnlyList<string> problems)
    {
        if (!SimulationConfiguration.TryDeserialize(json, out var cfg, out var errorList) || cfg is null)
        {
            problems = errorList;
            StatusMessage = $"Configuration file refused: {string.Join(" ", errorList)}";
            return false;
        }

        _simulation.Pause();
        _synchronizing = true;
        try
        {
            var targetPlant = cfg.PlantModel == 1 ? _model2 : _model1;
            ApplyPlantDictionary(cfg.PlantParameters, _model1);
            ApplyPlantDictionary(cfg.PlantParameters, _model2);
            CurrentPlant = targetPlant;

            if (cfg.ControllerPlantParameters is not null)
            {
                ApplyPlantDictionary(cfg.ControllerPlantParameters, _controllerPlant);
                UseSeparateControllerPlant = true;
            }
            else
            {
                UseSeparateControllerPlant = false;
            }

            ApplyComponentDictionary(cfg.LqrParameters, _lqrController);
            ApplyComponentDictionary(cfg.CascadePidParameters, _cascadePidController);
            ApplyComponentDictionary(cfg.SwingUpParameters, _swingUpSupervisor);

            SelectedSolver = AvailableSolvers[cfg.Solver];
            SelectedStep = cfg.StepSize;
            SelectedSampleTime = cfg.SampleTime;
            SelectedController = cfg.Controller switch
            {
                1 => _cascadePidController,
                2 => _swingUpSupervisor,
                3 => _openLoopController,
                _ => _lqrController
            };

            ManualX = cfg.InitialX;
            ManualTheta1 = cfg.InitialTheta1;
            ManualTheta2 = cfg.InitialTheta2;
            CartReference = cfg.Reference;
            _simulation.ReferenceX = cfg.Reference;
        }
        finally
        {
            _synchronizing = false;
        }

        RebuildParameterItems();
        RebuildControllerParameterItems();
        foreach (var item in ControllerPlantParameterItems) item.RefreshFromPlant();
        _loadedScenario = cfg.Scenario;
        _simulation.SetScenario(cfg.Scenario);
        LoadedScenarioName = cfg.Scenario is null ? "None" : $"{cfg.Scenario.Name} ({cfg.Scenario.Events.Count} events)";
        HasLoadedScenario = cfg.Scenario is not null;
        RefreshOpenLoopPoles();
        OnPropertyChanged(nameof(IsSwingUpSupervisorActive));
        OnPropertyChanged(nameof(L1)); OnPropertyChanged(nameof(L2));
        RigLimitsChanged();
        Configure();
        ResetSimulation();
        problems = Array.Empty<string>();
        return true;
    }

    private static Dictionary<string, double> ReadComponentDictionary(IConfigurableComponent component)
    {
        var descriptors = component.GetParameterDescriptors();
        var dict = new Dictionary<string, double>(descriptors.Count, StringComparer.Ordinal);
        foreach (var d in descriptors) dict[d.Key] = component.GetParameter(d.Key);
        return dict;
    }

    private static void ApplyComponentDictionary(Dictionary<string, double> values, IConfigurableComponent component)
    {
        foreach (var d in component.GetParameterDescriptors())
            if (values.TryGetValue(d.Key, out double v))
                component.SetParameter(d.Key, Math.Clamp(v, d.MinValue, d.MaxValue));
    }

    private static void ApplyPlantDictionary(Dictionary<string, double> values, DoublePendulumPlant plant)
    {
        foreach (var d in plant.GetParameterDescriptors())
            if (d.Key != "l1" && d.Key != "l2" && values.TryGetValue(d.Key, out double v))
                plant.SetParameter(d.Key, v);
        if (values.TryGetValue("l1", out double l1)) plant.SetParameter("l1", Math.Min(l1, plant.GetParameter("L1")));
        if (values.TryGetValue("l2", out double l2)) plant.SetParameter("l2", Math.Min(l2, plant.GetParameter("L2")));
    }
    [RelayCommand] private void StopCartForce() => ManualCartForce = 0;
    [RelayCommand] private void SetReferenceNegativeHalf() => CartReference = Math.Clamp(-0.5, -TrackHalfLength, TrackHalfLength);
    [RelayCommand] private void SetReferenceZero() => CartReference = 0.0;
    [RelayCommand] private void SetReferencePositiveHalf() => CartReference = Math.Clamp(0.5, -TrackHalfLength, TrackHalfLength);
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
        var dict = GetActiveControllerPlantParametersDictionary();
        if (SelectedController is LqrController lqr)
            lqr.AutoCalculateOptimalParameters(dict);
        else if (SelectedController is CascadePidController pid)
            pid.AutoCalculateOptimalParameters(dict);
        else if (SelectedController is SwingUpSupervisorController supervisor)
            supervisor.AutoCalculateOptimalParameters(dict);
        foreach (var item in ControllerParameterItems) item.RefreshFromPlant();
        OnPropertyChanged(nameof(ControllerGainsSummary));
        StatusMessage = $"Auto-calculated optimal {SelectedController.Name} parameters for controller plant model";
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
        _controllerPlant.ParametersChanged -= OnControllerPlantParametersChanged;
        _simulation.FrameAvailable -= OnFrame;
        _simulation.StateChanged -= OnEngineStateChanged;
        _simulation.Dispose();
        _lqrController.Dispose();
        _cascadePidController.Dispose();
        _swingUpSupervisor.Dispose();
        _openLoopController.Dispose();
    }
}
