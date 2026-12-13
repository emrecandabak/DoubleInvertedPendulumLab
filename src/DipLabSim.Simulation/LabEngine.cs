using System.Globalization;
using System.Collections.Concurrent;

namespace DipLabSim.Simulation;

/// <summary>
/// Deterministic step-by-step DIPC simulation state (identical numerical step order to the
/// WPF SimulationLoop, with no threads, clocks or timers). Named SimulationRun rather than
/// Simulation to avoid namespace/type collision CS0118 in DipLabSim.Api (Guide Section 5.1).
/// </summary>
internal sealed class SimulationRun
{
    public const double LinksLostAngleLimit = 30.0 * Math.PI / 180.0;

    private readonly DoublePendulumPlant _plant;
    private readonly IOdeSolver _solver;
    private readonly IController _controller;
    private readonly bool _isOpenLoop;
    private readonly double _dt;
    private readonly double _sampleTime;
    private readonly int _stepsPerControlSample;
    private readonly bool _supervisorEnabled;
    private readonly long _totalSteps;
    private readonly double _xlim; // track half length x_lim (m), DLS.F.6
    private readonly double _umax; // actuator force limit u_max (N), DLS.F.7
    private readonly string _openLoopPolesSummary;
    private readonly ScenarioEvent[] _scenarioEvents;

    private long _completedSteps;
    private int _nextScenarioEventIndex;
    private PendulumState _state;
    private PendulumState _reference;
    private double _manualForce;
    private double _cartPulseForce;
    private double _cartPulseUntil;
    private double _disturbanceForce;
    private double _disturbanceUntil;
    private DisturbanceTarget _disturbanceTarget = DisturbanceTarget.UpperLinkTip;

    private double _heldControllerForce;
    private bool _linksLost;
    private SimulationRunState _runState = SimulationRunState.Ready;
    private string? _fault;

    private double _lastAppliedControlU;
    private double _lastControllerForce;
    private double _lastActiveManualForce;
    private double _lastActiveDisturbance;
    private double _intervalPeakDisturbance;
    private DisturbanceTarget _intervalPeakDisturbanceTarget = DisturbanceTarget.UpperLinkTip;
    private double _intervalPeakManualForce;
    private double _intervalPeakControlU;
    private bool _hasIntervalPeak;

    public SimulationRun(
        DoublePendulumPlant plant,
        IOdeSolver solver,
        IController controller,
        bool isOpenLoop,
        double stepSize,
        long totalSteps,
        PendulumState initialState,
        double initialReference)
        : this(plant, solver, controller, isOpenLoop, stepSize, totalSteps, initialState, initialReference, DpcLinearizer.DefaultSampleTime, null)
    {
    }

    public SimulationRun(
        DoublePendulumPlant plant,
        IOdeSolver solver,
        IController controller,
        bool isOpenLoop,
        double stepSize,
        long totalSteps,
        PendulumState initialState,
        double initialReference,
        double sampleTime)
        : this(plant, solver, controller, isOpenLoop, stepSize, totalSteps, initialState, initialReference, sampleTime, null)
    {
    }

    public SimulationRun(
        DoublePendulumPlant plant,
        IOdeSolver solver,
        IController controller,
        bool isOpenLoop,
        double stepSize,
        long totalSteps,
        PendulumState initialState,
        double initialReference,
        double sampleTime,
        SimulationScenario? scenario)
    {
        _plant = plant;
        _solver = solver;
        _controller = controller;
        _isOpenLoop = isOpenLoop;
        _dt = stepSize;
        _sampleTime = sampleTime;
        _stepsPerControlSample = Math.Max(1, (int)Math.Round(sampleTime / stepSize));
        _supervisorEnabled = !isOpenLoop && (controller is not IRunSupervisedController supervised || supervised.EnableLinksLostSupervisor);
        _totalSteps = totalSteps;
        _xlim = plant.TrackHalfLength;
        _umax = plant.ForceLimit;
        _openLoopPolesSummary = TryComputePolesSummary(plant);
        _scenarioEvents = scenario is null ? [] : scenario.SortedEvents();
        _state = initialState with { X = Math.Clamp(initialState.X, -_xlim, _xlim) };
        _reference = new PendulumState(0, Math.Clamp(initialReference, -_xlim, _xlim), 0, 0, 0, 0, 0);
    }

    private static string TryComputePolesSummary(DoublePendulumPlant plant)
    {
        try { return OpenLoopAnalysis.FormatPoles(plant); }
        catch { return string.Empty; }
    }

    public double StepSize => _dt;
    public double SampleTime => _sampleTime;
    public double TrackHalfLength => _xlim;
    public double ForceLimit => _umax;
    public bool Finished => _completedSteps >= _totalSteps || _runState == SimulationRunState.StoppedOnFault;
    public SimulationRunState RunState => _runState;
    public string? Fault => _fault;
    public bool IsLinksLost => _linksLost;

    public void MarkCompleted()
    {
        if (_runState != SimulationRunState.LinksLost && _runState != SimulationRunState.StoppedOnFault)
            _runState = SimulationRunState.Completed;
    }

    public void MarkStopped()
    {
        if (_runState != SimulationRunState.LinksLost && _runState != SimulationRunState.StoppedOnFault && _runState != SimulationRunState.Completed)
            _runState = SimulationRunState.Stopped;
    }

    public void SetReference(double value)
    {
        if (!double.IsFinite(value)) return;
        _reference = _reference with { X = Math.Clamp(value, -_xlim, _xlim) };
    }

    public void SetManualCartForce(double force)
    {
        if (!double.IsFinite(force)) return;
        _manualForce = Math.Clamp(force, -_umax, _umax);
    }

    public void PulseCart(double force, double duration)
    {
        if (!double.IsFinite(force) || !double.IsFinite(duration) || duration <= 0) return;
        _cartPulseForce = Math.Clamp(force, -_umax, _umax);
        _cartPulseUntil = _state.Time + Math.Ceiling(Math.Clamp(duration, 0.001, 5.0) / _dt) * _dt;
    }

    public void PushLink(DisturbanceTarget target, double force, double duration)
    {
        if (!Enum.IsDefined(target) || !double.IsFinite(force) || !double.IsFinite(duration) || duration <= 0) return;
        _disturbanceTarget = target;
        _disturbanceForce = Math.Clamp(force, -30.0, 30.0);
        _disturbanceUntil = _state.Time + Math.Ceiling(Math.Clamp(duration, 0.001, 5.0) / _dt) * _dt;
    }

    public void ResetIntervalPeaks()
    {
        _intervalPeakDisturbance = 0.0;
        _intervalPeakDisturbanceTarget = _disturbanceTarget;
        _intervalPeakManualForce = 0.0;
        _intervalPeakControlU = 0.0;
        _hasIntervalPeak = false;
    }

    public void StepOnce()
    {
        if (_runState == SimulationRunState.StoppedOnFault)
            throw new InvalidOperationException(_fault ?? "Simulation stopped on a fault.");

        while (_nextScenarioEventIndex < _scenarioEvents.Length
               && _scenarioEvents[_nextScenarioEventIndex].Time <= _state.Time + _dt * 1e-6)
        {
            ApplyScenarioEvent(_scenarioEvents[_nextScenarioEventIndex]);
            _nextScenarioEventIndex++;
        }

        double force = _state.Time < _disturbanceUntil - _dt * 1e-6 ? _disturbanceForce : 0.0;
        _plant.DisturbanceTarget = _disturbanceTarget;
        double cartPulse = _state.Time < _cartPulseUntil - _dt * 1e-6 ? _cartPulseForce : 0.0;
        double activeManual = _manualForce + cartPulse;

        if (_supervisorEnabled && !_linksLost && ExceedsLinksLostLimit(in _state))
        {
            _linksLost = true;
            _runState = SimulationRunState.LinksLost;
        }

        double controllerForce;
        double u;
        if (_linksLost)
        {
            _heldControllerForce = 0.0;
            controllerForce = 0.0;
            u = 0.0;
        }
        else
        {
            if (_isOpenLoop)
            {
                _heldControllerForce = 0.0;
            }
            else if (_completedSteps % _stepsPerControlSample == 0)
            {
                double sampledForce;
                try
                {
                    sampledForce = _controller.ComputeControlInput(in _state, in _reference, _sampleTime);
                }
                catch (Exception ex)
                {
                    string msg = FormatControllerFault(_controller.Name, _state.Time, $"{ex.GetType().Name}: {ex.Message}");
                    RecordFault(msg);
                    throw new InvalidOperationException(msg, ex);
                }

                if (!double.IsFinite(sampledForce))
                {
                    string cause = double.IsNaN(sampledForce) ? "returned not a number (NaN)" : "returned infinity";
                    string msg = FormatControllerFault(_controller.Name, _state.Time, cause);
                    RecordFault(msg);
                    throw new ArithmeticException(msg);
                }
                _heldControllerForce = sampledForce;
            }
            controllerForce = _heldControllerForce;
            u = Math.Clamp(controllerForce + activeManual, -_umax, _umax);
        }

        PendulumState next;
        try
        {
            next = _solver.Step(_plant, _state, u, force, _dt);
        }
        catch (Exception ex)
        {
            RecordFault(ex.Message);
            throw;
        }

        string? numericalFault = DescribeNumericalFault(in next, _state.Time + _dt);
        if (numericalFault is not null)
        {
            RecordFault(numericalFault);
            throw new ArithmeticException(numericalFault);
        }

        if (next.X >= _xlim)
            next = next with { X = _xlim, Dx = next.Dx > 0 ? 0.0 : next.Dx };
        else if (next.X <= -_xlim)
            next = next with { X = -_xlim, Dx = next.Dx < 0 ? 0.0 : next.Dx };

        if (_supervisorEnabled && !_linksLost && ExceedsLinksLostLimit(in next))
        {
            _linksLost = true;
            _runState = SimulationRunState.LinksLost;
        }
        else if (!_linksLost)
        {
            _runState = SimulationRunState.Running;
        }

        _state = next;
        _lastAppliedControlU = u;
        _lastControllerForce = controllerForce;
        _lastActiveManualForce = activeManual;
        _lastActiveDisturbance = force;
        if (!_hasIntervalPeak || Math.Abs(force) > Math.Abs(_intervalPeakDisturbance))
        {
            _intervalPeakDisturbance = force;
            _intervalPeakDisturbanceTarget = _disturbanceTarget;
        }
        if (!_hasIntervalPeak || Math.Abs(activeManual) > Math.Abs(_intervalPeakManualForce))
            _intervalPeakManualForce = activeManual;
        if (!_hasIntervalPeak || Math.Abs(u) > Math.Abs(_intervalPeakControlU))
            _intervalPeakControlU = u;
        _hasIntervalPeak = true;
        _completedSteps++;
    }

    private void ApplyScenarioEvent(ScenarioEvent ev)
    {
        switch (ev.Kind)
        {
            case ScenarioEventKind.SetReference:
                SetReference(ev.Value);
                break;
            case ScenarioEventKind.PushLink:
                PushLink(ev.Target, ev.Value, ev.Duration);
                break;
            case ScenarioEventKind.PulseCart:
                PulseCart(ev.Value, ev.Duration);
                break;
            case ScenarioEventKind.SetManualCartForce:
                SetManualCartForce(ev.Value);
                break;
        }
    }

    private void RecordFault(string message)
    {
        _fault = message;
        _runState = SimulationRunState.StoppedOnFault;
    }

    private static bool ExceedsLinksLostLimit(in PendulumState s) =>
        Math.Abs(s.Theta1) > LinksLostAngleLimit || Math.Abs(s.Theta2) > LinksLostAngleLimit;

    internal static string FormatControllerFault(string controllerName, double time, string cause) =>
        string.Create(CultureInfo.InvariantCulture, $"Controller fault ({controllerName}) at t = {time:0.000######} s: {cause}");

    public Frame Snapshot(bool preserveIntervalPeaks = false)
    {
        double dist = preserveIntervalPeaks && _hasIntervalPeak && Math.Abs(_intervalPeakDisturbance) > Math.Abs(_lastActiveDisturbance)
            ? _intervalPeakDisturbance
            : _lastActiveDisturbance;
        var target = preserveIntervalPeaks && _hasIntervalPeak && Math.Abs(_intervalPeakDisturbance) > Math.Abs(_lastActiveDisturbance)
            ? _intervalPeakDisturbanceTarget
            : _disturbanceTarget;
        double manual = preserveIntervalPeaks && _hasIntervalPeak && Math.Abs(_intervalPeakManualForce) > Math.Abs(_lastActiveManualForce)
            ? _intervalPeakManualForce
            : _lastActiveManualForce;
        double u = preserveIntervalPeaks && _hasIntervalPeak && Math.Abs(_intervalPeakManualForce) > Math.Abs(_lastActiveManualForce)
            ? _intervalPeakControlU
            : _lastAppliedControlU;
        return CreateFrame(
            in _state,
            _isOpenLoop ? null : _reference.X,
            u,
            _lastControllerForce,
            manual,
            dist,
            target,
            _plant,
            _controller,
            _runState,
            _openLoopPolesSummary);
    }

    internal static Frame CreateFrame(
        in PendulumState s,
        double? referenceX,
        double controlU,
        double controllerForce,
        double manualCartForce,
        double disturbanceForce,
        DisturbanceTarget disturbanceTarget,
        DoublePendulumPlant plant,
        IController controller,
        SimulationRunState runState = SimulationRunState.Ready,
        string? openLoopPolesSummary = null)
    {
        double l1 = plant.GetParameter("L1");
        double l2 = plant.GetParameter("L2");
        double j1x = s.X + l1 * Math.Sin(s.Theta1);
        double j1y = l1 * Math.Cos(s.Theta1);
        double tip2x = j1x + l2 * Math.Sin(s.Theta2);
        double tip2y = j1y + l2 * Math.Cos(s.Theta2);

        SupervisorMode? supMode = null;
        string? supStatus = null;
        double? lyapRatio = null;
        double? preGateAlpha = null;
        bool hasPredWin = false;
        double? predWinTime = null;

        if (controller is SwingUpSupervisorController sup)
        {
            supMode = sup.Mode;
            supStatus = sup.SwitchStatusSummary;
            double ratio = sup.LyapunovRatio;
            lyapRatio = double.IsFinite(ratio) ? ratio : null;
            preGateAlpha = sup.GetParameter("Alpha");
            hasPredWin = sup.HasPredictedSwitchWindow;
            double tWin = sup.PredictedWindowTime;
            predWinTime = hasPredWin && double.IsFinite(tWin) ? tWin : null;
        }

        string gainsSummary = controller switch
        {
            LqrController lqr => lqr.GainsSummary,
            CascadePidController pid => pid.GainsSummary,
            SwingUpSupervisorController supervisor => supervisor.GainsSummary,
            _ => "Open-loop mode (u = 0 N)"
        };

        return new Frame(
            Time: s.Time,
            X: s.X,
            Theta1: s.Theta1,
            Theta2: s.Theta2,
            Dx: s.Dx,
            DTheta1: s.DTheta1,
            DTheta2: s.DTheta2,
            Reference: referenceX,
            Control: controlU,
            ControllerForce: controllerForce,
            ManualCartForce: manualCartForce,
            DisturbanceForce: disturbanceForce,
            DisturbanceTarget: disturbanceTarget,
            L1: l1,
            L2: l2,
            Joint1X: j1x,
            Joint1Y: j1y,
            Tip2X: tip2x,
            Tip2Y: tip2y,
            SupervisorMode: supMode,
            SupervisorStatus: supStatus,
            LyapunovRatio: lyapRatio,
            PreGateAlpha: preGateAlpha,
            HasPredictedWindow: hasPredWin,
            PredictedWindowTime: predWinTime,
            GainsSummary: gainsSummary,
            RunState: runState,
            OpenLoopPolesSummary: openLoopPolesSummary ?? TryComputePolesSummary(plant));
    }

    /// <summary>
    /// Null while the state is usable. Otherwise the message of DLS.F.18: the time of the
    /// faulty step and the variable that went wrong. Text is built only on the fault path,
    /// so a normal step allocates nothing. Kept identical in DipLabSim.Engine and DipLabSim.Simulation.
    /// </summary>
    internal static string? DescribeNumericalFault(in PendulumState n, double time)
    {
        string? problem =
            NotFinite(n.X, "x (cart position)")
            ?? NotFinite(n.Theta1, "theta1 (lower-link angle)")
            ?? NotFinite(n.Theta2, "theta2 (upper-link angle)")
            ?? NotFinite(n.Dx, "dx/dt (cart velocity)")
            ?? NotFinite(n.DTheta1, "dtheta1/dt (lower-link rate)")
            ?? NotFinite(n.DTheta2, "dtheta2/dt (upper-link rate)")
            ?? AboveLimit(n.X, 100.0, "x (cart position)", "m")
            ?? AboveLimit(n.Dx, 1000.0, "dx/dt (cart velocity)", "m/s")
            ?? AboveLimit(n.DTheta1, 10000.0, "dtheta1/dt (lower-link rate)", "rad/s")
            ?? AboveLimit(n.DTheta2, 10000.0, "dtheta2/dt (upper-link rate)", "rad/s");
        return problem is null
            ? null
            : string.Create(CultureInfo.InvariantCulture, $"Numerical fault at t = {time:0.000######} s: {problem}. Reduce the step or the force, then reset.");
    }

    private static string? NotFinite(double value, string name) =>
        double.IsFinite(value) ? null : name + (double.IsNaN(value) ? " is not a number (NaN)" : " is infinite");

    private static string? AboveLimit(double value, double limit, string name, string unit) =>
        Math.Abs(value) <= limit
            ? null
            : string.Create(CultureInfo.InvariantCulture, $"{name} = {value:G6} {unit} is beyond the numerical limit of {limit:G} {unit}");

}

/// <summary>
/// One run. Run hands out one frame per output interval, as fast as it is asked, and knows
/// nothing about clocks, threads, sockets or pages. Live inputs wait in a lock-free queue
/// and are applied between two frames on the caller's own thread.
/// </summary>
public sealed class LabEngine
{
    private readonly LabParameters _parameters;
    private readonly SimulationRun _simulation;
    private readonly ConcurrentQueue<Action> _commands = new();

    public LabEngine(LabParameters parameters)
    {
        ArgumentNullException.ThrowIfNull(parameters);
        var problems = parameters.Problems();
        if (problems.Count > 0)
            throw new ArgumentException(string.Join(" ", problems), nameof(parameters));

        _parameters = parameters;
        _simulation = BuildRun(parameters);
    }

    /// <summary>
    /// Bounded, evenly spaced log of every frame handed out (DLS.P.9). Read it from the thread
    /// that enumerates <see cref="Run"/>, or after the run.
    /// </summary>
    public RunLog Log { get; } = new();

    /// <summary>Half length of the track x_lim (m) of this run.</summary>
    public double TrackHalfLength => _simulation.TrackHalfLength;

    /// <summary>Actuator force limit u_max (N) of this run.</summary>
    public double ForceLimit => _simulation.ForceLimit;

    /// <summary>Controller sample time Ts (s) of this run.</summary>
    public double SampleTime => _simulation.SampleTime;

    /// <summary>Current run state (DLS.F.31, F.32, F.28).</summary>
    public SimulationRunState RunState => _simulation.RunState;

    /// <summary>Fault message if the run stopped on a fault; otherwise null.</summary>
    public string? Fault => _simulation.Fault;

    /// <summary>True when the run has no final time and goes on until it is stopped.</summary>
    public bool RunsUntilStopped => _parameters.FinalTime == 0;

    /// <summary>Live cart position reference input (m). Takes effect before the next frame.</summary>
    public void SetReference(double value) => _commands.Enqueue(() => ApplyReference(value));

    /// <summary>Live continuous manual cart force (N). Takes effect before the next frame.</summary>
    public void SetManualCartForce(double force) => _commands.Enqueue(() => ApplyManualCartForce(force));

    /// <summary>Live momentary cart force pulse (N, s). Takes effect before the next frame.</summary>
    public void PulseCart(double force, double duration) => _commands.Enqueue(() => ApplyPulseCart(force, duration));

    /// <summary>Live horizontal force pulse at LowerLinkTip or UpperLinkTip (N, s). Takes effect before the next frame.</summary>
    public void PushLink(DisturbanceTarget target, double force, double duration) =>
        _commands.Enqueue(() => ApplyPushLink(target, force, duration));

    /// <summary>
    /// The whole run, one frame at a time. Nothing is computed until a frame is asked for.
    /// </summary>
    public IEnumerable<Frame> Run(CancellationToken cancel = default)
    {
        int stepsPerFrame = (int)Math.Round(_parameters.OutputInterval / _simulation.StepSize);

        Log.Clear();
        yield return Logged(_simulation.Snapshot(preserveIntervalPeaks: false));
        while (!_simulation.Finished && !cancel.IsCancellationRequested)
        {
            while (_commands.TryDequeue(out var command)) command();

            _simulation.ResetIntervalPeaks();
            for (int k = 0; k < stepsPerFrame && !_simulation.Finished; k++)
                _simulation.StepOnce();

            if (_simulation.Finished)
                _simulation.MarkCompleted();

            yield return Logged(_simulation.Snapshot(preserveIntervalPeaks: stepsPerFrame > 1));
        }
        if (cancel.IsCancellationRequested)
            _simulation.MarkStopped();
    }

    private Frame Logged(Frame f)
    {
        Log.Add(new RunLogSample(f.Time, f.X, f.Theta1, f.Theta2, f.Dx, f.DTheta1, f.DTheta2, f.Control, f.DisturbanceForce));
        return f;
    }

    // ---- rig-specific construction, live inputs, and frame snapshot ----

    internal static (DoublePendulumPlant plant, IOdeSolver solver, IController controller, bool isOpenLoop) BuildComponents(
        LabParameters parameters)
    {
        DoublePendulumPlant plant = parameters.PlantModel switch
        {
            PlantModelKind.NewtonEuler => new NewtonEulerPlant(),
            _ => new NonlinearEulerLagrangePlant()
        };

        // Apply L1/L2 before l1/l2 so COM clamping never rejects valid pairs.
        foreach (var d in plant.GetParameterDescriptors())
        {
            if (d.Key != "l1" && d.Key != "l2" && parameters.PlantParameters.TryGetValue(d.Key, out double v))
                plant.SetParameter(d.Key, v);
        }
        if (parameters.PlantParameters.TryGetValue("l1", out double r1))
            plant.SetParameter("l1", Math.Min(r1, plant.GetParameter("L1")));
        if (parameters.PlantParameters.TryGetValue("l2", out double r2))
            plant.SetParameter("l2", Math.Min(r2, plant.GetParameter("L2")));

        IOdeSolver solver = parameters.Solver switch
        {
            SolverKind.ForwardEuler => new ForwardEulerSolver(),
            SolverKind.Heun => new HeunSolver(),
            SolverKind.BackwardEuler => new BackwardEulerSolver(),
            _ => new Rk4Solver()
        };

        var plantDict = new Dictionary<string, double>(StringComparer.Ordinal);
        foreach (var d in plant.GetParameterDescriptors())
            plantDict[d.Key] = plant.GetParameter(d.Key);

        var controllerPlantDict = BuildControllerPlantDictionary(parameters, plantDict);

        IController controller;
        bool isOpenLoop = false;
        switch (parameters.Controller)
        {
            case ControllerKind.CascadePid:
            {
                var pid = new CascadePidController { SampleTime = parameters.SampleTime };
                pid.Initialize(controllerPlantDict);
                foreach (var d in pid.GetParameterDescriptors())
                {
                    if (parameters.CascadePidParameters.TryGetValue(d.Key, out double v))
                        pid.SetParameter(d.Key, Math.Clamp(v, d.MinValue, d.MaxValue));
                }
                pid.Reset();
                controller = pid;
                break;
            }
            case ControllerKind.SwingUpSupervisor:
            {
                var sup = new SwingUpSupervisorController { SampleTime = parameters.SampleTime };
                sup.Initialize(controllerPlantDict);
                foreach (var d in sup.GetParameterDescriptors())
                {
                    if (parameters.SwingUpParameters.TryGetValue(d.Key, out double v))
                        sup.SetParameter(d.Key, Math.Clamp(v, d.MinValue, d.MaxValue));
                }
                sup.Reset();
                controller = sup;
                break;
            }
            case ControllerKind.OpenLoop:
            {
                var open = new OpenLoopController();
                open.Initialize(controllerPlantDict);
                open.Reset();
                controller = open;
                isOpenLoop = true;
                break;
            }
            default:
            {
                var lqr = new LqrController { SampleTime = parameters.SampleTime };
                foreach (var d in lqr.GetParameterDescriptors())
                {
                    if (parameters.LqrParameters.TryGetValue(d.Key, out double v))
                        lqr.SetParameter(d.Key, Math.Clamp(v, d.MinValue, d.MaxValue));
                }
                lqr.Initialize(controllerPlantDict);
                lqr.Reset();
                controller = lqr;
                break;
            }
        }

        return (plant, solver, controller, isOpenLoop);
    }

    internal static Dictionary<string, double> BuildControllerPlantDictionary(
        LabParameters parameters,
        Dictionary<string, double> simulatedPlantDict)
    {
        if (parameters.ControllerPlantParameters is null)
            return simulatedPlantDict;

        var dict = new Dictionary<string, double>(simulatedPlantDict, StringComparer.Ordinal);
        foreach (var kvp in parameters.ControllerPlantParameters)
            dict[kvp.Key] = kvp.Value;
        if (dict.TryGetValue("L1", out double l1) && dict.TryGetValue("l1", out double r1))
            dict["l1"] = Math.Min(r1, l1);
        if (dict.TryGetValue("L2", out double l2) && dict.TryGetValue("l2", out double r2))
            dict["l2"] = Math.Min(r2, l2);
        return dict;
    }

    private static SimulationRun BuildRun(LabParameters parameters)
    {
        var (plant, solver, controller, isOpenLoop) = BuildComponents(parameters);
        int stepsPerFrame = (int)Math.Round(parameters.OutputInterval / parameters.StepSize);
        // FinalTime 0: a live run that goes on until it is stopped (no upper limit, DLS.P.9).
        // A final time too far away to count in steps (beyond ~3e8 years at 1 ms) is the same as none.
        double steps = Math.Round(parameters.FinalTime / parameters.OutputInterval) * stepsPerFrame;
        long totalSteps = parameters.FinalTime == 0 || steps >= long.MaxValue / 2
            ? long.MaxValue
            : (long)steps;
        var initialState = new PendulumState(
            0.0,
            parameters.InitialX,
            parameters.InitialTheta1,
            parameters.InitialTheta2,
            0.0,
            0.0,
            0.0);

        return new SimulationRun(
            plant,
            solver,
            controller,
            isOpenLoop,
            parameters.StepSize,
            totalSteps,
            initialState,
            parameters.Reference,
            parameters.SampleTime,
            parameters.Scenario);
    }

    private void ApplyReference(double value) => _simulation.SetReference(value);
    private void ApplyManualCartForce(double force) => _simulation.SetManualCartForce(force);
    private void ApplyPulseCart(double force, double duration) => _simulation.PulseCart(force, duration);
    private void ApplyPushLink(DisturbanceTarget target, double force, double duration) =>
        _simulation.PushLink(target, force, duration);

    private Frame Snapshot() => _simulation.Snapshot();
}
