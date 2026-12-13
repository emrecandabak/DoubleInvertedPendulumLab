using System.Globalization;
using System.Diagnostics;
using System.Threading.Channels;
using DipLabSim.Core;

namespace DipLabSim.Engine;

/// <summary>Background physics with fixed simulation steps. UI consumes a bounded
/// latest-frame channel; rendering cadence never determines numerical step size.
/// Configure/parameter/state edits require Pause(), which joins the worker first.</summary>
public sealed class SimulationLoop : IDisposable
{
    private readonly Channel<SimulationFrame> _frames = Channel.CreateBounded<SimulationFrame>(
        new BoundedChannelOptions(256) { SingleReader = true, SingleWriter = false, FullMode = BoundedChannelFullMode.DropOldest });
    private readonly object _inputGate = new();
    private Thread? _worker;
    private volatile bool _running;
    private double _speed = 1, _manualForce;
    private double _pendingPulseForce, _pendingPulseDuration;
    private DisturbanceTarget _pendingPulseTarget;
    private bool _pulsePending;
    private double _pulseForce, _pulseUntil;
    private DisturbanceTarget _pulseTarget;
    private double _pendingCartPulseForce, _pendingCartPulseDuration;
    private bool _cartPulsePending;
    private double _cartPulseForce, _cartPulseUntil;
    private IPlant _plant;
    private IOdeSolver _solver;
    private IController? _controller;
    private Dictionary<string, double>? _controllerPlantParameters;
    private PendulumState _state;
    private double _referenceX;
    private double _dt = 0.001;
    private double _sampleTime = DefaultSampleTime;
    private int _stepsPerControlSample = 5;
    private long _stepCount;
    private double _heldControllerForce;
    private bool _supervisorEnabled;
    private bool _linksLost;
    private int _runStateInt = (int)SimulationRunState.Ready;
    private string? _fault;
    private ScenarioEvent[] _scenarioEvents = [];
    private int _nextScenarioEventIndex;
    private readonly RunLog _log = new();
    private bool _disposed;

    /// <summary>Default controller sample time Ts (s), DLS.F.26 / F.30.</summary>
    public const double DefaultSampleTime = 0.005;
    /// <summary>Minimum allowed controller sample time Ts (s), DLS.F.26.</summary>
    public const double MinSampleTime = 0.001;
    /// <summary>Maximum allowed controller sample time Ts (s), DLS.F.26.</summary>
    public const double MaxSampleTime = 0.05;
    /// <summary>Upright run supervisor links-lost angle limit (30 deg in rad), DLS.F.32.</summary>
    public const double LinksLostAngleLimit = 30.0 * Math.PI / 180.0;

    public SimulationLoop(IPlant plant, IOdeSolver solver, IController? controller = null)
    {
        _plant = plant;
        _solver = solver;
        _controller = controller;
        _supervisorEnabled = IsSupervisorEnabledFor(controller);
        InitializeController();
        RefreshRigLimits();
    }

    public ChannelReader<SimulationFrame> Frames => _frames.Reader;
    public IController? Controller => _controller;
    public bool IsRunning => _running;
    public PendulumState PausedState { get { EnsurePaused(); return _state; } }
    public string? Fault => Volatile.Read(ref _fault);
    public SimulationRunState RunState => (SimulationRunState)Volatile.Read(ref _runStateInt);
    public bool IsLinksLost => RunState == SimulationRunState.LinksLost;
    public double TimeStep => _dt;
    public double SampleTime => _sampleTime;
    public IReadOnlyDictionary<string, double>? ControllerPlantParameters => _controllerPlantParameters;
    public double ReferenceX
    {
        get => Volatile.Read(ref _referenceX);
        set
        {
            if (!double.IsFinite(value)) throw new ArgumentOutOfRangeException(nameof(value));
            Volatile.Write(ref _referenceX, Math.Clamp(value, -_xlim, _xlim));
        }
    }
    /// <summary>The bounded, evenly spaced log of the current run (DLS.P.9). Read it only while paused.</summary>
    public RunLog Log { get { EnsurePaused(); return _log; } }
    public double SpeedMultiplier
    {
        get => Volatile.Read(ref _speed);
        set
        {
            if (!double.IsFinite(value) || value < 0.1 || value > 10) throw new ArgumentOutOfRangeException(nameof(value));
            Volatile.Write(ref _speed, value);
        }
    }
    public double ManualForce
    {
        get => Volatile.Read(ref _manualForce);
        set
        {
            if (!double.IsFinite(value) || Math.Abs(value) > 100) throw new ArgumentOutOfRangeException(nameof(value));
            Volatile.Write(ref _manualForce, value);
        }
    }

    public static bool IsWholeMultiple(double value, double step)
    {
        double ratio = value / step;
        return ratio >= 1.0 - 1e-9 && Math.Abs(ratio - Math.Round(ratio)) < 1e-6;
    }

    public void Configure(IPlant plant, IOdeSolver solver, double dt) =>
        Configure(plant, solver, _controller, dt, _sampleTime, _controllerPlantParameters);

    public void Configure(IPlant plant, IOdeSolver solver, IController? controller, double dt) =>
        Configure(plant, solver, controller, dt, _sampleTime, _controllerPlantParameters);

    public void Configure(
        IPlant plant,
        IOdeSolver solver,
        IController? controller,
        double dt,
        double sampleTime,
        IReadOnlyDictionary<string, double>? controllerPlantParameters = null)
    {
        EnsurePaused();
        if (!double.IsFinite(dt) || dt < 0.0001 - 1e-12 || dt > 0.01 + 1e-12)
            throw new ArgumentOutOfRangeException(nameof(dt), "The step size dt must be between 0.0001 s and 0.01 s.");
        if (!double.IsFinite(sampleTime) || sampleTime < MinSampleTime - 1e-12 || sampleTime > MaxSampleTime + 1e-12)
            throw new ArgumentOutOfRangeException(nameof(sampleTime), "The controller sample time Ts must be between 0.001 s and 0.05 s.");
        if (!IsWholeMultiple(sampleTime, dt))
            throw new ArgumentException(
                string.Create(CultureInfo.InvariantCulture, $"The controller sample time Ts ({sampleTime:G6} s) must be a whole multiple of the step size dt ({dt:G6} s)."),
                nameof(sampleTime));

        _plant = plant;
        _solver = solver;
        _controller = controller;
        _dt = dt;
        _sampleTime = Math.Clamp(sampleTime, MinSampleTime, MaxSampleTime);
        _stepsPerControlSample = Math.Max(1, (int)Math.Round(_sampleTime / _dt));
        _controllerPlantParameters = controllerPlantParameters is null
            ? null
            : new Dictionary<string, double>(controllerPlantParameters, StringComparer.Ordinal);
        _supervisorEnabled = IsSupervisorEnabledFor(controller);
        _stepCount = 0;
        _heldControllerForce = 0;
        _linksLost = false;
        InitializeController();
        RefreshRigLimits();
        ClearInputs();
        Volatile.Write(ref _fault, null);
        SetRunState(SimulationRunState.Ready);
        _log.Clear();
        Publish(0, 0, SimulationRunState.Ready);
    }

    public void SetControllerPlantParameters(IReadOnlyDictionary<string, double>? parameters)
    {
        EnsurePaused();
        _controllerPlantParameters = parameters is null
            ? null
            : new Dictionary<string, double>(parameters, StringComparer.Ordinal);
        InitializeController();
    }

    /// <summary>Loads a deterministic timed scenario to play from t = 0 (DLS.F.37, AT.17). Pass null to clear.</summary>
    public void SetScenario(SimulationScenario? scenario)
    {
        EnsurePaused();
        if (scenario is null)
        {
            _scenarioEvents = [];
            _nextScenarioEventIndex = 0;
            return;
        }
        RefreshRigLimits();
        var problems = scenario.Problems(_xlim, _umax);
        if (problems.Count > 0)
            throw new ArgumentException(string.Join(" ", problems), nameof(scenario));
        _scenarioEvents = scenario.SortedEvents();
        _nextScenarioEventIndex = 0;
    }

    private void InitializeController()
    {
        if (_controller is null) return;
        if (_controller is ISampledController sampled)
            sampled.SampleTime = _sampleTime;

        Dictionary<string, double> dict;
        if (_controllerPlantParameters is not null)
        {
            dict = new Dictionary<string, double>(_controllerPlantParameters, StringComparer.Ordinal);
        }
        else
        {
            var descriptors = _plant.GetParameterDescriptors();
            dict = new Dictionary<string, double>(descriptors.Count, StringComparer.Ordinal);
            for (int i = 0; i < descriptors.Count; i++)
            {
                string key = descriptors[i].Key;
                dict[key] = _plant.GetParameter(key);
            }
        }
        _controller.Initialize(dict);
        _controller.Reset();
    }

    private static bool IsSupervisorEnabledFor(IController? controller) =>
        controller is not null && (controller is not IRunSupervisedController supervised || supervised.EnableLinksLostSupervisor);

    // A finite rectangular force pulse (N, seconds), not an instantaneous angle edit.
    // A new pulse replaces the active pulse at the next physics step.
    public void Push(DisturbanceTarget target, double force, double duration)
    {
        if (!double.IsFinite(force) || Math.Abs(force) > 100 || !double.IsFinite(duration) || duration <= 0 || duration > 5)
            throw new ArgumentOutOfRangeException(nameof(force));
        if (!Enum.IsDefined(target)) throw new ArgumentOutOfRangeException(nameof(target));
        lock (_inputGate)
        {
            _pendingPulseTarget = target; _pendingPulseForce = force;
            _pendingPulseDuration = duration; _pulsePending = true;
        }
    }

    public void PulseCart(double force, double duration)
    {
        if (!double.IsFinite(force) || Math.Abs(force) > 100 || !double.IsFinite(duration) || duration <= 0 || duration > 5)
            throw new ArgumentOutOfRangeException(nameof(force));
        lock (_inputGate)
        {
            _pendingCartPulseForce = force;
            _pendingCartPulseDuration = duration;
            _cartPulsePending = true;
        }
    }

    /// <summary>Reference track half length x_lim (m), used when the plant does not describe one.</summary>
    public const double DefaultTrackHalfLength = 1.8;

    /// <summary>Reference actuator force limit u_max (N), used when the plant does not describe one.</summary>
    public const double DefaultForceLimit = 80.0;

    private double _xlim = DefaultTrackHalfLength, _umax = DefaultForceLimit;

    /// <summary>The cart stops at ±x_lim (DLS.F.6); read from the plant's "xlim" parameter.</summary>
    public double TrackHalfLength => _xlim;

    /// <summary>The total cart force is clipped to ±u_max (DLS.F.7); read from the plant's "umax" parameter.</summary>
    public double ForceLimit => _umax;

    // Rig limits are plant parameters, which are edited only while paused: read them whenever a
    // run (re)starts or a single step is taken, never inside the physics loop.
    private void RefreshRigLimits()
    {
        _xlim = RigParameter(_plant, "xlim", DefaultTrackHalfLength);
        _umax = RigParameter(_plant, "umax", DefaultForceLimit);
    }

    private static double RigParameter(IPlant plant, string key, double fallback)
    {
        var descriptors = plant.GetParameterDescriptors();
        for (int i = 0; i < descriptors.Count; i++)
            if (descriptors[i].Key == key) return plant.GetParameter(key);
        return fallback;
    }

    public void SetState(in PendulumState state)
    {
        EnsurePaused();
        if (!IsFinite(state)) throw new ArgumentOutOfRangeException(nameof(state));
        RefreshRigLimits();
        _state = state with { X = Math.Clamp(state.X, -_xlim, _xlim) };
        _stepCount = 0;
        _heldControllerForce = 0;
        _linksLost = false;
        _nextScenarioEventIndex = 0;
        _controller?.Reset();
        ClearInputs();
        Volatile.Write(ref _fault, null);
        SetRunState(SimulationRunState.Ready);
        _log.Clear();
        Publish(0, 0, SimulationRunState.Ready);
    }

    public void StepOnce()
    {
        EnsurePaused();
        if (RunState == SimulationRunState.StoppedOnFault || Fault != null)
            throw new InvalidOperationException(Fault ?? "Simulation stopped on a fault. Reset before stepping.");
        RefreshRigLimits();
        AdvanceOneStep();
        if (!_linksLost && RunState != SimulationRunState.StoppedOnFault)
            SetRunState(SimulationRunState.Paused);
    }

    public void Start()
    {
        ObjectDisposedException.ThrowIf(_disposed, this);
        if (_running) return;
        _worker?.Join();
        if (RunState == SimulationRunState.StoppedOnFault || Fault != null) return; // reset or reconfigure after a fault
        RefreshRigLimits();
        SetRunState(_linksLost ? SimulationRunState.LinksLost : SimulationRunState.Running);
        _running = true;
        _worker = new Thread(Run) { IsBackground = true, Name = "DipLabSim physics" };
        _worker.Start();
    }

    public void Pause()
    {
        _running = false;
        _worker?.Join();
        _worker = null;
        if (RunState == SimulationRunState.Running)
            SetRunState(SimulationRunState.Paused);
    }

    private void Run()
    {
        long previous = Stopwatch.GetTimestamp();
        double accumulator = 0;
        try
        {
            while (_running)
            {
                long now = Stopwatch.GetTimestamp();
                // Cap wall-clock catch-up after OS suspension; simulation time stays fixed-step.
                accumulator += Math.Min(0.05, (double)(now - previous) / Stopwatch.Frequency) * SpeedMultiplier;
                previous = now;
                int batch = 0;
                while (_running && accumulator >= _dt && batch++ < 200)
                {
                    AdvanceOneStep();
                    accumulator -= _dt;
                }
                // This is a desktop simulator, not a hard real-time deadline guarantee.
                Thread.Sleep(1);
            }
        }
        catch (Exception ex)
        {
            RecordFault(ex.Message);
        }
        finally { _running = false; }
    }

    private void AdvanceOneStep()
    {
        while (_nextScenarioEventIndex < _scenarioEvents.Length
               && _scenarioEvents[_nextScenarioEventIndex].Time <= _state.Time + _dt * 1e-6)
        {
            ApplyScenarioEvent(_scenarioEvents[_nextScenarioEventIndex]);
            _nextScenarioEventIndex++;
        }

        lock (_inputGate)
        {
            if (_pulsePending)
            {
                _pulseTarget = _pendingPulseTarget; _pulseForce = _pendingPulseForce;
                // Quantize duration upward to whole fixed steps, avoiding fractional-step ambiguity.
                _pulseUntil = _state.Time + Math.Ceiling(_pendingPulseDuration / _dt) * _dt;
                _pulsePending = false;
            }
            if (_cartPulsePending)
            {
                _cartPulseForce = _pendingCartPulseForce;
                _cartPulseUntil = _state.Time + Math.Ceiling(_pendingCartPulseDuration / _dt) * _dt;
                _cartPulsePending = false;
            }
        }
        double force = _state.Time < _pulseUntil - _dt * 1e-6 ? _pulseForce : 0;
        if (_plant is ITargetedDisturbancePlant targeted) targeted.DisturbanceTarget = _pulseTarget;
        double cartPulse = _state.Time < _cartPulseUntil - _dt * 1e-6 ? _cartPulseForce : 0;
        var reference = new PendulumState(0, Volatile.Read(ref _referenceX), 0, 0, 0, 0, 0);

        if (_supervisorEnabled && !_linksLost && ExceedsLinksLostLimit(in _state))
        {
            _linksLost = true;
            SetRunState(SimulationRunState.LinksLost);
        }

        double u;
        if (_linksLost)
        {
            _heldControllerForce = 0;
            u = 0;
        }
        else
        {
            if (_controller is null)
            {
                _heldControllerForce = 0;
            }
            else if (_stepCount % _stepsPerControlSample == 0)
            {
                double sampledForce;
                try
                {
                    sampledForce = _controller.ComputeControlInput(in _state, in reference, _sampleTime);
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
            u = Math.Clamp(_heldControllerForce + ManualForce + cartPulse, -_umax, _umax);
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
            next = next with { X = _xlim, Dx = next.Dx > 0 ? 0 : next.Dx };
        else if (next.X <= -_xlim)
            next = next with { X = -_xlim, Dx = next.Dx < 0 ? 0 : next.Dx };

        if (_supervisorEnabled && !_linksLost && ExceedsLinksLostLimit(in next))
        {
            _linksLost = true;
            SetRunState(SimulationRunState.LinksLost);
        }

        _state = next;
        _stepCount++;
        Publish(u, force, _linksLost ? SimulationRunState.LinksLost : SimulationRunState.Running);
    }

    private void Publish(double u, double disturbance, SimulationRunState runState)
    {
        _log.Add(new RunLogSample(_state.Time, _state.X, _state.Theta1, _state.Theta2,
            _state.Dx, _state.DTheta1, _state.DTheta2, u, disturbance));
        var reference = new PendulumState(0, Volatile.Read(ref _referenceX), 0, 0, 0, 0, 0);
        _frames.Writer.TryWrite(new SimulationFrame(_state, reference, u, disturbance)
        {
            DisturbanceTarget = _pulseTarget,
            RunState = runState
        });
    }

    private void SetRunState(SimulationRunState state) => Volatile.Write(ref _runStateInt, (int)state);

    private void RecordFault(string message)
    {
        Volatile.Write(ref _fault, message);
        SetRunState(SimulationRunState.StoppedOnFault);
    }

    private static bool ExceedsLinksLostLimit(in PendulumState s) =>
        Math.Abs(s.Theta1) > LinksLostAngleLimit || Math.Abs(s.Theta2) > LinksLostAngleLimit;

    internal static string FormatControllerFault(string controllerName, double time, string cause) =>
        string.Create(CultureInfo.InvariantCulture, $"Controller fault ({controllerName}) at t = {time:0.000######} s: {cause}");

    private void ApplyScenarioEvent(ScenarioEvent ev)
    {
        switch (ev.Kind)
        {
            case ScenarioEventKind.SetReference:
                Volatile.Write(ref _referenceX, Math.Clamp(ev.Value, -_xlim, _xlim));
                break;
            case ScenarioEventKind.PushLink:
                _pulseTarget = ev.Target;
                _pulseForce = Math.Clamp(ev.Value, -30.0, 30.0);
                _pulseUntil = _state.Time + Math.Ceiling(Math.Clamp(ev.Duration, 0.001, 5.0) / _dt) * _dt;
                break;
            case ScenarioEventKind.PulseCart:
                _cartPulseForce = Math.Clamp(ev.Value, -_umax, _umax);
                _cartPulseUntil = _state.Time + Math.Ceiling(Math.Clamp(ev.Duration, 0.001, 5.0) / _dt) * _dt;
                break;
            case ScenarioEventKind.SetManualCartForce:
                Volatile.Write(ref _manualForce, Math.Clamp(ev.Value, -_umax, _umax));
                break;
        }
    }

    private void ClearInputs()
    {
        ManualForce = 0;
        lock (_inputGate) { _pulsePending = false; _pulseForce = 0; _pulseUntil = 0; _cartPulsePending = false; _cartPulseForce = 0; _cartPulseUntil = 0; }
    }
    private void EnsurePaused()
    {
        if (_running || _worker is { IsAlive: true }) throw new InvalidOperationException("Pause before editing simulation configuration.");
    }
    private static bool IsFinite(in PendulumState s) => double.IsFinite(s.Time) && double.IsFinite(s.X)
        && double.IsFinite(s.Theta1) && double.IsFinite(s.Theta2) && double.IsFinite(s.Dx)
        && double.IsFinite(s.DTheta1) && double.IsFinite(s.DTheta2);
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

    public void Dispose() { if (_disposed) return; Pause(); _disposed = true; _frames.Writer.TryComplete(); }
}
