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
    private PendulumState _state;
    private PendulumState _reference = PendulumState.Zero;
    private double _dt = 0.001;
    private string? _fault;
    private readonly RunLog _log = new();
    private bool _disposed;

    public SimulationLoop(IPlant plant, IOdeSolver solver, IController? controller = null)
    {
        _plant = plant;
        _solver = solver;
        _controller = controller;
        InitializeController();
        RefreshRigLimits();
    }

    public ChannelReader<SimulationFrame> Frames => _frames.Reader;
    public IController? Controller => _controller;
    public bool IsRunning => _running;
    public PendulumState PausedState { get { EnsurePaused(); return _state; } }
    public string? Fault => Volatile.Read(ref _fault);
    public double TimeStep => _dt;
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

    public void Configure(IPlant plant, IOdeSolver solver, double dt) =>
        Configure(plant, solver, _controller, dt);

    public void Configure(IPlant plant, IOdeSolver solver, IController? controller, double dt)
    {
        EnsurePaused();
        if (!double.IsFinite(dt) || dt < 0.0001 || dt > 0.01) throw new ArgumentOutOfRangeException(nameof(dt));
        _plant = plant;
        _solver = solver;
        _controller = controller;
        _dt = dt;
        InitializeController();
        RefreshRigLimits();
        ClearInputs();
        Volatile.Write(ref _fault, null);
        _log.Clear();
        Publish(0, 0);
    }

    private void InitializeController()
    {
        if (_controller is null) return;
        var descriptors = _plant.GetParameterDescriptors();
        var dict = new Dictionary<string, double>(descriptors.Count, StringComparer.Ordinal);
        for (int i = 0; i < descriptors.Count; i++)
        {
            string key = descriptors[i].Key;
            dict[key] = _plant.GetParameter(key);
        }
        _controller.Initialize(dict);
        _controller.Reset();
    }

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
        _controller?.Reset();
        ClearInputs();
        Volatile.Write(ref _fault, null);
        _log.Clear();
        Publish(0, 0);
    }

    public void StepOnce()
    {
        EnsurePaused();
        RefreshRigLimits();
        AdvanceOneStep();
    }

    public void Start()
    {
        ObjectDisposedException.ThrowIf(_disposed, this);
        if (_running) return;
        _worker?.Join();
        if (Fault != null) return; // reset or reconfigure after a numerical fault
        RefreshRigLimits();
        _running = true;
        _worker = new Thread(Run) { IsBackground = true, Name = "DipLabSim physics" };
        _worker.Start();
    }

    public void Pause()
    {
        _running = false;
        _worker?.Join();
        _worker = null;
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
            Volatile.Write(ref _fault, ex.Message);
        }
        finally { _running = false; }
    }

    private void AdvanceOneStep()
    {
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
        double controllerForce = _controller?.ComputeControlInput(in _state, in _reference, _dt) ?? 0;
        double u = Math.Clamp(controllerForce + ManualForce + cartPulse, -_umax, _umax);
        var next = _solver.Step(_plant, _state, u, force, _dt);
        string? numericalFault = DescribeNumericalFault(in next, _state.Time + _dt);
        if (numericalFault is not null)
            throw new ArithmeticException(numericalFault);
        if (next.X >= _xlim)
            next = next with { X = _xlim, Dx = next.Dx > 0 ? 0 : next.Dx };
        else if (next.X <= -_xlim)
            next = next with { X = -_xlim, Dx = next.Dx < 0 ? 0 : next.Dx };
        _state = next;
        Publish(u, force);
    }

    private void Publish(double u, double disturbance)
    {
        _log.Add(new RunLogSample(_state.Time, _state.X, _state.Theta1, _state.Theta2,
            _state.Dx, _state.DTheta1, _state.DTheta2, u, disturbance));
        _frames.Writer.TryWrite(new SimulationFrame(_state, _reference, u, disturbance) { DisturbanceTarget = _pulseTarget });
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
