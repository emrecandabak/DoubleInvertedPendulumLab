using System.Globalization;
using DipLabSim.Core;

namespace DipLabSim.Physics;

/// <summary>
/// Hybrid swing-up / balance controller (Swing-Up Switching Design Report). Each tick it is in one
/// <see cref="SupervisorMode"/>:
/// <list type="number">
/// <item>SwingUp: the swing-up law acts while a fast-forward lookahead rollout predicts whether an
/// LQR capture window is approaching within <c>LookaheadHorizon</c>.</item>
/// <item>Capture: either a future LQR switch window is predicted within the lookahead horizon or the
/// current state is inside the Lyapunov pre-gate V(z) = eᵀPe &lt; α·c_sat. When inside the pre-gate,
/// a predictive capture test simulates the saturated LQR on a private Euler–Lagrange plant with RK4
/// immediately on the current tick (zero-tick delay). Pass → Balance immediately.</item>
/// <item>Balance: the inner LQR acts. If V &gt; β·c_sat or |θᵢ| &gt; π/2 for the dwell time, the mode
/// returns to SwingUp.</item>
/// </list>
/// All buffers are allocated in <see cref="Initialize"/>; <see cref="ComputeControlInput"/> does not
/// allocate. The swing-up stage is any <see cref="IController"/>; the supervisor owns and disposes it.
/// </summary>
public sealed class SwingUpSupervisorController : ISampledController, IRunSupervisedController
{
    public bool EnableLinksLostSupervisor => false;
    private const string Category = "Swing-Up Supervisor";

    // β's range starts above α's, so the exit level is always above the entry level (hysteresis).
    private static readonly ParameterDescriptor[] Descriptors =
    [
        new("Alpha", "Pre-Gate Factor (V < α·c_sat)", "α", "", Category, 5.0, 1.0, 9.0, 0.1)
        {
            Help = "V measures the distance from upright (all six states). c_sat is the largest V at which the LQR "
                + "force is guaranteed to stay below u_max. The capture-test prediction (horizon T_h) is only tried when V < α·c_sat. "
                + "Larger α: more states are tested (more chances to hand over, more computation). Smaller α: "
                + "hand-over is only tried very close to upright. α alone never causes a switch; the prediction decides."
        },
        new("Beta", "Fallback Factor (V > β·c_sat)", "β", "", Category, 10.0, 10.0, 50.0, 0.5)
        {
            Help = "While balancing, if V stays above β·c_sat for the dwell time, the supervisor gives up and returns "
                + "to swing-up. Larger β: bigger disturbances are tolerated before giving up. β is always larger than "
                + "α (separate ranges), so the controller cannot chatter between the modes."
        },
        new("LookaheadHorizon", "Swing-Up Lookahead Horizon", "T_look", "s", Category, 0.40, 0.0, 1.5, 0.05)
        {
            Help = "How far ahead the supervisor fast-forwards the swing-up trajectory to predict the next LQR switch window. "
                + "When a capture window is predicted soon, Capture mode arms early and increases capture-test polling rate "
                + "so narrow switch windows are not missed. Set to 0 to disable lookahead."
        },
        new("HorizonTh", "Capture Test Horizon", "T_h", "s", Category, 1.5, 0.25, 5.0, 0.05)
        {
            Help = "How far ahead the capture test simulates the LQR (in 5 ms steps). On slower plants that are already "
                + "decaying inside c_sat at T_h, the test automatically extends up to 2·T_h to verify convergence."
        },
        new("Rho", "Required V Decay over T_h", "ρ", "", Category, 0.3, 0.01, 0.99, 0.01)
        {
            Help = "The predicted V at the end of the horizon must be below ρ times its current value. Smaller ρ: "
                + "stricter, only fast-converging states are handed over. Larger ρ: more permissive, more hand-overs."
        },
        new("DwellTime", "Fallback Dwell Time", "t_dwell", "s", Category, 0.05, 0.0, 0.5, 0.005)
        {
            Help = "How long the fallback condition (V > β·c_sat or a link past 90°) must last before returning to "
                + "swing-up. Longer: short spikes such as a brief push are ignored. Shorter: a real fall is reacted to "
                + "sooner. 0 = immediately."
        },
        new("MaxForce", "Saturation Limit", "u_max", "N", Category, 80.0, 5.0, 100.0, 1.0)
        {
            Help = "Actuator limit for both the swing-up law and the LQR. It also sets c_sat (c_sat ∝ u_max²), so a "
                + "lower limit shrinks the region where hand-over is attempted."
        }
    ];

    private static readonly IReadOnlyList<ParameterDescriptor> ReadOnlyDescriptors = Array.AsReadOnly(Descriptors);

    /// <summary>Shadow-simulation RK4 step for the LQR capture test (s).</summary>
    public const double ShadowStep = 0.005;
    /// <summary>Minimum time between two capture tests in normal pre-gate polling (s).</summary>
    public const double CaptureTestInterval = 0.01;
    /// <summary>High-resolution capture test interval when a predicted LQR window is imminent (s).</summary>
    public const double ImminentCaptureTestInterval = 0.002;
    /// <summary>Time threshold below which a predicted LQR switch window triggers high-resolution capture polling (s).</summary>
    public const double ImminentWindowThreshold = 0.05;
    /// <summary>RK4 step used by the fast-forward swing-up lookahead rollout (s).</summary>
    public const double LookaheadStep = 0.01;
    /// <summary>Minimum time between swing-up lookahead rollouts (s).</summary>
    public const double LookaheadInterval = 0.025;
    /// <summary>Rail end of the reference track (m); the shadow simulation uses the plant's x_lim.</summary>
    public const double ShadowRailLimit = 1.8;
    /// <summary>For the reference track the predicted cart position must stay below this (m).</summary>
    public const double CartMarginLimit = 1.4;
    private const double CartMarginToRail = ShadowRailLimit - CartMarginLimit;

    /// <summary>Rail end used in the shadow simulation: the plant's track half length x_lim (m).</summary>
    public double RailLimit => _plantParameters.TryGetValue("xlim", out double x) ? x : ShadowRailLimit;
    /// <summary>Angle bound for the capture test and the fallback check (rad).</summary>
    public const double AngleLimit = Math.PI / 2;
    // Absolute convergence floor so that a start at exactly upright (V(0) = 0) still passes.
    private const double ConvergedFloor = 1e-6;
    // Cap candidate LQR capture evaluations per lookahead rollout to bound worst-case CPU time.
    private const int MaxLookaheadCaptureChecks = 6;

    private readonly Dictionary<string, double> _parameters = new(StringComparer.Ordinal);
    private readonly Dictionary<string, double> _plantParameters = new(DpcLinearizer.DefaultPlantParameters, StringComparer.Ordinal);
    private readonly LqrController _lqr = new();
    private readonly IController _swingUp;
    private readonly NonlinearEulerLagrangePlant _shadowPlant = new();
    private readonly Rk4Solver _shadowSolver = new();

    // Allocated in Initialize.
    private double[] _p = null!;
    private double[] _k = null!;
    private double[] _work36 = null!;
    private double[] _work6 = null!;

    private double _alpha, _beta, _lookaheadHorizon, _horizon, _rho, _dwell, _maxForce;
    private int _lookaheadSteps;
    private double _cSat;

    // Cross-thread telemetry fields accessed via Volatile for thread-safe UI reads.
    private int _modeInt;
    private double _lastV;
    private double _predictedWindowTime = double.NaN;
    private double _predictedMinRatio = double.NaN;
    private double _violationProgress;
    private volatile bool _hasPredictedWindow;

    private double _timeSinceTest;
    private double _timeSinceLookahead;
    private double _violationTime;
    private int _captureTestCount;
    private int _lookaheadRolloutCount;

    public SwingUpSupervisorController() : this(new EnergyShapingSwingUpController()) { }

    public SwingUpSupervisorController(IController swingUpController)
    {
        ArgumentNullException.ThrowIfNull(swingUpController);
        _swingUp = swingUpController;
        foreach (var item in Descriptors)
            _parameters[item.Key] = item.DefaultValue;
        CacheParameters();
        ForwardMaxForce();
        Initialize(DpcLinearizer.DefaultPlantParameters);
        Reset();
    }

    public string Name => "Swing-Up Supervisor (Energy PFL → LQR)";
    public string Description =>
        "Hybrid controller for starting from hanging. SwingUp: energy-shaping + link-alignment PFL pumps the links "
        + "while fast-forward lookahead predicts the next LQR switch window. Capture: validates the switch with a nonlinear "
        + "LQR shadow simulation (no fixed angle threshold) and hands over immediately with zero-tick delay. Balance: "
        + "LQR holds upright with hysteretic fallback on large pushes.";

    public SupervisorMode Mode => (SupervisorMode)Volatile.Read(ref _modeInt);
    /// <summary>Largest level c_sat = u_max² / (K P⁻¹ Kᵀ) inside which the LQR command stays unsaturated.</summary>
    public double SaturationLevel => Volatile.Read(ref _cSat);
    /// <summary>V(z) evaluated on the most recent tick.</summary>
    public double LastLyapunovValue => Volatile.Read(ref _lastV);
    public double LyapunovRatio
    {
        get
        {
            double cSat = SaturationLevel;
            return cSat > 0 ? LastLyapunovValue / cSat : double.PositiveInfinity;
        }
    }
    /// <summary>True when the fast-forward swing-up rollout predicts an upcoming LQR capture window.</summary>
    public bool HasPredictedSwitchWindow => _hasPredictedWindow;
    /// <summary>Predicted time (s) until the next LQR capture window opens, 0 in Balance, or NaN if none predicted.</summary>
    public double PredictedWindowTime => Volatile.Read(ref _predictedWindowTime);
    /// <summary>Minimum V / c_sat predicted along the swing-up lookahead rollout, or NaN if unavailable.</summary>
    public double PredictedMinLyapunovRatio => Volatile.Read(ref _predictedMinRatio);
    /// <summary>Fraction (0..1) of fallback dwell time currently elapsed while in Balance.</summary>
    public double FallbackViolationProgress => Volatile.Read(ref _violationProgress);
    /// <summary>Number of current-state predictive capture tests run since the last <see cref="Reset"/>.</summary>
    public int CaptureTestCount => Volatile.Read(ref _captureTestCount);
    /// <summary>Number of fast-forward swing-up lookahead rollouts run since the last <see cref="Reset"/>.</summary>
    public int LookaheadRolloutCount => Volatile.Read(ref _lookaheadRolloutCount);
    public LqrController BalanceController => _lqr;
    public IController SwingUpController => _swingUp;

    public double SampleTime
    {
        get => _lqr.SampleTime;
        set
        {
            double before = _lqr.SampleTime;
            _lqr.SampleTime = value;
            if (Math.Abs(_lqr.SampleTime - before) > 1e-12 && _p is not null)
                RecomputeLyapunovFunction();
        }
    }

    /// <summary>Concise live status text describing the supervisor's predictive LQR switch state.</summary>
    public string SwitchStatusSummary
    {
        get
        {
            var mode = Mode;
            if (mode == SupervisorMode.Balance)
            {
                double progress = FallbackViolationProgress;
                return progress > 0.01
                    ? string.Create(CultureInfo.InvariantCulture, $"Fallback Dwell ({progress * 100.0:F0}%)")
                    : "LQR Locked (Balancing)";
            }

            if (HasPredictedSwitchWindow)
            {
                double tWin = PredictedWindowTime;
                return double.IsFinite(tWin) && tWin > 0.005
                    ? string.Create(CultureInfo.InvariantCulture, $"LQR Window in {tWin:F2} s")
                    : "LQR Window OPEN (Ready)";
            }

            if (mode == SupervisorMode.Capture)
                return "Pre-Gate Active (Testing LQR)";

            return _lookaheadHorizon > 0
                ? string.Create(CultureInfo.InvariantCulture, $"Scanning (+{_lookaheadHorizon:F2} s)")
                : "Energy Pumping";
        }
    }

    public string GainsSummary
    {
        get
        {
            var mode = Mode;
            string windowInfo = mode == SupervisorMode.Balance
                ? "LQR Active"
                : HasPredictedSwitchWindow && double.IsFinite(PredictedWindowTime)
                    ? string.Create(CultureInfo.InvariantCulture, $"Win: {PredictedWindowTime:F2}s")
                    : "Scanning";
            return string.Create(CultureInfo.InvariantCulture, $"Mode: {mode} ({windowInfo}) | V/c_sat = {LyapunovRatio:F2} | c_sat = {SaturationLevel:F1} | K = [{_k[0]:F2}, {_k[1]:F1}, {_k[2]:F1}, {_k[3]:F2}, {_k[4]:F1}, {_k[5]:F1}]");
        }
    }

    public IReadOnlyList<ParameterDescriptor> GetParameterDescriptors() => ReadOnlyDescriptors;

    public double GetParameter(string key) => _parameters[key];

    public void SetParameter(string key, double value)
    {
        ParameterDescriptor? descriptor = null;
        foreach (var item in Descriptors)
            if (item.Key == key) { descriptor = item; break; }
        if (descriptor is null) throw new ArgumentException("Unknown supervisor parameter.", nameof(key));
        if (!double.IsFinite(value) || value < descriptor.MinValue || value > descriptor.MaxValue)
            throw new ArgumentOutOfRangeException(nameof(value));

        _parameters[key] = value;
        CacheParameters();
        if (key == "MaxForce")
        {
            ForwardMaxForce();
            RecomputeSaturationLevel();
        }
    }

    public void ResetParametersToDefaults()
    {
        foreach (var item in Descriptors)
            _parameters[item.Key] = item.DefaultValue;
        CacheParameters();
        _lqr.ResetParametersToDefaults();
        if (_swingUp is EnergyShapingSwingUpController energy)
            energy.ResetParametersToDefaults();
        ForwardMaxForce();
        RecomputeLyapunovFunction();
    }

    /// <summary>Re-tunes the inner LQR weights for the plant, then rebuilds P and c_sat.</summary>
    public void AutoCalculateOptimalParameters(IReadOnlyDictionary<string, double> plantParameters)
    {
        ArgumentNullException.ThrowIfNull(plantParameters);
        _lqr.AutoCalculateOptimalParameters(plantParameters);
        Initialize(plantParameters);
    }

    public void Initialize(IReadOnlyDictionary<string, double> plantParameters)
    {
        ArgumentNullException.ThrowIfNull(plantParameters);
        foreach (var kvp in plantParameters)
            _plantParameters[kvp.Key] = kvp.Value;

        if (_p is null)
        {
            _p = new double[36];
            _k = new double[6];
            _work36 = new double[36];
            _work6 = new double[6];
        }

        ConfigureShadowPlant();
        _lqr.Initialize(_plantParameters);
        _swingUp.Initialize(_plantParameters);
        ForwardMaxForce(); // u_max may have changed
        RecomputeLyapunovFunction();
    }

    public void Reset()
    {
        SetMode(SupervisorMode.SwingUp);
        Volatile.Write(ref _lastV, 0.0);
        _hasPredictedWindow = false;
        Volatile.Write(ref _predictedWindowTime, double.NaN);
        Volatile.Write(ref _predictedMinRatio, double.NaN);
        Volatile.Write(ref _violationProgress, 0.0);
        _timeSinceTest = double.PositiveInfinity;
        _timeSinceLookahead = double.PositiveInfinity;
        _violationTime = 0;
        Volatile.Write(ref _captureTestCount, 0);
        Volatile.Write(ref _lookaheadRolloutCount, 0);
        _swingUp.Reset();
        _lqr.Reset();
    }

    public double ComputeControlInput(in PendulumState state, in PendulumState reference, double dt)
    {
        double v = Lyapunov(state, reference);
        Volatile.Write(ref _lastV, v);
        _timeSinceTest += dt;
        _timeSinceLookahead += dt;

        double cSat = _cSat;
        var mode = (SupervisorMode)_modeInt;

        if (mode == SupervisorMode.Balance)
        {
            // Layer 3: hysteretic fallback with dwell time.
            bool violated = v > _beta * cSat
                || Math.Abs(DpcLinearizer.WrapAngle(state.Theta1 - reference.Theta1)) > AngleLimit
                || Math.Abs(DpcLinearizer.WrapAngle(state.Theta2 - reference.Theta2)) > AngleLimit;
            _violationTime = violated ? _violationTime + dt : 0;
            double progress = !violated ? 0.0 : (_dwell > 1e-12 ? Math.Clamp(_violationTime / _dwell, 0.0, 1.0) : 1.0);
            Volatile.Write(ref _violationProgress, progress);

            if (violated && _violationTime >= _dwell - 1e-12)
            {
                SetMode(SupervisorMode.SwingUp);
                _violationTime = 0;
                Volatile.Write(ref _violationProgress, 0.0);
                _timeSinceTest = 0;
                _timeSinceLookahead = double.PositiveInfinity;
                _hasPredictedWindow = false;
                Volatile.Write(ref _predictedWindowTime, double.NaN);
                _swingUp.Reset();
                return _swingUp.ComputeControlInput(state, reference, dt);
            }
            return _lqr.ComputeControlInput(state, reference, dt);
        }

        // SwingUp or Capture mode:
        // 1. Count down any previously predicted switch window between lookahead refreshes.
        if (_hasPredictedWindow)
        {
            double remaining = Volatile.Read(ref _predictedWindowTime) - dt;
            if (remaining < -0.02)
            {
                _hasPredictedWindow = false;
                Volatile.Write(ref _predictedWindowTime, double.NaN);
            }
            else
            {
                Volatile.Write(ref _predictedWindowTime, Math.Max(0.0, remaining));
            }
        }

        double shadowStep = Math.Max(ShadowStep, dt);
        bool inPreGate = v < _alpha * cSat;

        // 2. Layer 1 + Layer 2 (zero-tick delay): when inside the Lyapunov pre-gate, test LQR capture immediately.
        //    When lookahead predicts an imminent window, tighten polling to 2 ms so narrow windows are not skipped.
        double captureInterval = _hasPredictedWindow && Volatile.Read(ref _predictedWindowTime) <= ImminentWindowThreshold
            ? ImminentCaptureTestInterval
            : CaptureTestInterval;

        if (inPreGate && _timeSinceTest >= captureInterval)
        {
            _timeSinceTest = 0;
            Volatile.Write(ref _captureTestCount, _captureTestCount + 1);
            if (RunCaptureTestCore(state, reference, shadowStep))
            {
                SetMode(SupervisorMode.Balance);
                _violationTime = 0;
                Volatile.Write(ref _violationProgress, 0.0);
                _hasPredictedWindow = false;
                Volatile.Write(ref _predictedWindowTime, 0.0);
                Volatile.Write(ref _predictedMinRatio, double.NaN);
                _lqr.Reset();
                return _lqr.ComputeControlInput(state, reference, dt);
            }
        }

        // 3. Fast-forward swing-up lookahead rollout to predict the next LQR switch window ahead of time.
        if (_lookaheadSteps > 0 && _timeSinceLookahead >= LookaheadInterval && _swingUp is EnergyShapingSwingUpController)
        {
            _timeSinceLookahead = 0;
            PredictNextCaptureWindow(state, reference, shadowStep);
        }

        // Mode reflects whether we are actively in the pre-gate or tracking an upcoming predicted LQR switch window.
        SetMode(inPreGate || _hasPredictedWindow ? SupervisorMode.Capture : SupervisorMode.SwingUp);
        return _swingUp.ComputeControlInput(state, reference, dt);
    }

    /// <summary>V(z) = eᵀPe with e = z − z_ref and angle errors wrapped to [−π, π].</summary>
    public double Lyapunov(in PendulumState state, in PendulumState reference)
    {
        Span<double> e = stackalloc double[6];
        e[0] = state.X - reference.X;
        e[1] = DpcLinearizer.WrapAngle(state.Theta1 - reference.Theta1);
        e[2] = DpcLinearizer.WrapAngle(state.Theta2 - reference.Theta2);
        e[3] = state.Dx - reference.Dx;
        e[4] = state.DTheta1 - reference.DTheta1;
        e[5] = state.DTheta2 - reference.DTheta2;

        double v = 0;
        for (int i = 0; i < 6; i++)
        {
            double row = 0;
            for (int j = 0; j < 6; j++) row += _p[i * 6 + j] * e[j];
            v += e[i] * row;
        }
        return v;
    }

    /// <summary>
    /// Layer 2: simulates the saturated LQR from <paramref name="state"/> for T_h on the private plant
    /// (RK4, h = 5 ms). Accepts only if |θᵢ| stays below π/2, |x| below 1.4 m, and V(z(T_h)) &lt; ρ·V(z(0)).
    /// On slower plants where V is strictly decaying inside c_sat at T_h, extends up to 2·T_h to verify convergence.
    /// </summary>
    public bool RunCaptureTest(in PendulumState state, in PendulumState reference)
    {
        Volatile.Write(ref _captureTestCount, _captureTestCount + 1);
        return RunCaptureTestCore(state, reference, ShadowStep);
    }

    /// <summary>
    /// Fast-forwards the swing-up trajectory on the private nonlinear model over [0, LookaheadHorizon]
    /// to predict when the next verified LQR capture window will open. Zero heap allocations.
    /// </summary>
    public bool PredictNextCaptureWindow(in PendulumState state, in PendulumState reference)
    {
        if (_lookaheadSteps <= 0)
        {
            _hasPredictedWindow = false;
            Volatile.Write(ref _predictedWindowTime, double.NaN);
            Volatile.Write(ref _predictedMinRatio, double.NaN);
            return false;
        }
        return PredictNextCaptureWindow(state, reference, ShadowStep);
    }

    private bool PredictNextCaptureWindow(in PendulumState state, in PendulumState reference, double lqrShadowStep)
    {
        Volatile.Write(ref _lookaheadRolloutCount, _lookaheadRolloutCount + 1);

        double cSat = _cSat;
        double preGateLimit = _alpha * cSat;
        double minV = double.PositiveInfinity;
        var s = state with { Time = 0 };
        int checksUsed = 0;
        int lastCheckStep = -2;

        double rail = RailLimit;
        for (int step = 1; step <= _lookaheadSteps; step++)
        {
            double u = _swingUp.ComputeControlInput(s, reference, LookaheadStep);
            s = _shadowSolver.Step(_shadowPlant, s, u, 0.0, LookaheadStep);
            if (!double.IsFinite(s.X) || !double.IsFinite(s.Dx)
                || !double.IsFinite(s.DTheta1) || !double.IsFinite(s.DTheta2))
            {
                break;
            }
            if (s.X >= rail) s = s with { X = rail, Dx = Math.Min(0.0, s.Dx) };
            else if (s.X <= -rail) s = s with { X = -rail, Dx = Math.Max(0.0, s.Dx) };

            double v = Lyapunov(s, reference);
            if (v < minV) minV = v;

            // Only run the heavier LQR shadow test on candidate points inside the pre-gate & capture bounds,
            // spaced by at least 20 ms and capped per rollout to bound CPU time.
            if (v < preGateLimit && WithinCaptureBounds(s, reference)
                && checksUsed < MaxLookaheadCaptureChecks && step - lastCheckStep >= 2)
            {
                checksUsed++;
                lastCheckStep = step;
                if (RunCaptureTestCore(s, reference, lqrShadowStep))
                {
                    _hasPredictedWindow = true;
                    Volatile.Write(ref _predictedWindowTime, step * LookaheadStep);
                    Volatile.Write(ref _predictedMinRatio, cSat > 0 ? minV / cSat : double.PositiveInfinity);
                    return true;
                }
            }
        }

        _hasPredictedWindow = false;
        Volatile.Write(ref _predictedWindowTime, double.NaN);
        Volatile.Write(ref _predictedMinRatio, cSat > 0 && double.IsFinite(minV) ? minV / cSat : double.NaN);
        return false;
    }

    private bool RunCaptureTestCore(in PendulumState state, in PendulumState reference, double step)
    {
        double v0 = Lyapunov(state, reference);
        var s = state with { Time = 0 };
        if (!WithinCaptureBounds(s, reference)) return false;

        int baseSteps = Math.Max(1, (int)Math.Round(_horizon / step));
        for (int i = 0; i < baseSteps; i++)
        {
            double u = _lqr.ComputeControlInput(s, reference, step);
            s = _shadowSolver.Step(_shadowPlant, s, u, 0.0, step);
            if (!WithinCaptureBounds(s, reference)) return false;
        }

        double target = _rho * v0 + ConvergedFloor;
        double vEnd = Lyapunov(s, reference);
        if (vEnd < target) return true;

        // Plant-adaptive extension: on heavier/longer plants where LQR is already inside the unsaturated
        // linear ellipsoid (vEnd < c_sat) and strictly decaying (vEnd < v0), allow up to 2·T_h to reach ρ·V(0).
        if (vEnd < v0 && vEnd < _cSat)
        {
            for (int i = 0; i < baseSteps; i++)
            {
                double u = _lqr.ComputeControlInput(s, reference, step);
                s = _shadowSolver.Step(_shadowPlant, s, u, 0.0, step);
                if (!WithinCaptureBounds(s, reference)) return false;
                if ((i & 7) == 7 && Lyapunov(s, reference) < target) return true;
            }
            return Lyapunov(s, reference) < target;
        }

        return false;
    }

    private bool WithinCaptureBounds(in PendulumState s, in PendulumState reference) =>
        double.IsFinite(s.X) && double.IsFinite(s.Dx)
        && double.IsFinite(s.DTheta1) && double.IsFinite(s.DTheta2)
        && Math.Abs(s.X) < RailLimit - CartMarginToRail
        && Math.Abs(DpcLinearizer.WrapAngle(s.Theta1 - reference.Theta1)) < AngleLimit
        && Math.Abs(DpcLinearizer.WrapAngle(s.Theta2 - reference.Theta2)) < AngleLimit;

    private void SetMode(SupervisorMode mode) => Volatile.Write(ref _modeInt, (int)mode);

    public void Dispose()
    {
        _swingUp.Dispose();
        _lqr.Dispose();
    }

    private void CacheParameters()
    {
        _alpha = _parameters["Alpha"];
        _beta = _parameters["Beta"];
        _lookaheadHorizon = _parameters["LookaheadHorizon"];
        _horizon = _parameters["HorizonTh"];
        _rho = _parameters["Rho"];
        _dwell = _parameters["DwellTime"];
        _maxForce = _parameters["MaxForce"];
        _lookaheadSteps = _lookaheadHorizon > 0 ? Math.Max(1, (int)Math.Round(_lookaheadHorizon / LookaheadStep)) : 0;
    }

    /// <summary>
    /// The force the supervisor can count on: its own saturation limit, but never more than the
    /// actuator limit u_max of the rig (plant parameter "umax"). The shadow rollouts and c_sat use it,
    /// so the predictions never assume more force than the cart can get (DLS.F.7).
    /// </summary>
    private double EffectiveMaxForce =>
        _plantParameters.TryGetValue("umax", out double umax) && umax > 0 ? Math.Min(_maxForce, umax) : _maxForce;

    private void ForwardMaxForce()
    {
        _lqr.SetParameter("MaxForce", EffectiveMaxForce);
        foreach (var d in _swingUp.GetParameterDescriptors())
        {
            if (d.Key == "MaxForce")
            {
                _swingUp.SetParameter("MaxForce", Math.Clamp(EffectiveMaxForce, d.MinValue, d.MaxValue));
                break;
            }
        }
    }

    // Copies the plant parameters into the shadow plant; L1/L2 before l1/l2, and COM distances are
    // clamped to the link length (as the LQR linearization does) so a partial update cannot throw.
    private void ConfigureShadowPlant()
    {
        foreach (var d in _shadowPlant.GetParameterDescriptors())
            if (d.Key != "l1" && d.Key != "l2" && _plantParameters.TryGetValue(d.Key, out double value))
                _shadowPlant.SetParameter(d.Key, value);
        if (_plantParameters.TryGetValue("l1", out double l1))
            _shadowPlant.SetParameter("l1", Math.Min(l1, _shadowPlant.GetParameter("L1")));
        if (_plantParameters.TryGetValue("l2", out double l2))
            _shadowPlant.SetParameter("l2", Math.Min(l2, _shadowPlant.GetParameter("L2")));
    }

    // Same Q, R and plant as the inner LQR, so K here equals the LQR's gains and P is its Riccati matrix.
    private void RecomputeLyapunovFunction()
    {
        Span<double> q =
        [
            _lqr.GetParameter("Qx"),
            _lqr.GetParameter("QTheta1"),
            _lqr.GetParameter("QTheta2"),
            _lqr.GetParameter("QDx"),
            _lqr.GetParameter("QDTheta1"),
            _lqr.GetParameter("QDTheta2")
        ];
        DpcLinearizer.SolveLqrGains(_plantParameters, q, _lqr.GetParameter("R"), _k, _p, _lqr.SampleTime);
        RecomputeSaturationLevel();
    }

    // c_sat = u_max² / (K P⁻¹ Kᵀ).
    private void RecomputeSaturationLevel()
    {
        _p.CopyTo(_work36, 0);
        _k.CopyTo(_work6, 0);
        SmallLinearSystem.Solve(_work36, _work6, 6);
        double kPinvK = 0;
        for (int i = 0; i < 6; i++) kPinvK += _k[i] * _work6[i];
        double cSat = kPinvK > 0 && double.IsFinite(kPinvK) ? EffectiveMaxForce * EffectiveMaxForce / kPinvK : 0.0;
        Volatile.Write(ref _cSat, cSat);
    }
}
