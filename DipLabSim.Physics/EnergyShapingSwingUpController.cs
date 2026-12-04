using DipLabSim.Core;

namespace DipLabSim.Physics;

/// <summary>
/// Energy-shaping and link-alignment swing-up law through collocated partial feedback linearization (PFL).
/// A desired cart acceleration pumps pendulum energy E_p toward E_up = g(d2 + d3), aligns the two links
/// in phase with relative-velocity coupling, smoothly kicks away from exact hanging rest, and keeps the
/// cart centred with soft nonlinear rail repulsion. The acceleration is mapped to cart force u through
/// the mass matrix of the Euler–Lagrange model. Stateless and zero-allocation per tick.
/// </summary>
public sealed class EnergyShapingSwingUpController : IController
{
    private static readonly ParameterDescriptor[] Descriptors =
    [
        new("KEnergy", "Energy Pumping Gain", "k_E", "1/(J·s)", "Swing-Up Law", 0.9, 0.0, 5.0, 0.01)
        {
            Help = "How hard the cart is moved to add (or remove) pendulum energy. Larger: the energy reaches the "
                + "upright level sooner, with larger cart motions."
        },
        new("KAlign", "Link Phase Alignment Gain", "k_align", "m/s²", "Swing-Up Law", 1.5, 0.0, 10.0, 0.1)
        {
            Help = "Encourages both links to swing in phase toward upright instead of folding out of phase."
        },
        new("KRelVel", "Relative Velocity Coupling", "k_rel", "m/s", "Swing-Up Law", 0.4, -2.0, 2.0, 0.05)
        {
            Help = "Couples relative link angular velocity into the cart swing-up acceleration to synchronize the links."
        },
        new("KCartX", "Cart Centring Stiffness", "k_x", "1/s²", "Swing-Up Law", 6.0, 0.0, 50.0, 0.1)
        {
            Help = "Pulls the cart back toward x = 0 during swing-up (with soft nonlinear rail repulsion) to keep it away from the rail ends."
        },
        new("KCartV", "Cart Centring Damping", "k_v", "1/s", "Swing-Up Law", 5.0, 0.0, 50.0, 0.1)
        {
            Help = "Damps the cart velocity during swing-up."
        },
        new("MaxAccel", "Cart Acceleration Limit", "a_max", "m/s²", "Swing-Up Law", 20.0, 0.5, 50.0, 0.5)
        {
            Help = "Upper limit on the cart acceleration the swing-up law asks for."
        },
        new("MaxForce", "Saturation Limit", "u_max", "N", "Swing-Up Law", 80.0, 5.0, 100.0, 1.0)
        {
            Help = "Actuator limit: the swing-up force is clipped to ±u_max."
        }
    ];

    private static readonly IReadOnlyList<ParameterDescriptor> ReadOnlyDescriptors = Array.AsReadOnly(Descriptors);

    // Smooth startup kick applied only near hanging rest so the law leaves θ₁ = θ₂ = π without a discontinuity at w = 0.
    private const double StartupSpeedThreshold = 0.3;
    private const double StartupKickAccel = 3.0;
    private const double RailSoftScale = 1.5;

    private readonly Dictionary<string, double> _parameters = new(StringComparer.Ordinal);
    private double _kEnergy, _kAlign, _kRelVel, _kCartX, _kCartV, _maxAccel, _maxForce;
    private double _d1, _d2, _d3, _d4, _d5, _d6, _g, _b, _c1, _c2;

    public string Name => "Energy-Shaping Swing-Up (PFL)";
    public string Description => "Collocated PFL: energy shaping with link-phase alignment and soft rail centering.";

    public EnergyShapingSwingUpController()
    {
        foreach (var item in Descriptors)
            _parameters[item.Key] = item.DefaultValue;
        CacheParameters();
        Initialize(DpcLinearizer.DefaultPlantParameters);
    }

    /// <summary>Upright potential energy E_up = g(d2 + d3) for the current plant.</summary>
    public double UprightEnergy => _g * (_d2 + _d3);

    public IReadOnlyList<ParameterDescriptor> GetParameterDescriptors() => ReadOnlyDescriptors;

    public double GetParameter(string key) => _parameters[key];

    public void SetParameter(string key, double value)
    {
        ParameterDescriptor? descriptor = null;
        foreach (var item in Descriptors)
            if (item.Key == key) { descriptor = item; break; }
        if (descriptor is null) throw new ArgumentException("Unknown swing-up parameter.", nameof(key));
        if (!double.IsFinite(value) || value < descriptor.MinValue || value > descriptor.MaxValue)
            throw new ArgumentOutOfRangeException(nameof(value));
        _parameters[key] = value;
        CacheParameters();
    }

    public void ResetParametersToDefaults()
    {
        foreach (var item in Descriptors)
            _parameters[item.Key] = item.DefaultValue;
        CacheParameters();
    }

    public void Initialize(IReadOnlyDictionary<string, double> plantParameters)
    {
        ArgumentNullException.ThrowIfNull(plantParameters);
        double mCart = DpcLinearizer.GetOrDefault(plantParameters, "M", 1.5);
        double m1 = DpcLinearizer.GetOrDefault(plantParameters, "m1", 0.5);
        double m2 = DpcLinearizer.GetOrDefault(plantParameters, "m2", 0.75);
        double l1 = DpcLinearizer.GetOrDefault(plantParameters, "L1", 0.5);
        double l2 = DpcLinearizer.GetOrDefault(plantParameters, "L2", 0.75);
        double r1 = Math.Min(l1, DpcLinearizer.GetOrDefault(plantParameters, "l1", 0.25));
        double r2 = Math.Min(l2, DpcLinearizer.GetOrDefault(plantParameters, "l2", 0.375));
        double j1 = DpcLinearizer.GetOrDefault(plantParameters, "J1", 0.010417);
        double j2 = DpcLinearizer.GetOrDefault(plantParameters, "J2", 0.035156);
        _g = DpcLinearizer.GetOrDefault(plantParameters, "g", 9.81);
        _b = DpcLinearizer.GetOrDefault(plantParameters, "b", 0.0);
        _c1 = DpcLinearizer.GetOrDefault(plantParameters, "c1", 0.0);
        _c2 = DpcLinearizer.GetOrDefault(plantParameters, "c2", 0.0);

        _d1 = mCart + m1 + m2;
        _d2 = m1 * r1 + m2 * l1;
        _d3 = m2 * r2;
        _d4 = j1 + m1 * r1 * r1 + m2 * l1 * l1;
        _d5 = m2 * l1 * r2;
        _d6 = j2 + m2 * r2 * r2;
    }

    /// <summary>Pendulum energy in the cart frame: link kinetic energy plus potential energy.</summary>
    public double PendulumEnergy(in PendulumState s) =>
        0.5 * (_d4 * s.DTheta1 * s.DTheta1 + _d6 * s.DTheta2 * s.DTheta2)
        + _d5 * Math.Cos(s.Theta1 - s.Theta2) * s.DTheta1 * s.DTheta2
        + _g * (_d2 * Math.Cos(s.Theta1) + _d3 * Math.Cos(s.Theta2));

    public double ComputeControlInput(in PendulumState state, in PendulumState reference, double dt)
    {
        double s1 = Math.Sin(state.Theta1), c1 = Math.Cos(state.Theta1);
        double s2 = Math.Sin(state.Theta2), c2 = Math.Cos(state.Theta2);
        double delta = state.Theta1 - state.Theta2;
        double sinDelta = Math.Sin(delta), cosDelta = Math.Cos(delta);

        // dE_p/dt = -xdd * w (undamped), so xdd = kE (E_p - E_up) w drives E_p to E_up.
        double energyError = PendulumEnergy(state) - UprightEnergy;
        double w = _d2 * c1 * state.DTheta1 + _d3 * c2 * state.DTheta2;

        // Smooth startup kick only when hanging nearly at rest (avoids discontinuous jump at w = 0).
        double speed = Math.Abs(state.DTheta1) + Math.Abs(state.DTheta2);
        double kick = (c1 < -0.7 && c2 < -0.7 && speed < StartupSpeedThreshold)
            ? -StartupKickAccel * (1.0 - speed / StartupSpeedThreshold)
            : 0.0;

        // Link phase alignment + relative angular velocity coupling keep both links swinging together.
        double aAlign = _kAlign * sinDelta * c1
            + _kRelVel * (state.DTheta1 - state.DTheta2) * cosDelta * c1;

        // Soft nonlinear cart centering prevents hitting the ±1.8 m rail ends.
        double xErr = state.X - reference.X;
        double xNorm = xErr / RailSoftScale;
        double aCart = -_kCartX * xErr * (1.0 + 2.0 * xNorm * xNorm)
            - _kCartV * (state.Dx - reference.Dx);

        double accel = Math.Clamp(_kEnergy * energyError * w + aAlign + aCart + kick, -_maxAccel, _maxAccel);

        // Collocated PFL: with xdd fixed, solve the 2x2 link block for the link accelerations,
        // then read u from the cart row of M(q) qdd = rhs + H u.
        double mx1 = _d2 * c1, mx2 = _d3 * c2;
        double m11 = _d4, m12 = _d5 * cosDelta, m22 = _d6;
        double relativeDamping = _c2 * (state.DTheta2 - state.DTheta1);
        double r1 = -_c1 * state.DTheta1 + relativeDamping
            - _d5 * sinDelta * state.DTheta2 * state.DTheta2 + _d2 * _g * s1 - mx1 * accel;
        double r2 = -relativeDamping
            + _d5 * sinDelta * state.DTheta1 * state.DTheta1 + _d3 * _g * s2 - mx2 * accel;
        double det = m11 * m22 - m12 * m12;
        double dd1 = (m22 * r1 - m12 * r2) / det;
        double dd2 = (m11 * r2 - m12 * r1) / det;

        double u = _d1 * accel + mx1 * dd1 + mx2 * dd2
            + _b * state.Dx
            - _d2 * s1 * state.DTheta1 * state.DTheta1
            - _d3 * s2 * state.DTheta2 * state.DTheta2;

        return double.IsFinite(u) ? Math.Clamp(u, -_maxForce, _maxForce) : 0.0;
    }

    public void Reset() { }

    public void Dispose() { }

    private void CacheParameters()
    {
        _kEnergy = _parameters["KEnergy"];
        _kAlign = _parameters["KAlign"];
        _kRelVel = _parameters["KRelVel"];
        _kCartX = _parameters["KCartX"];
        _kCartV = _parameters["KCartV"];
        _maxAccel = _parameters["MaxAccel"];
        _maxForce = _parameters["MaxForce"];
    }
}
