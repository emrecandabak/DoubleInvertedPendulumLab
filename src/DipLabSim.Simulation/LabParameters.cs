using System.Globalization;
using System.Text.Json.Serialization;
namespace DipLabSim.Simulation;

public enum PlantModelKind
{
    EulerLagrange = 0,
    NewtonEuler = 1
}

public enum SolverKind
{
    ForwardEuler = 0,
    Heun = 1,
    Rk4 = 2,
    BackwardEuler = 3
}

public enum ControllerKind
{
    Lqr = 0,
    CascadePid = 1,
    SwingUpSupervisor = 2,
    OpenLoop = 3
}

/// <summary>
/// Everything one run needs, in SI units. The page receives it as defaults, edits it and
/// sends it back with Start. Carries the validation rules the server checks before a run.
/// </summary>
public sealed class LabParameters : IJsonOnDeserialized
{
    /// <summary>Current configuration file schema version (DLS.F.34, I.10).</summary>
    public const int CurrentFormatVersion = 1;

    /// <summary>
    /// Plant parameters added after files were first saved (the rig limits x_lim and u_max, DLS-REQ
    /// Table 2). A file without them is read with their reference values, so older saved experiments
    /// still load. Every other missing value is still an error (DLS.F.35).
    /// </summary>
    private static readonly string[] RigKeysAddedLater = ["xlim", "umax"];

    void IJsonOnDeserialized.OnDeserialized()
    {
        BackfillRigLimits(PlantParameters);
        BackfillRigLimits(ControllerPlantParameters);
    }

    private static void BackfillRigLimits(Dictionary<string, double>? dict)
    {
        if (dict is null) return;
        foreach (var key in RigKeysAddedLater)
            if (!dict.ContainsKey(key)) dict[key] = ReferencePlant.GetParameter(key);
    }

    private static readonly DoublePendulumPlant ReferencePlant = new NonlinearEulerLagrangePlant();
    private static readonly LqrController ReferenceLqr = new();
    private static readonly CascadePidController ReferencePid = new();
    private static readonly SwingUpSupervisorController ReferenceSupervisor = new();

    /// <summary>Configuration file format version (DLS.I.10).</summary>
    public int FormatVersion { get; set; } = CurrentFormatVersion;

    /// <summary>Fixed integration step (s).</summary>
    public double StepSize { get; set; } = 0.001;

    /// <summary>Controller sample time Ts (s), 0.001 to 0.05 s, default 0.005 s (DLS.F.26, F.19).</summary>
    public double SampleTime { get; set; } = DpcLinearizer.DefaultSampleTime;

    /// <summary>
    /// Time at which the run stops (s), default 120 s, no upper limit. 0 means a live run that
    /// goes on until the user stops it (DLS.P.9); a whole run computed at once needs a final time.
    /// </summary>
    public double FinalTime { get; set; } = 120.0;

    /// <summary>Time between two frames sent to the page (s).</summary>
    public double OutputInterval { get; set; } = 0.01;

    /// <summary>Cart position reference at the start of the run, in m.</summary>
    public double Reference { get; set; } = 0.0;

    /// <summary>Selected plant formulation.</summary>
    public PlantModelKind PlantModel { get; set; } = PlantModelKind.EulerLagrange;

    /// <summary>Selected fixed-step ODE solver.</summary>
    public SolverKind Solver { get; set; } = SolverKind.Rk4;

    /// <summary>Selected feedback controller.</summary>
    public ControllerKind Controller { get; set; } = ControllerKind.Lqr;

    /// <summary>Initial horizontal cart position x(0) in m (within ±x_lim, default 1.8 m).</summary>
    public double InitialX { get; set; } = 0.0;

    /// <summary>Initial lower-link angle theta1(0) from upright in rad.</summary>
    public double InitialTheta1 { get; set; } = 0.05;

    /// <summary>Initial upper-link angle theta2(0) from upright in rad.</summary>
    public double InitialTheta2 { get; set; } = -0.03;

    /// <summary>Physical parameters of the cart and two links, in SI units.</summary>
    public Dictionary<string, double> PlantParameters { get; set; } = CreateDefaultDictionary(ReferencePlant);

    /// <summary>
    /// Optional separate plant parameter set assumed by the controller (DLS.F.11, P.4).
    /// Null means the controller uses <see cref="PlantParameters"/> (no model mismatch).
    /// </summary>
    public Dictionary<string, double>? ControllerPlantParameters { get; set; }

    /// <summary>Tuning parameters for the LQR controller.</summary>
    public Dictionary<string, double> LqrParameters { get; set; } = CreateDefaultDictionary(ReferenceLqr);

    /// <summary>Tuning parameters for the Cascade PID controller.</summary>
    public Dictionary<string, double> CascadePidParameters { get; set; } = CreateDefaultDictionary(ReferencePid);

    /// <summary>Tuning parameters for the Swing-Up Supervisor controller.</summary>
    public Dictionary<string, double> SwingUpParameters { get; set; } = CreateDefaultDictionary(ReferenceSupervisor);

    /// <summary>Optional deterministic JSON scenario of timed reference/disturbance events (DLS.F.37, AT.17).</summary>
    public SimulationScenario? Scenario { get; set; }

    /// <summary>
    /// The rules the server checks before a run starts. The page may check them too, for the
    /// user's convenience, but the server never relies on it. An empty list means "start".
    /// </summary>
    public List<string> Problems()
    {
        var problems = new List<string>();

        if (FormatVersion != CurrentFormatVersion)
            problems.Add(string.Create(CultureInfo.InvariantCulture, $"Unsupported configuration formatVersion {FormatVersion} (supported: {CurrentFormatVersion})."));

        if (!double.IsFinite(StepSize) || !(StepSize > 0))
            problems.Add("The step must be positive.");
        else if (StepSize < 1e-4 || StepSize > 0.01)
            problems.Add("The step size dt must be between 0.0001 s and 0.01 s.");

        if (!double.IsFinite(SampleTime) || SampleTime < 0.001 - 1e-12 || SampleTime > 0.05 + 1e-12)
            problems.Add("The controller sample time Ts must be between 0.001 s and 0.05 s.");
        else if (double.IsFinite(StepSize) && StepSize > 0 && !IsWholeMultiple(SampleTime, StepSize))
            problems.Add("The controller sample time Ts must be a whole number of steps.");

        if (!double.IsFinite(FinalTime) || FinalTime < 0)
            problems.Add("The final time must be 0 (run until stopped) or a positive finite number.");
        else if (FinalTime > 0 && double.IsFinite(StepSize) && StepSize > 0 && FinalTime <= StepSize)
            problems.Add("The final time must be longer than one step.");

        if (!double.IsFinite(OutputInterval) || OutputInterval <= 0 || OutputInterval > 1.0)
            problems.Add("The output interval must be between dt and 1.0 s.");
        else if (double.IsFinite(StepSize) && StepSize > 0 && !IsWholeMultiple(OutputInterval, StepSize))
            problems.Add("The output interval must be a whole number of steps.");

        if (!Enum.IsDefined(PlantModel))
            problems.Add("Unknown plant model selection.");
        if (!Enum.IsDefined(Solver))
            problems.Add("Unknown ODE solver selection.");
        if (!Enum.IsDefined(Controller))
            problems.Add("Unknown controller selection.");

        // The track half length is itself a plant parameter (checked below); use it when it is valid.
        double xlim = PlantParameters is not null && PlantParameters.TryGetValue("xlim", out double xl)
                      && double.IsFinite(xl) && xl > 0 ? xl : ReferencePlant.TrackHalfLength;
        if (!double.IsFinite(Reference) || Math.Abs(Reference) > xlim)
            problems.Add(string.Create(CultureInfo.InvariantCulture, $"The cart reference must be finite and within ±{xlim:0.0##} m (the track half length x_lim)."));

        if (!double.IsFinite(InitialX) || Math.Abs(InitialX) > xlim)
            problems.Add(string.Create(CultureInfo.InvariantCulture, $"Initial cart position x must be within ±{xlim:0.0##} m (the track half length x_lim)."));
        if (!double.IsFinite(InitialTheta1) || Math.Abs(InitialTheta1) > 10.0 * Math.PI)
            problems.Add("Initial lower-link angle theta1 must be finite and within [-10π, 10π] rad.");
        if (!double.IsFinite(InitialTheta2) || Math.Abs(InitialTheta2) > 10.0 * Math.PI)
            problems.Add("Initial upper-link angle theta2 must be finite and within [-10π, 10π] rad.");

        ValidateComponentParameters(PlantParameters, ReferencePlant.GetParameterDescriptors(), "Plant", problems);
        if (PlantParameters is not null)
        {
            if (PlantParameters.TryGetValue("L1", out double l1) && PlantParameters.TryGetValue("l1", out double r1)
                && double.IsFinite(l1) && double.IsFinite(r1) && r1 > l1 + 1e-12)
            {
                problems.Add("Lower link COM distance l1 cannot exceed link length L1.");
            }
            if (PlantParameters.TryGetValue("L2", out double l2) && PlantParameters.TryGetValue("l2", out double r2)
                && double.IsFinite(l2) && double.IsFinite(r2) && r2 > l2 + 1e-12)
            {
                problems.Add("Upper link COM distance l2 cannot exceed link length L2.");
            }
        }

        if (ControllerPlantParameters is not null)
        {
            ValidateComponentParameters(ControllerPlantParameters, ReferencePlant.GetParameterDescriptors(), "Controller Plant", problems);
            if (ControllerPlantParameters.TryGetValue("L1", out double cl1) && ControllerPlantParameters.TryGetValue("l1", out double cr1)
                && double.IsFinite(cl1) && double.IsFinite(cr1) && cr1 > cl1 + 1e-12)
            {
                problems.Add("Controller plant lower link COM distance l1 cannot exceed link length L1.");
            }
            if (ControllerPlantParameters.TryGetValue("L2", out double cl2) && ControllerPlantParameters.TryGetValue("l2", out double cr2)
                && double.IsFinite(cl2) && double.IsFinite(cr2) && cr2 > cl2 + 1e-12)
            {
                problems.Add("Controller plant upper link COM distance l2 cannot exceed link length L2.");
            }
        }

        ValidateComponentParameters(LqrParameters, ReferenceLqr.GetParameterDescriptors(), "LQR", problems);
        ValidateComponentParameters(CascadePidParameters, ReferencePid.GetParameterDescriptors(), "Cascade PID", problems);
        ValidateComponentParameters(SwingUpParameters, ReferenceSupervisor.GetParameterDescriptors(), "Swing-Up Supervisor", problems);

        if (Scenario is not null)
        {
            double umax = PlantParameters is not null && PlantParameters.TryGetValue("umax", out double um)
                          && double.IsFinite(um) && um > 0 ? um : ReferencePlant.ForceLimit;
            problems.AddRange(Scenario.Problems(xlim, umax));
        }

        return problems;
    }

    private static void ValidateComponentParameters(
        Dictionary<string, double>? values,
        IReadOnlyList<ParameterDescriptor> descriptors,
        string groupLabel,
        List<string> problems)
    {
        if (values is null)
        {
            problems.Add($"{groupLabel} parameter dictionary is missing.");
            return;
        }

        foreach (var d in descriptors)
        {
            if (!values.TryGetValue(d.Key, out double val) || !double.IsFinite(val))
            {
                problems.Add($"{groupLabel} parameter '{d.Key}' ({d.DisplayName}) must be a finite number.");
            }
            else if (val < d.MinValue - 1e-12 || val > d.MaxValue + 1e-12)
            {
                problems.Add(string.Create(CultureInfo.InvariantCulture, $"{groupLabel} parameter '{d.Key}' ({d.DisplayName}) must be in [{d.MinValue}, {d.MaxValue}] {d.Unit}").TrimEnd() + ".");
            }
        }

        foreach (string key in values.Keys)
        {
            bool known = false;
            for (int i = 0; i < descriptors.Count; i++)
            {
                if (descriptors[i].Key == key) { known = true; break; }
            }
            if (!known)
                problems.Add($"Unknown {groupLabel} parameter '{key}'.");
        }
    }

    private static Dictionary<string, double> CreateDefaultDictionary(IConfigurableComponent component)
    {
        var list = component.GetParameterDescriptors();
        var dict = new Dictionary<string, double>(list.Count, StringComparer.Ordinal);
        foreach (var d in list)
            dict[d.Key] = component.GetParameter(d.Key);
        return dict;
    }

    private static bool IsWholeMultiple(double value, double step)
    {
        double ratio = value / step;
        return ratio >= 1.0 - 1e-9 && Math.Abs(ratio - Math.Round(ratio)) < 1e-6;
    }
}
