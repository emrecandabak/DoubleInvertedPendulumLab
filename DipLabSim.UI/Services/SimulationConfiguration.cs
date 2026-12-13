using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text.Json;
using System.Text.Json.Serialization;
using DipLabSim.Core;
using DipLabSim.Engine;
using DipLabSim.Physics;

namespace DipLabSim.UI.Services;

/// <summary>
/// Versioned JSON configuration for desktop save/load (DLS.F.34, F.35, I.10, IT.19, AT.15).
/// Uses the exact same camelCase JSON schema as DipLabSim.Simulation.LabParameters so
/// configuration files are interchangeable between the desktop WPF and web interfaces.
/// </summary>
public sealed class SimulationConfiguration : IJsonOnDeserialized
{
    public const int CurrentFormatVersion = 1;

    private static readonly string[] RigKeysAddedLater = ["xlim", "umax"];
    private static readonly DoublePendulumPlant ReferencePlant = new NonlinearEulerLagrangePlant();
    private static readonly LqrController ReferenceLqr = new();
    private static readonly CascadePidController ReferencePid = new();
    private static readonly SwingUpSupervisorController ReferenceSupervisor = new();

    public static readonly JsonSerializerOptions JsonOptions = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals,
        WriteIndented = true
    };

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

    public int FormatVersion { get; set; } = CurrentFormatVersion;
    public double StepSize { get; set; } = 0.001;
    public double SampleTime { get; set; } = SimulationLoop.DefaultSampleTime;
    public double FinalTime { get; set; } = 120.0;
    public double OutputInterval { get; set; } = 0.01;
    public double Reference { get; set; } = 0.0;
    public int PlantModel { get; set; } = 0; // 0 = EulerLagrange, 1 = NewtonEuler
    public int Solver { get; set; } = 2;     // 0 = ForwardEuler, 1 = Heun, 2 = Rk4, 3 = BackwardEuler
    public int Controller { get; set; } = 0; // 0 = Lqr, 1 = CascadePid, 2 = SwingUpSupervisor, 3 = OpenLoop
    public double InitialX { get; set; } = 0.0;
    public double InitialTheta1 { get; set; } = 0.05;
    public double InitialTheta2 { get; set; } = -0.03;

    public Dictionary<string, double> PlantParameters { get; set; } = CreateDefaultDictionary(ReferencePlant);
    public Dictionary<string, double>? ControllerPlantParameters { get; set; }
    public Dictionary<string, double> LqrParameters { get; set; } = CreateDefaultDictionary(ReferenceLqr);
    public Dictionary<string, double> CascadePidParameters { get; set; } = CreateDefaultDictionary(ReferencePid);
    public Dictionary<string, double> SwingUpParameters { get; set; } = CreateDefaultDictionary(ReferenceSupervisor);
    public SimulationScenario? Scenario { get; set; }

    public List<string> Problems()
    {
        var problems = new List<string>();

        if (FormatVersion != CurrentFormatVersion)
            problems.Add(string.Create(CultureInfo.InvariantCulture, $"Unsupported configuration formatVersion {FormatVersion} (supported: {CurrentFormatVersion})."));

        if (!double.IsFinite(StepSize) || !(StepSize > 0))
            problems.Add("The step must be positive.");
        else if (StepSize < 1e-4 - 1e-12 || StepSize > 0.01 + 1e-12)
            problems.Add("The step size dt must be between 0.0001 s and 0.01 s.");

        if (!double.IsFinite(SampleTime) || SampleTime < SimulationLoop.MinSampleTime - 1e-12 || SampleTime > SimulationLoop.MaxSampleTime + 1e-12)
            problems.Add("The controller sample time Ts must be between 0.001 s and 0.05 s.");
        else if (double.IsFinite(StepSize) && StepSize > 0 && !SimulationLoop.IsWholeMultiple(SampleTime, StepSize))
            problems.Add("The controller sample time Ts must be a whole number of steps.");

        if (!double.IsFinite(FinalTime) || FinalTime < 0)
            problems.Add("The final time must be 0 (run until stopped) or a positive finite number.");
        else if (FinalTime > 0 && double.IsFinite(StepSize) && StepSize > 0 && FinalTime <= StepSize)
            problems.Add("The final time must be longer than one step.");

        if (!double.IsFinite(OutputInterval) || OutputInterval <= 0 || OutputInterval > 1.0)
            problems.Add("The output interval must be between dt and 1.0 s.");
        else if (double.IsFinite(StepSize) && StepSize > 0 && !SimulationLoop.IsWholeMultiple(OutputInterval, StepSize))
            problems.Add("The output interval must be a whole number of steps.");

        if (PlantModel is < 0 or > 1) problems.Add("Unknown plant model selection.");
        if (Solver is < 0 or > 3) problems.Add("Unknown ODE solver selection.");
        if (Controller is < 0 or > 3) problems.Add("Unknown controller selection.");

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
        ValidateLinkCom(PlantParameters, "Lower", "Upper", problems);

        if (ControllerPlantParameters is not null)
        {
            ValidateComponentParameters(ControllerPlantParameters, ReferencePlant.GetParameterDescriptors(), "Controller Plant", problems);
            ValidateLinkCom(ControllerPlantParameters, "Controller plant lower", "Controller plant upper", problems);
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

    public static bool TryDeserialize(string json, out SimulationConfiguration? config, out List<string> problems)
    {
        problems = new List<string>();
        config = null;
        if (string.IsNullOrWhiteSpace(json))
        {
            problems.Add("Configuration file is empty.");
            return false;
        }

        try
        {
            config = JsonSerializer.Deserialize<SimulationConfiguration>(json, JsonOptions);
        }
        catch (Exception ex) when (ex is JsonException or NotSupportedException)
        {
            problems.Add($"Invalid JSON: {ex.Message}");
            return false;
        }

        if (config is null)
        {
            problems.Add("Configuration JSON deserialized to null.");
            return false;
        }

        problems = config.Problems();
        if (problems.Count > 0)
        {
            config = null;
            return false;
        }
        return true;
    }

    public string Serialize() => JsonSerializer.Serialize(this, JsonOptions);

    private static void ValidateLinkCom(Dictionary<string, double>? values, string lowerLabel, string upperLabel, List<string> problems)
    {
        if (values is null) return;
        if (values.TryGetValue("L1", out double l1) && values.TryGetValue("l1", out double r1)
            && double.IsFinite(l1) && double.IsFinite(r1) && r1 > l1 + 1e-12)
            problems.Add($"{lowerLabel} link COM distance l1 cannot exceed link length L1.");
        if (values.TryGetValue("L2", out double l2) && values.TryGetValue("l2", out double r2)
            && double.IsFinite(l2) && double.IsFinite(r2) && r2 > l2 + 1e-12)
            problems.Add($"{upperLabel} link COM distance l2 cannot exceed link length L2.");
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
                if (descriptors[i].Key == key) { known = true; break; }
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
}
