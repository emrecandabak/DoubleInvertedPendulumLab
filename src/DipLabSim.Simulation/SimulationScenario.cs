using System.Globalization;
using System.Text.Json;
using System.Text.Json.Serialization;

namespace DipLabSim.Simulation;

/// <summary>Event types supported in a deterministic JSON scenario (DLS.F.37, F.9, AT.17).</summary>
[JsonConverter(typeof(JsonStringEnumConverter<ScenarioEventKind>))]
public enum ScenarioEventKind
{
    SetReference = 0,
    PushLink = 1,
    PulseCart = 2,
    SetManualCartForce = 3
}

/// <summary>One timed event inside a <see cref="SimulationScenario"/>, in SI units.</summary>
public sealed record ScenarioEvent(
    double Time,
    ScenarioEventKind Kind,
    double Value,
    double Duration = 0.0,
    DisturbanceTarget Target = DisturbanceTarget.UpperLinkTip);

/// <summary>
/// Deterministic, versioned JSON scenario definition (DLS.F.37, F.9, F.17, AT.17).
/// Kept identical in DipLabSim.Core and DipLabSim.Simulation so scenario files run
/// digit-for-digit identically on desktop and web.
/// </summary>
public sealed class SimulationScenario
{
    public const int CurrentFormatVersion = 1;

    public static readonly JsonSerializerOptions JsonOptions = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        PropertyNameCaseInsensitive = true,
        NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals,
        WriteIndented = true,
        Converters = { new JsonStringEnumConverter(JsonNamingPolicy.CamelCase, allowIntegerValues: true) }
    };

    public int FormatVersion { get; set; } = CurrentFormatVersion;
    public string Name { get; set; } = "Custom Scenario";
    public string? Description { get; set; }
    public List<ScenarioEvent> Events { get; set; } = [];

    public List<string> Problems(double xlim = 1.8, double umax = 80.0)
    {
        var problems = new List<string>();
        if (FormatVersion != CurrentFormatVersion)
            problems.Add(string.Create(CultureInfo.InvariantCulture, $"Unsupported scenario formatVersion {FormatVersion} (supported: {CurrentFormatVersion})."));
        if (Events is null)
        {
            problems.Add("Scenario events list is missing.");
            return problems;
        }

        for (int i = 0; i < Events.Count; i++)
        {
            var ev = Events[i];
            if (ev is null)
            {
                problems.Add($"Scenario event #{i + 1} is null.");
                continue;
            }
            if (!double.IsFinite(ev.Time) || ev.Time < 0)
                problems.Add($"Scenario event #{i + 1}: time must be finite and >= 0 s.");
            if (!Enum.IsDefined(ev.Kind))
            {
                problems.Add($"Scenario event #{i + 1}: unknown event kind.");
                continue;
            }
            if (!double.IsFinite(ev.Value))
            {
                problems.Add($"Scenario event #{i + 1}: value must be finite.");
                continue;
            }

            switch (ev.Kind)
            {
                case ScenarioEventKind.SetReference:
                    if (Math.Abs(ev.Value) > xlim + 1e-12)
                        problems.Add(string.Create(CultureInfo.InvariantCulture, $"Scenario event #{i + 1}: reference must be within ±{xlim:0.0##} m."));
                    break;
                case ScenarioEventKind.PushLink:
                    if (!Enum.IsDefined(ev.Target))
                        problems.Add($"Scenario event #{i + 1}: invalid link disturbance target.");
                    if (Math.Abs(ev.Value) > 30.0 + 1e-12)
                        problems.Add($"Scenario event #{i + 1}: link push force must be within ±30 N.");
                    if (!double.IsFinite(ev.Duration) || ev.Duration < 0.001 - 1e-12 || ev.Duration > 5.0 + 1e-12)
                        problems.Add($"Scenario event #{i + 1}: link push duration must be in [0.001, 5] s.");
                    break;
                case ScenarioEventKind.PulseCart:
                    if (Math.Abs(ev.Value) > umax + 1e-12)
                        problems.Add(string.Create(CultureInfo.InvariantCulture, $"Scenario event #{i + 1}: cart pulse force must be within ±{umax:0.##} N."));
                    if (!double.IsFinite(ev.Duration) || ev.Duration < 0.001 - 1e-12 || ev.Duration > 5.0 + 1e-12)
                        problems.Add($"Scenario event #{i + 1}: cart pulse duration must be in [0.001, 5] s.");
                    break;
                case ScenarioEventKind.SetManualCartForce:
                    if (Math.Abs(ev.Value) > umax + 1e-12)
                        problems.Add(string.Create(CultureInfo.InvariantCulture, $"Scenario event #{i + 1}: manual cart force must be within ±{umax:0.##} N."));
                    break;
            }
        }
        return problems;
    }

    public ScenarioEvent[] SortedEvents()
    {
        if (Events is null || Events.Count == 0) return [];
        var indexed = new (ScenarioEvent ev, int idx)[Events.Count];
        for (int i = 0; i < Events.Count; i++) indexed[i] = (Events[i], i);
        Array.Sort(indexed, (a, b) =>
        {
            int cmp = a.ev.Time.CompareTo(b.ev.Time);
            return cmp != 0 ? cmp : a.idx.CompareTo(b.idx);
        });
        var result = new ScenarioEvent[indexed.Length];
        for (int i = 0; i < indexed.Length; i++) result[i] = indexed[i].ev;
        return result;
    }

    public string Serialize() => JsonSerializer.Serialize(this, JsonOptions);

    public static bool TryDeserialize(
        string json,
        out SimulationScenario? scenario,
        out List<string> problems,
        double xlim = 1.8,
        double umax = 80.0)
    {
        problems = [];
        scenario = null;
        if (string.IsNullOrWhiteSpace(json))
        {
            problems.Add("Scenario JSON is empty.");
            return false;
        }
        try
        {
            scenario = JsonSerializer.Deserialize<SimulationScenario>(json, JsonOptions);
        }
        catch (Exception ex) when (ex is JsonException or NotSupportedException)
        {
            problems.Add($"Invalid scenario JSON: {ex.Message}");
            return false;
        }
        if (scenario is null)
        {
            problems.Add("Scenario JSON deserialized to null.");
            return false;
        }
        problems = scenario.Problems(xlim, umax);
        if (problems.Count > 0)
        {
            scenario = null;
            return false;
        }
        return true;
    }

    /// <summary>Standard DLS-TST S7 combined scenario (set-point steps + 100 ms and 1 ms upper-tip pushes).</summary>
    public static SimulationScenario CreateReferenceS7() => new()
    {
        FormatVersion = CurrentFormatVersion,
        Name = "S7 — Reference Determinism & Pulse Scenario",
        Description = "t=3 s: ref +0.5 m; t=7 s: upper tip +1 N (0.1 s); t=9 s: upper tip +1 N (1 ms); t=10 s: ref 0 m.",
        Events =
        [
            new(3.0, ScenarioEventKind.SetReference, 0.5),
            new(7.0, ScenarioEventKind.PushLink, 1.0, 0.1, DisturbanceTarget.UpperLinkTip),
            new(9.0, ScenarioEventKind.PushLink, 1.0, 0.001, DisturbanceTarget.UpperLinkTip),
            new(10.0, ScenarioEventKind.SetReference, 0.0)
        ]
    };
}
