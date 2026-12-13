using DipLabSim.Simulation;
using Microsoft.AspNetCore.Mvc;

namespace DipLabSim.Api.Controllers;

/// <summary>
/// Questions with one answer under /api/simulation/. Anything that streams goes through the hub instead.
/// </summary>
[ApiController]
[Route("api/simulation")]
public sealed class SimulationController : Microsoft.AspNetCore.Mvc.ControllerBase
{
    private static readonly LabMetadata CachedMetadata = LabMetadata.Build();

    /// <summary>The engine's defaults. The page starts from these and never invents its own.</summary>
    [HttpGet("defaults")]
    public LabParameters Defaults() => new();

    /// <summary>Static UI descriptors, options, units, bounds and '?' help texts.</summary>
    [HttpGet("metadata")]
    public LabMetadata Metadata() => CachedMetadata;

    /// <summary>Validates parameters on the server and returns the initial t = 0 frame snapshot.</summary>
    [HttpPost("preview")]
    public ActionResult<Frame> Preview(LabParameters? parameters)
    {
        if (parameters is null)
            return BadRequest(new List<string> { "Parameters body is required." });

        var preview = LabInspector.Preview(parameters);
        if (preview.Problems.Count > 0 || preview.Frame is null)
            return BadRequest(preview.Problems);

        return preview.Frame;
    }

    /// <summary>Auto-calculates optimal controller gains on the server for the given plant parameters.</summary>
    [HttpPost("auto-calculate")]
    public ActionResult<AutoCalculateResponse> AutoCalculate(LabParameters? parameters)
    {
        if (parameters is null)
            return BadRequest(new List<string> { "Parameters body is required." });

        var result = LabInspector.AutoCalculate(parameters);
        if (result.Problems.Count > 0)
            return BadRequest(result.Problems);

        return result;
    }

    /// <summary>
    /// Most frames one whole-run answer may hold. This bounds the size of the answer, not the length
    /// of a run: 200 000 frames is 2000 s at the default 10 ms, and a live run has no limit at all.
    /// </summary>
    public const long MaxBatchFrames = 200_000;

    /// <summary>A whole run as fast as possible, every frame at once. For checks and static plots.</summary>
    [HttpPost("run")]
    public ActionResult<List<Frame>> Run(LabParameters? parameters)
    {
        if (parameters is null)
            return BadRequest(new List<string> { "Parameters body is required." });

        var problems = parameters.Problems();
        if (problems.Count == 0 && parameters.FinalTime == 0)
            problems.Add("A whole run computed at once needs a final time; 0 (until stopped) is for live runs only.");
        // Frames returned: one per output interval plus the frame at t = 0.
        if (problems.Count == 0 && Math.Round(parameters.FinalTime / parameters.OutputInterval) + 1 > MaxBatchFrames)
            problems.Add(FormattableString.Invariant(
                $"A whole run computed at once may hold at most {MaxBatchFrames} frames; use a longer output interval or a live run."));
        if (problems.Count > 0)
            return BadRequest(problems);

        return new LabEngine(parameters).Run().ToList();
    }

    /// <summary>Runs a simulation to completion and returns the logged signals as SI-unit CSV (DLS.F.36, I.11, AT.16).</summary>
    [HttpPost("export-csv")]
    public ActionResult ExportCsv(LabParameters? parameters)
    {
        if (parameters is null)
            return BadRequest(new List<string> { "Parameters body is required." });

        var problems = parameters.Problems();
        if (problems.Count == 0 && parameters.FinalTime == 0)
            problems.Add("CSV batch export needs a finite final time; for a live run export while paused or finished.");
        if (problems.Count > 0)
            return BadRequest(problems);

        var engine = new LabEngine(parameters);
        foreach (var _ in engine.Run()) { }
        return Content(engine.Log.ToCsv(), "text/csv; charset=utf-8");
    }
}
