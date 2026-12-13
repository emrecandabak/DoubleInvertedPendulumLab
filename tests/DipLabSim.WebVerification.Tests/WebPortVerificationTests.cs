using System.Collections.Concurrent;
using System.Diagnostics;
using System.Net;
using System.Net.Http.Json;
using System.Net.Sockets;
using System.Text.Json;
using System.Text.Json.Serialization;
using DipLabSim.Api.Hubs;
using DipLabSim.Simulation;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Hosting;
using Microsoft.AspNetCore.SignalR.Client;
using Microsoft.Extensions.DependencyInjection;
using Microsoft.Extensions.Logging;
using Xunit;
using Xunit.Abstractions;

namespace DipLabSim.WebVerification.Tests;

/// <summary>
/// Automated verification &amp; deliverable measurements for WEB.D.4 and Table 6 (Steps 2, 3, 4, 6, 7).
/// Compares the desktop WPF engine (DipLabSim.Engine) digit-for-digit against DipLabSim.Simulation.LabEngine,
/// tests HTTP endpoints and validation refusals, and measures a live 30 s SignalR run with pause, live inputs,
/// stop, tab disconnect, and error/NaN safety paths.
/// </summary>
public class WebPortVerificationTests(ITestOutputHelper output)
{
    private static readonly JsonSerializerOptions WebJsonOptions = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals
    };

    [Fact]
    public void Step2_DesktopWpfEngineAndWebLabEngineMatchDigitForDigit()
    {
        // Case A: LQR from perturbed upright (10 s, dt = 0.001 s)
        var wpfPlantA = new DipLabSim.Physics.NonlinearEulerLagrangePlant();
        var wpfSolverA = new DipLabSim.Physics.Rk4Solver();
        var wpfControllerA = new DipLabSim.Physics.LqrController();
        using var wpfLoopA = new DipLabSim.Engine.SimulationLoop(wpfPlantA, wpfSolverA, wpfControllerA);
        wpfLoopA.SetState(new DipLabSim.Core.PendulumState(0, 0.25, 0.05, -0.03, 0, 0, 0));
        for (int i = 0; i < 10_000; i++)
            wpfLoopA.StepOnce();
        var wpfEndA = wpfLoopA.PausedState;

        var webParamsA = new LabParameters
        {
            StepSize = 0.001,
            FinalTime = 10.0,
            OutputInterval = 0.01,
            PlantModel = PlantModelKind.EulerLagrange,
            Solver = SolverKind.Rk4,
            Controller = ControllerKind.Lqr,
            InitialX = 0.25,
            InitialTheta1 = 0.05,
            InitialTheta2 = -0.03
        };
        var webFramesA = new LabEngine(webParamsA).Run().ToList();
        var webEndA = webFramesA[^1];

        output.WriteLine("=== STEP 2 PARITY CHECK A: LQR 10 s (dt = 0.001 s) ===");
        output.WriteLine($"WPF : t={wpfEndA.Time:G17}, x={wpfEndA.X:G17}, th1={wpfEndA.Theta1:G17}, th2={wpfEndA.Theta2:G17}, dx={wpfEndA.Dx:G17}, dth1={wpfEndA.DTheta1:G17}, dth2={wpfEndA.DTheta2:G17}");
        output.WriteLine($"Web : t={webEndA.Time:G17}, x={webEndA.X:G17}, th1={webEndA.Theta1:G17}, th2={webEndA.Theta2:G17}, dx={webEndA.Dx:G17}, dth1={webEndA.DTheta1:G17}, dth2={webEndA.DTheta2:G17}");

        Assert.Equal(1001, webFramesA.Count);
        Assert.Equal(wpfEndA.Time, webEndA.Time);
        Assert.Equal(wpfEndA.X, webEndA.X);
        Assert.Equal(wpfEndA.Theta1, webEndA.Theta1);
        Assert.Equal(wpfEndA.Theta2, webEndA.Theta2);
        Assert.Equal(wpfEndA.Dx, webEndA.Dx);
        Assert.Equal(wpfEndA.DTheta1, webEndA.DTheta1);
        Assert.Equal(wpfEndA.DTheta2, webEndA.DTheta2);

        // Case B: Swing-Up Supervisor from exact Hanging (pi, pi) over 10 s (dt = 0.001 s)
        var wpfPlantB = new DipLabSim.Physics.NonlinearEulerLagrangePlant();
        var wpfSolverB = new DipLabSim.Physics.Rk4Solver();
        var wpfControllerB = new DipLabSim.Physics.SwingUpSupervisorController();
        using var wpfLoopB = new DipLabSim.Engine.SimulationLoop(wpfPlantB, wpfSolverB, wpfControllerB);
        wpfLoopB.SetState(new DipLabSim.Core.PendulumState(0, 0, Math.PI, Math.PI, 0, 0, 0));
        for (int i = 0; i < 10_000; i++)
            wpfLoopB.StepOnce();
        var wpfEndB = wpfLoopB.PausedState;

        var webParamsB = new LabParameters
        {
            StepSize = 0.001,
            FinalTime = 10.0,
            OutputInterval = 0.01,
            PlantModel = PlantModelKind.EulerLagrange,
            Solver = SolverKind.Rk4,
            Controller = ControllerKind.SwingUpSupervisor,
            InitialX = 0.0,
            InitialTheta1 = Math.PI,
            InitialTheta2 = Math.PI
        };
        var webEndB = new LabEngine(webParamsB).Run().Last();

        output.WriteLine("=== STEP 2 PARITY CHECK B: Swing-Up Supervisor from Hanging (π, π) 10 s ===");
        output.WriteLine($"WPF : t={wpfEndB.Time:G17}, x={wpfEndB.X:G17}, th1={wpfEndB.Theta1:G17}, th2={wpfEndB.Theta2:G17}, dx={wpfEndB.Dx:G17}, dth1={wpfEndB.DTheta1:G17}, dth2={wpfEndB.DTheta2:G17}");
        output.WriteLine($"Web : t={webEndB.Time:G17}, x={webEndB.X:G17}, th1={webEndB.Theta1:G17}, th2={webEndB.Theta2:G17}, dx={webEndB.Dx:G17}, dth1={webEndB.DTheta1:G17}, dth2={webEndB.DTheta2:G17}");

        Assert.Equal(wpfEndB.X, webEndB.X);
        Assert.Equal(wpfEndB.Theta1, webEndB.Theta1);
        Assert.Equal(wpfEndB.Theta2, webEndB.Theta2);
        Assert.Equal(wpfEndB.Dx, webEndB.Dx);
        Assert.Equal(wpfEndB.DTheta1, webEndB.DTheta1);
        Assert.Equal(wpfEndB.DTheta2, webEndB.DTheta2);

        // Invalid parameter checks
        var invalid = new LabParameters { FinalTime = -1, OutputInterval = 0.0035, StepSize = 0.001 };
        invalid.PlantParameters["l1"] = 2.0; // > L1
        var problems = invalid.Problems();
        Assert.NotEmpty(problems);
        Assert.Contains(problems, p => p.Contains("final time"));
        Assert.Contains(problems, p => p.Contains("whole number of steps"));
        Assert.Contains(problems, p => p.Contains("l1"));
    }

    [Fact]
    public async Task Step3_HttpDefaultsAndPostRunAndValidationRefusal()
    {
        await using var host = await StartTestServerAsync();
        using var http = new HttpClient { BaseAddress = new Uri(host.BaseUrl) };

        // 1. GET /api/simulation/defaults
        var defaultsRaw = await http.GetStringAsync("/api/simulation/defaults");
        Assert.Contains("\"stepSize\":0.001", defaultsRaw);
        Assert.Contains("\"finalTime\":120", defaultsRaw);
        Assert.Contains("\"outputInterval\":0.01", defaultsRaw);

        var defaults = JsonSerializer.Deserialize<LabParameters>(defaultsRaw, WebJsonOptions)!;
        Assert.Equal(120.0, defaults.FinalTime);

        // 2. POST /api/simulation/run (6 s at 10 ms -> 601 frames)
        defaults.FinalTime = 6.0;
        var runResp = await http.PostAsJsonAsync("/api/simulation/run", defaults, WebJsonOptions);
        Assert.Equal(HttpStatusCode.OK, runResp.StatusCode);
        var frames = await runResp.Content.ReadFromJsonAsync<List<Frame>>(WebJsonOptions);
        Assert.NotNull(frames);
        Assert.Equal(601, frames!.Count);

        // Open-loop sends null Reference
        defaults.Controller = ControllerKind.OpenLoop;
        defaults.FinalTime = 0.1;
        var openResp = await http.PostAsJsonAsync("/api/simulation/run", defaults, WebJsonOptions);
        var openFrames = await openResp.Content.ReadFromJsonAsync<List<Frame>>(WebJsonOptions);
        Assert.All(openFrames!, f => Assert.Null(f.Reference));

        // 3. Invalid parameter set -> HTTP 400 with messages
        defaults.FinalTime = -5.0;
        var badResp = await http.PostAsJsonAsync("/api/simulation/run", defaults, WebJsonOptions);
        Assert.Equal(HttpStatusCode.BadRequest, badResp.StatusCode);
        var badMessages = await badResp.Content.ReadFromJsonAsync<List<string>>(WebJsonOptions);
        Assert.NotNull(badMessages);
        Assert.Contains(badMessages!, m => m.Contains("final time"));

        // 4. No upper limit on run length (DLS.P.9): 750 s is a valid configuration, and 0 means
        //    "until stopped". A whole run at once still needs a final time and a bounded answer.
        defaults.FinalTime = 750.0;
        Assert.Empty(defaults.Problems());
        defaults.FinalTime = 0.0;
        Assert.Empty(defaults.Problems());
        var untilStoppedBatch = await http.PostAsJsonAsync("/api/simulation/run", defaults, WebJsonOptions);
        Assert.Equal(HttpStatusCode.BadRequest, untilStoppedBatch.StatusCode);
        Assert.Contains((await untilStoppedBatch.Content.ReadFromJsonAsync<List<string>>(WebJsonOptions))!, m => m.Contains("live runs only"));
        defaults.FinalTime = 2000.0; // 200 001 frames at 10 ms: one too many
        var justOver = await http.PostAsJsonAsync("/api/simulation/run", defaults, WebJsonOptions);
        Assert.Equal(HttpStatusCode.BadRequest, justOver.StatusCode);
        defaults.FinalTime = 1999.99; // 199 999 intervals + the frame at t = 0: allowed
        Assert.Empty(defaults.Problems());
        // A final time too large to count in steps behaves like "until stopped", it does not end at once.
        Assert.Equal(5, new LabEngine(new LabParameters { FinalTime = 1e300 }).Run().Take(5).Count());
        defaults.FinalTime = 5000.0; // 500 001 frames at 10 ms
        var hugeBatch = await http.PostAsJsonAsync("/api/simulation/run", defaults, WebJsonOptions);
        Assert.Equal(HttpStatusCode.BadRequest, hugeBatch.StatusCode);
        Assert.Contains((await hugeBatch.Content.ReadFromJsonAsync<List<string>>(WebJsonOptions))!, m => m.Contains("at most 200000 frames"));
    }

    [Fact]
    public async Task Step4_Step6_Step7_Live30sSignalRRunPacePauseLiveInputsStopAndFailurePaths()
    {
        await using var host = await StartTestServerAsync();

        var batches = new List<(double wallSec, Frame[] batch, bool duringPause)>();
        var completeTcs = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        var errors = new ConcurrentQueue<string>();
        bool currentlyPaused = false;

        await using var conn = new HubConnectionBuilder()
            .WithUrl($"{host.BaseUrl}/hubs/simulation")
            .AddJsonProtocol(o =>
            {
                o.PayloadSerializerOptions.PropertyNamingPolicy = JsonNamingPolicy.CamelCase;
                o.PayloadSerializerOptions.NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals;
            })
            .Build();

        var runWatch = new Stopwatch();
        conn.On<Frame[]>("FrameBatch", batch =>
        {
            lock (batches)
            {
                batches.Add((runWatch.Elapsed.TotalSeconds, batch, Volatile.Read(ref currentlyPaused)));
            }
        });
        conn.On("SimulationComplete", () => completeTcs.TrySetResult());
        conn.On<string>("SimulationError", msg => errors.Enqueue(msg));

        await conn.StartAsync();

        // --- 30 s live run with 1.0 s pause at 5 s + live inputs at 8 s and 10 s (WEB.D.4) ---
        var parameters = new LabParameters
        {
            StepSize = 0.001,
            FinalTime = 30.0,
            OutputInterval = 0.01,
            Controller = ControllerKind.Lqr,
            InitialX = 0.0,
            InitialTheta1 = 0.05,
            InitialTheta2 = -0.03
        };

        runWatch.Start();
        await conn.InvokeAsync("StartSimulation", parameters);

        // Wait ~5.0 s, then pause for 1.0 s
        await Task.Delay(5000);
        await conn.InvokeAsync("PauseSimulation");
        // Settle 80 ms so any in-flight batch sent right at Pause is drained before measuring the quiet pause window
        await Task.Delay(80);
        Volatile.Write(ref currentlyPaused, true);
        var pauseDurationWatch = Stopwatch.StartNew();
        await Task.Delay(1000);
        Volatile.Write(ref currentlyPaused, false);
        double actualPauseSec = pauseDurationWatch.Elapsed.TotalSeconds;
        await conn.InvokeAsync("ResumeSimulation");
        double resumeWallSec = runWatch.Elapsed.TotalSeconds;

        // At ~8 s simulated (~9 s wall), send live link push
        await Task.Delay(2900);
        int batchCountBeforePush;
        lock (batches) batchCountBeforePush = batches.Count;
        await conn.InvokeAsync("PushLink", DisturbanceTarget.UpperLinkTip, 2.0, 0.1);

        // At ~10 s simulated (~11 s wall), send live reference change
        await Task.Delay(2000);
        int batchCountBeforeRef;
        lock (batches) batchCountBeforeRef = batches.Count;
        await conn.InvokeAsync("SetReference", 0.35);

        // Wait for natural completion (~31 s total wall time)
        var completed = await Task.WhenAny(completeTcs.Task, Task.Delay(TimeSpan.FromSeconds(36)));
        double totalWallSec = runWatch.Elapsed.TotalSeconds;
        Assert.Same(completeTcs.Task, completed);
        Assert.Empty(errors);

        List<(double wallSec, Frame[] batch, bool duringPause)> snapshot;
        lock (batches) snapshot = [.. batches];

        int totalFrames = snapshot.Sum(b => b.batch.Length);
        int batchesDuringPause = snapshot.Count(b => b.duringPause);
        var prePause = snapshot.Where(b => b.wallSec < 4.8).ToList();
        var postPause = snapshot.Where(b => b.wallSec > 6.5 && b.wallSec < 30.5).ToList();

        double prePauseMinLag = prePause.Min(b => b.wallSec - b.batch[^1].Time);
        double prePauseMaxLag = prePause.Max(b => b.wallSec - b.batch[^1].Time);
        double prePauseMeanLag = prePause.Average(b => b.wallSec - b.batch[^1].Time);

        double postPauseMeanOffset = postPause.Average(b => b.wallSec - b.batch[^1].Time);

        // DLS.P.5: simulated time within 1 % of the wall-clock time elapsed since the run was
        // started or resumed, measured over at least 10 s. Anchored at the first batch of each
        // segment, so a constant start-up latency (e.g. a busy shared machine) is not drift.
        var resumed = snapshot.Where(b => b.wallSec > resumeWallSec).ToList();
        var paceSamples = resumed.Select(b => (b.wallSec, b.batch[^1].Time)).ToList();
        double worstDriftPercent = PaceDriftPercent(paceSamples, minWindowSec: 10.0);
        double startLatency = prePause[0].wallSec - prePause[0].batch[^1].Time;
        double activeRunDuration = prePause[^1].wallSec - prePause[0].wallSec;
        double messageRateHz = (prePause.Count - 1) / activeRunDuration;

        // Check live inputs appeared within next 1-2 batches
        bool pushAppearedPromptly = snapshot
            .Skip(batchCountBeforePush)
            .Take(3)
            .SelectMany(b => b.batch)
            .Any(f => Math.Abs(f.DisturbanceForce - 2.0) < 1e-6);

        bool refAppearedPromptly = snapshot
            .Skip(batchCountBeforeRef)
            .Take(3)
            .SelectMany(b => b.batch)
            .Any(f => f.Reference.HasValue && Math.Abs(f.Reference.Value - 0.35) < 1e-6);

        output.WriteLine("=== WEB.D.4: 30 s LIVE RUN + 1 s PAUSE MEASUREMENTS ===");
        output.WriteLine($"Total frames received     : {totalFrames} (expected 3001) across {snapshot.Count} batches");
        output.WriteLine($"Batch size                : {snapshot[0].batch.Length} frames/batch (~66 ms at 10 ms output interval)");
        output.WriteLine($"Message rate (running)    : {messageRateHz:F2} batches/s (expected ~14-15 batches/s)");
        output.WriteLine($"Pre-pause (wall - t_sim)  : min={prePauseMinLag:F4} s, max={prePauseMaxLag:F4} s, mean={prePauseMeanLag:F4} s (start-up latency, limit < 1 s)");
        output.WriteLine($"P.5 drift after resume    : worst {worstDriftPercent:F3} % over windows >= 10 s (limit 1 %)");
        output.WriteLine($"Batches during 1 s pause  : {batchesDuringPause} (expected 0)");
        output.WriteLine($"Post-pause mean offset    : {postPauseMeanOffset:F4} s (pause was ~{actualPauseSec + 0.08:F3} s)");
        output.WriteLine($"Whole run wall clock      : {totalWallSec:F3} s for 30.0 s simulated + ~{actualPauseSec + 0.08:F2} s paused");
        output.WriteLine($"Live Push in next batch   : {pushAppearedPromptly}");
        output.WriteLine($"Live SetRef in next batch : {refAppearedPromptly}");

        Assert.Equal(3001, totalFrames);
        Assert.Equal(0, batchesDuringPause);
        Assert.True(Math.Abs(prePauseMaxLag) < 1.0, $"Start-up lag {prePauseMaxLag:F4} s: the run stalled.");
        Assert.True(Math.Abs(startLatency) < 1.0, $"Start-up latency {startLatency:F4} s: the run stalled.");
        Assert.True(worstDriftPercent <= 1.0, $"P.5: simulated time drifted {worstDriftPercent:F3} % from the wall clock.");
        double expectedWall = 30.0 + actualPauseSec + 0.08;
        Assert.True(Math.Abs(totalWallSec - expectedWall) <= 0.01 * expectedWall + 0.2,
            $"Whole run took {totalWallSec:F3} s for {expectedWall:F3} s (1 % plus start-up latency allowed).");
        Assert.True(pushAppearedPromptly, "PushLink did not appear within the next batch.");
        Assert.True(refAppearedPromptly, "SetReference did not appear within the next batch.");

        // --- Check StopSimulation() stops immediately with no trailing batches ---
        lock (batches) batches.Clear();
        await conn.InvokeAsync("StartSimulation", new LabParameters { FinalTime = 10.0 });
        await Task.Delay(250);
        await conn.InvokeAsync("StopSimulation");
        await Task.Delay(80);
        int countAfterStop;
        lock (batches) countAfterStop = batches.Count;
        await Task.Delay(300);
        int countLater;
        lock (batches) countLater = batches.Count;
        Assert.Equal(countAfterStop, countLater);

        // --- Step 7 Failure Paths: Invalid live input & engine numerical failure reach page as SimulationError without dropping connection ---
        while (errors.TryDequeue(out _)) { }
        await conn.InvokeAsync("SetReference", 99.0); // invalid > 1.8 m
        await Task.Delay(100);
        Assert.True(errors.TryDequeue(out string? refErr) && refErr.Contains("Reference"));
        Assert.Equal(HubConnectionState.Connected, conn.State);

        // Engine exception (Forward Euler at huge dt = 0.01 s with aggressive manual pushes / Backward Euler non-convergence)
        var badEngineParams = new LabParameters
        {
            StepSize = 0.01,
            SampleTime = 0.01,
            OutputInterval = 0.01,
            FinalTime = 10.0,
            Solver = SolverKind.BackwardEuler,
            Controller = ControllerKind.OpenLoop,
            InitialTheta1 = 1.2,
            InitialTheta2 = -1.4
        };
        badEngineParams.PlantParameters["M"] = 0.1;
        badEngineParams.PlantParameters["J1"] = 1e-6;
        badEngineParams.PlantParameters["J2"] = 1e-6;
        await conn.InvokeAsync("StartSimulation", badEngineParams);
        await conn.InvokeAsync("PushLink", DisturbanceTarget.UpperLinkTip, 30.0, 2.0);
        await Task.Delay(500);
        Assert.Contains(errors, e => e.Contains("Backward Euler"));
        Assert.Equal(HubConnectionState.Connected, conn.State);

        // --- Tab close / disconnect stops any active run on server ---
        await conn.InvokeAsync("StartSimulation", new LabParameters { FinalTime = 30.0 });
        await Task.Delay(150);
        Assert.True(SimulationHub.ActiveSessionCount >= 1);
        await conn.DisposeAsync();
        await Task.Delay(150);
        Assert.Equal(0, SimulationHub.ActiveSessionCount);
    }

    private sealed class TestServerHandle(WebApplication app, string baseUrl) : IAsyncDisposable
    {
        public string BaseUrl { get; } = baseUrl;
        public async ValueTask DisposeAsync()
        {
            await app.StopAsync();
            await app.DisposeAsync();
        }
    }

    private static async Task<TestServerHandle> StartTestServerAsync()
    {
        int port = GetFreePort();
        string baseUrl = $"http://127.0.0.1:{port}";

        var builder = WebApplication.CreateBuilder();
        builder.Logging.ClearProviders();
        builder.WebHost.UseUrls(baseUrl);
        builder.Services
            .AddControllers()
            .AddApplicationPart(typeof(DipLabSim.Api.Controllers.SimulationController).Assembly)
            .AddJsonOptions(o =>
            {
                o.JsonSerializerOptions.PropertyNamingPolicy = JsonNamingPolicy.CamelCase;
                o.JsonSerializerOptions.NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals;
            });
        builder.Services.AddSignalR().AddJsonProtocol(o =>
        {
            o.PayloadSerializerOptions.PropertyNamingPolicy = JsonNamingPolicy.CamelCase;
            o.PayloadSerializerOptions.NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals;
        });

        var app = builder.Build();
        app.MapControllers();
        app.MapHub<SimulationHub>("/hubs/simulation");
        await app.StartAsync();
        return new TestServerHandle(app, baseUrl);
    }

    private static int GetFreePort()
    {
        using var listener = new TcpListener(IPAddress.Loopback, 0);
        listener.Start();
        return ((IPEndPoint)listener.LocalEndpoint).Port;
    }

    // DLS.P.9: a live run with no final time (0) goes on until it is stopped.
    [Fact]
    public async Task LiveRunWithoutFinalTimeRunsUntilStopped()
    {
        await using var host = await StartTestServerAsync();
        var lastTime = 0.0; int batchCount = 0;
        var complete = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        var errors = new ConcurrentQueue<string>();
        await using var conn = new HubConnectionBuilder()
            .WithUrl($"{host.BaseUrl}/hubs/simulation")
            .AddJsonProtocol(o =>
            {
                o.PayloadSerializerOptions.PropertyNamingPolicy = JsonNamingPolicy.CamelCase;
                o.PayloadSerializerOptions.NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals;
            })
            .Build();
        conn.On<Frame[]>("FrameBatch", b => { Volatile.Write(ref lastTime, b[^1].Time); Interlocked.Increment(ref batchCount); });
        conn.On("SimulationComplete", () => complete.TrySetResult());
        conn.On<string>("SimulationError", m => errors.Enqueue(m));
        await conn.StartAsync();

        await conn.InvokeAsync("StartSimulation", new LabParameters { FinalTime = 0.0 });
        await Task.Delay(2500);
        Assert.Empty(errors);
        Assert.False(complete.Task.IsCompleted);
        Assert.True(Volatile.Read(ref lastTime) > 1.5, $"only reached t = {Volatile.Read(ref lastTime)} s");

        await conn.InvokeAsync("StopSimulation");
        await Task.Delay(150);
        int afterStop = Volatile.Read(ref batchCount);
        await Task.Delay(400);
        Assert.Equal(afterStop, Volatile.Read(ref batchCount));
        Assert.False(complete.Task.IsCompleted);
    }

    // A configuration file saved before the rig limits became plant parameters has no xlim/umax:
    // it still loads, with the reference values; a file without another value is still refused.
    [Fact]
    public void ConfigWithoutRigLimitsLoadsWithReferenceValues()
    {
        var p = new LabParameters();
        p.PlantParameters.Remove("xlim"); p.PlantParameters.Remove("umax");
        string oldFile = JsonSerializer.Serialize(p, WebJsonOptions);
        Assert.DoesNotContain("xlim", oldFile);
        var loaded = JsonSerializer.Deserialize<LabParameters>(oldFile, WebJsonOptions)!;
        Assert.Empty(loaded.Problems());
        Assert.Equal(1.8, loaded.PlantParameters["xlim"]);
        Assert.Equal(80.0, loaded.PlantParameters["umax"]);

        p.PlantParameters.Remove("m2");
        var noM2 = JsonSerializer.Deserialize<LabParameters>(JsonSerializer.Serialize(p, WebJsonOptions), WebJsonOptions)!;
        Assert.Contains(noM2.Problems(), m => m.Contains("m2"));

        // Format version 99 and non-multiple Ts are rejected (IT.19, IT.10)
        var v99 = new LabParameters { FormatVersion = 99 };
        Assert.Contains(v99.Problems(), m => m.Contains("formatVersion"));
        var badTs = new LabParameters { StepSize = 0.001, SampleTime = 0.0045 };
        Assert.Contains(badTs.Problems(), m => m.Contains("sample time"));
    }

    // 17-digit parity between WPF engine and Web LabEngine with model mismatch (AT.9) and LinksLost (AT.8).
    [Fact]
    public void DesktopAndWebEnginesMatchDigitForDigitWithModelMismatchAndLinksLost()
    {
        // Case 1: Model mismatch (m2 = 0.9 plant, m2 = 0.75 controller) at Ts = 5 ms
        var wpfPlant = new DipLabSim.Physics.NonlinearEulerLagrangePlant();
        var nominal = wpfPlant.GetParameterDescriptors().ToDictionary(d => d.Key, d => wpfPlant.GetParameter(d.Key));
        wpfPlant.SetParameter("m2", 0.9);
        var wpfLqr = new DipLabSim.Physics.LqrController { SampleTime = 0.005 };
        using var wpfLoop = new DipLabSim.Engine.SimulationLoop(wpfPlant, new DipLabSim.Physics.Rk4Solver(), wpfLqr);
        wpfLoop.Configure(wpfPlant, new DipLabSim.Physics.Rk4Solver(), wpfLqr, 0.001, 0.005, nominal);
        wpfLoop.SetState(new DipLabSim.Core.PendulumState(0, 0, 0.08, -0.05, 0, 0, 0));
        for (int i = 0; i < 4000; i++) wpfLoop.StepOnce();
        var wpfEnd = wpfLoop.PausedState;

        var webParams = new LabParameters
        {
            StepSize = 0.001,
            SampleTime = 0.005,
            FinalTime = 4.0,
            OutputInterval = 0.01,
            Controller = ControllerKind.Lqr,
            InitialTheta1 = 0.08,
            InitialTheta2 = -0.05
        };
        webParams.ControllerPlantParameters = new Dictionary<string, double>(webParams.PlantParameters);
        webParams.PlantParameters["m2"] = 0.9;
        var webEnd = new LabEngine(webParams).Run().Last();

        Assert.Equal(wpfEnd.X, webEnd.X);
        Assert.Equal(wpfEnd.Theta1, webEnd.Theta1);
        Assert.Equal(wpfEnd.Theta2, webEnd.Theta2);
        Assert.Equal(wpfEnd.Dx, webEnd.Dx);
        Assert.Equal(wpfEnd.DTheta1, webEnd.DTheta1);
        Assert.Equal(wpfEnd.DTheta2, webEnd.DTheta2);

        // Case 2: LinksLost cutoff (AT.8): 3 N upper-tip push at t = 1 s
        var wpfPlant2 = new DipLabSim.Physics.NonlinearEulerLagrangePlant();
        var wpfLqr2 = new DipLabSim.Physics.LqrController { SampleTime = 0.005 };
        using var wpfLoop2 = new DipLabSim.Engine.SimulationLoop(wpfPlant2, new DipLabSim.Physics.Rk4Solver(), wpfLqr2);
        wpfLoop2.SetState(DipLabSim.Core.PendulumState.Zero);
        for (int i = 0; i < 3000; i++)
        {
            if (i == 1000) wpfLoop2.Push(DipLabSim.Core.DisturbanceTarget.UpperLinkTip, 3.0, 0.1);
            wpfLoop2.StepOnce();
        }
        var wpfLost = wpfLoop2.PausedState;
        Assert.Equal(DipLabSim.Core.SimulationRunState.LinksLost, wpfLoop2.RunState);

        var webParams2 = new LabParameters { StepSize = 0.001, SampleTime = 0.005, FinalTime = 3.0, OutputInterval = 0.001, Controller = ControllerKind.Lqr, InitialTheta1 = 0, InitialTheta2 = 0 };
        var webEng2 = new LabEngine(webParams2);
        bool pushed = false;
        Frame? webLost = null;
        foreach (var fr in webEng2.Run())
        {
            webLost = fr;
            if (!pushed && fr.Time >= 1.0 - 1e-9) { webEng2.PushLink(DisturbanceTarget.UpperLinkTip, 3.0, 0.1); pushed = true; }
        }
        Assert.Equal(SimulationRunState.LinksLost, webLost!.RunState);
        Assert.Equal(0.0, webLost.Control);
        Assert.Equal(wpfLost.X, webLost.X);
        Assert.Equal(wpfLost.Theta1, webLost.Theta1);
        Assert.Equal(wpfLost.Theta2, webLost.Theta2);
    }

    // DLS.DM.5, AT.16, AT.17: preview exposes open-loop poles, CSV endpoint preserves 1 ms pulse at 10 ms output,
    // and WPF/Web engines execute the exact same JSON S7 scenario digit-for-digit identically.
    [Fact]
    public async Task PolesPreviewCsvWith1msPulseAndDesktopWebScenarioParity()
    {
        await using var host = await StartTestServerAsync();
        using var http = new HttpClient { BaseAddress = new Uri(host.BaseUrl) };

        // DM.5: preview exposes open-loop poles and updates when L2 = 0.6 m
        var p = new LabParameters();
        var prev1 = await (await http.PostAsJsonAsync("/api/simulation/preview", p, WebJsonOptions)).Content.ReadFromJsonAsync<Frame>(WebJsonOptions);
        Assert.Contains("+10.388", prev1!.OpenLoopPolesSummary);
        p.PlantParameters["L2"] = 0.6; p.PlantParameters["l2"] = 0.3;
        var prev2 = await (await http.PostAsJsonAsync("/api/simulation/preview", p, WebJsonOptions)).Content.ReadFromJsonAsync<Frame>(WebJsonOptions);
        Assert.Contains("+9.598", prev2!.OpenLoopPolesSummary);

        // AT.16 + AT.17: 1 ms pulse at t = 0.5 s inside a 10 ms OutputInterval run is visible in exported CSV
        var pCsv = new LabParameters
        {
            StepSize = 0.001,
            SampleTime = 0.005,
            OutputInterval = 0.01,
            FinalTime = 1.0,
            Controller = ControllerKind.Lqr,
            InitialTheta1 = 0,
            InitialTheta2 = 0,
            Scenario = new SimulationScenario
            {
                Name = "1ms pulse visibility",
                Events = [new(0.5, ScenarioEventKind.PushLink, 2.0, 0.001, DisturbanceTarget.UpperLinkTip)]
            }
        };
        var csvResp = await http.PostAsJsonAsync("/api/simulation/export-csv", pCsv, WebJsonOptions);
        Assert.Equal(HttpStatusCode.OK, csvResp.StatusCode);
        string csv = await csvResp.Content.ReadAsStringAsync();
        var lines = csv.Split('\n', StringSplitOptions.RemoveEmptyEntries);
        Assert.Equal(102, lines.Length); // header + 101 frames (0..1.0 s at 10 ms)
        Assert.Equal(RunLog.CsvHeader, lines[0].TrimEnd('\r'));
        // Peak disturbance 2.0 N from the 1 ms pulse at t = 0.500 s must appear in the 0.51 s frame!
        Assert.Contains(lines, l => l.StartsWith("0.51,") && l.TrimEnd('\r').EndsWith(",2"));

        // AT.17: 17-digit parity between WPF SimulationLoop and Web LabEngine on JSON S7 scenario
        string s7Json = SimulationScenario.CreateReferenceS7().Serialize();
        Assert.True(DipLabSim.Core.SimulationScenario.TryDeserialize(s7Json, out var coreS7, out _));
        Assert.True(SimulationScenario.TryDeserialize(s7Json, out var webS7, out _));

        var wpfPlant = new DipLabSim.Physics.NonlinearEulerLagrangePlant();
        var wpfLqr = new DipLabSim.Physics.LqrController { SampleTime = 0.005 };
        using var wpfLoop = new DipLabSim.Engine.SimulationLoop(wpfPlant, new DipLabSim.Physics.Rk4Solver(), wpfLqr);
        wpfLoop.SetScenario(coreS7);
        wpfLoop.SetState(new DipLabSim.Core.PendulumState(0, 0, 0.05, -0.03, 0, 0, 0));
        for (int i = 0; i < 12_000; i++) wpfLoop.StepOnce();
        var wpfEnd = wpfLoop.PausedState;

        var webParams = new LabParameters
        {
            StepSize = 0.001,
            SampleTime = 0.005,
            OutputInterval = 0.01,
            FinalTime = 12.0,
            Controller = ControllerKind.Lqr,
            InitialTheta1 = 0.05,
            InitialTheta2 = -0.03,
            Scenario = webS7
        };
        var webEnd = new LabEngine(webParams).Run().Last();
        Assert.Equal(wpfEnd.X, webEnd.X);
        Assert.Equal(wpfEnd.Theta1, webEnd.Theta1);
        Assert.Equal(wpfEnd.Theta2, webEnd.Theta2);
        Assert.Equal(wpfEnd.Dx, webEnd.Dx);
        Assert.Equal(wpfEnd.DTheta1, webEnd.DTheta1);
        Assert.Equal(wpfEnd.DTheta2, webEnd.DTheta2);
    }

    /// <summary>
    /// DLS.P.5 drift: anchored at the first sample, the largest |Δwall − Δsim| / Δwall in percent
    /// over all samples at least <paramref name="minWindowSec"/> after the anchor.
    /// </summary>
    internal static double PaceDriftPercent(IReadOnlyList<(double wallSec, double simSec)> samples, double minWindowSec)
    {
        if (samples.Count < 2) throw new ArgumentException("Need at least two samples.");
        var (w0, s0) = samples[0];
        double worst = double.NaN;
        foreach (var (w, t) in samples)
        {
            double dw = w - w0;
            if (dw < minWindowSec) continue;
            double drift = Math.Abs(dw - (t - s0)) / dw * 100.0;
            worst = double.IsNaN(worst) ? drift : Math.Max(worst, drift);
        }
        if (double.IsNaN(worst)) throw new ArgumentException($"No sample is {minWindowSec} s after the anchor.");
        return worst;
    }

    // The P.5 check above, replayed on synthetic clocks: a constant start-up offset like the one
    // measured on the shared cloud machine (0.096-0.149 s) passes, a server running 2 % slow fails.
    [Theory]
    [InlineData(0.096, 0.149, 0.0, true)]
    [InlineData(0.0, 0.011, 0.0, true)]
    [InlineData(0.10, 0.10, 0.02, false)]
    [InlineData(0.0, 0.0, -0.015, false)]
    public void PaceCheckIgnoresStartupOffsetButCatchesDrift(double minOffset, double maxOffset, double rateError, bool passes)
    {
        var rng = new Random(7);
        var samples = new List<(double, double)>();
        for (int k = 0; k <= 375; k++) // 25 s of 66 ms batches
        {
            double sim = k * 0.066;
            double wall = sim * (1 + rateError) + minOffset + rng.NextDouble() * (maxOffset - minOffset);
            samples.Add((wall, sim));
        }
        Assert.Equal(passes, PaceDriftPercent(samples, 10.0) <= 1.0);
    }
}
