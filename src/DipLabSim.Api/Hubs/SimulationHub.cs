using System.Collections.Concurrent;
using System.Diagnostics;
using DipLabSim.Simulation;
using Microsoft.AspNetCore.SignalR;

namespace DipLabSim.Api.Hubs;

/// <summary>
/// The live run of one browser tab: its engine, its cancellation and its pause state.
/// </summary>
public sealed class RunSession(LabEngine engine)
{
    public LabEngine Engine { get; } = engine;
    public CancellationTokenSource Cancel { get; } = new();
    public Stopwatch Clock { get; } = Stopwatch.StartNew();
    public Stopwatch PauseClock { get; } = new(); // runs only while paused
    public volatile bool Paused;
    public volatile bool Finished;
}

public sealed class SimulationHub(IHubContext<SimulationHub> hubContext) : Hub
{
    private static readonly ConcurrentDictionary<string, RunSession> Sessions = new();

    public static int ActiveSessionCount => Sessions.Count;

    public async Task StartSimulation(LabParameters? parameters)
    {
        if (parameters is null)
        {
            await Clients.Caller.SendAsync("SimulationError", "Parameters are required.");
            return;
        }

        var problems = parameters.Problems();
        if (problems.Count > 0)
        {
            await Clients.Caller.SendAsync("SimulationError", string.Join(" ", problems));
            return;
        }

        StopSession(Context.ConnectionId);
        RunSession session;
        try
        {
            session = new RunSession(new LabEngine(parameters));
        }
        catch (Exception ex)
        {
            await Clients.Caller.SendAsync("SimulationError", ex.Message);
            return;
        }

        Sessions[Context.ConnectionId] = session;

        // The hub method returns at once. The run continues on its own task.
        var client = hubContext.Clients.Client(Context.ConnectionId);
        _ = Task.Run(() => RunLoop(session, client, parameters.OutputInterval));
    }

    public void PauseSimulation()
    {
        if (Sessions.TryGetValue(Context.ConnectionId, out var s) && !s.Paused)
        {
            s.Paused = true;
            s.PauseClock.Start();
        }
    }

    public void ResumeSimulation()
    {
        if (Sessions.TryGetValue(Context.ConnectionId, out var s) && s.Paused)
        {
            s.PauseClock.Stop();
            s.Paused = false;
        }
    }

    public void StopSimulation() => StopSession(Context.ConnectionId);

    /// <summary>Returns the current session's bounded RunLog as SI-unit CSV (DLS.F.36, AT.16) while paused or completed.</summary>
    public string ExportCsv()
    {
        if (!Sessions.TryGetValue(Context.ConnectionId, out var s))
            return string.Empty;
        if (!s.Paused && !s.Finished)
            throw new HubException("Pause or finish the run before exporting CSV.");
        return s.Engine.Log.ToCsv();
    }

    public async Task SetReference(double value)
    {
        double xlim = Sessions.TryGetValue(Context.ConnectionId, out var s) ? s.Engine.TrackHalfLength : 1.8;
        if (!double.IsFinite(value) || Math.Abs(value) > xlim)
        {
            await Clients.Caller.SendAsync("SimulationError",
                FormattableString.Invariant($"Reference must be finite and within ±{xlim:0.0##} m (the track half length x_lim)."));
            return;
        }
        s?.Engine.SetReference(value);
    }

    // DLS.F.8: a constant cart force within ±u_max.
    public async Task SetManualCartForce(double force)
    {
        double umax = Sessions.TryGetValue(Context.ConnectionId, out var s) ? s.Engine.ForceLimit : 80.0;
        if (!double.IsFinite(force) || Math.Abs(force) > umax)
        {
            await Clients.Caller.SendAsync("SimulationError",
                FormattableString.Invariant($"Manual cart force must be finite and within ±{umax:0.##} N (the actuator limit u_max)."));
            return;
        }
        s?.Engine.SetManualCartForce(force);
    }

    // DLS.F.8: a cart force pulse of amplitude up to u_max, 1 ms to 5 s.
    public async Task PulseCart(double force, double duration)
    {
        double umax = Sessions.TryGetValue(Context.ConnectionId, out var s) ? s.Engine.ForceLimit : 80.0;
        if (!double.IsFinite(force) || Math.Abs(force) > umax
            || !double.IsFinite(duration) || duration < 0.001 || duration > 5.0)
        {
            await Clients.Caller.SendAsync("SimulationError",
                FormattableString.Invariant($"Cart pulse requires force within ±{umax:0.##} N (u_max) and duration in [0.001, 5] s."));
            return;
        }
        s?.Engine.PulseCart(force, duration);
    }

    public async Task PushLink(DisturbanceTarget target, double force, double duration)
    {
        if (!Enum.IsDefined(target) || !double.IsFinite(force) || Math.Abs(force) > 30.0
            || !double.IsFinite(duration) || duration < 0.001 || duration > 5.0)
        {
            await Clients.Caller.SendAsync("SimulationError", "Link push requires a valid target, force in [-30, 30] N, and duration in [0.001, 5] s.");
            return;
        }
        if (Sessions.TryGetValue(Context.ConnectionId, out var s))
            s.Engine.PushLink(target, force, duration);
    }

    public override Task OnDisconnectedAsync(Exception? exception)
    {
        StopSession(Context.ConnectionId); // a closed tab must not leave a run behind
        return base.OnDisconnectedAsync(exception);
    }

    private static void StopSession(string connectionId)
    {
        if (Sessions.TryRemove(connectionId, out var old))
            old.Cancel.Cancel();
    }

    /// <summary>
    /// Pulls frames from the engine and keeps them in step with the wall clock. Frames are
    /// sent in batches of about 66 ms, so the browser gets some 15 messages a second.
    /// </summary>
    private static async Task RunLoop(RunSession session, IClientProxy client, double outputInterval)
    {
        const double batchMs = 66.0;
        double intervalMs = outputInterval * 1000.0;
        int batchSize = Math.Max(1, (int)Math.Round(batchMs / intervalMs));
        var batch = new List<Frame>(batchSize);
        long frameIndex = 0;
        CancellationToken cancel = session.Cancel.Token;

        // Everything inside try: this task is never awaited, so an exception thrown outside
        // it would vanish and the page would wait for frames forever.
        try
        {
            foreach (Frame frame in session.Engine.Run(cancel))
            {
                batch.Add(frame);
                frameIndex++;
                if (batch.Count < batchSize) continue;

                await client.SendAsync("FrameBatch", batch.ToArray(), cancel);
                batch.Clear();

                // Pace: frame n belongs at n intervals of wall time, not counting the pauses.
                double dueMs = frameIndex * intervalMs;
                double activeMs = session.Clock.Elapsed.TotalMilliseconds
                                - session.PauseClock.Elapsed.TotalMilliseconds;
                if (dueMs - activeMs > 1.0)
                    await Task.Delay((int)(dueMs - activeMs), cancel);

                while (session.Paused)
                    await Task.Delay(50, cancel);
            }

            if (batch.Count > 0)
                await client.SendAsync("FrameBatch", batch.ToArray(), cancel);
            session.Finished = true;
            if (!cancel.IsCancellationRequested)
                await client.SendAsync("SimulationComplete", cancel);
        }
        catch (OperationCanceledException) { session.Finished = true; }
        catch (Exception ex)
        {
            session.Finished = true;
            Console.WriteLine($"Run failed: {ex}");
            try
            {
                await client.SendAsync("SimulationError", ex.Message, CancellationToken.None);
            }
            catch
            {
                // Connection already closed.
            }
        }
    }
}
