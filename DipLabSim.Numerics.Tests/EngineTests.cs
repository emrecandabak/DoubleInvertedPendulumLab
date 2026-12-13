using DipLabSim.Core;
using DipLabSim.Engine;
using DipLabSim.Physics;
using Xunit;

namespace DipLabSim.Numerics.Tests;

public class EngineTests
{
    [Theory]
    [InlineData(DisturbanceTarget.LowerLinkTip)]
    [InlineData(DisturbanceTarget.UpperLinkTip)]
    public void PulseUsesSelectedTargetAndExpiresAtFixedStepBoundary(DisturbanceTarget target)
    {
        var p = new NonlinearEulerLagrangePlant();
        using var loop = new SimulationLoop(p, new Rk4Solver());
        loop.Push(target, 2, 0.0025); // rounds to 3 x 1ms
        for (int i = 0; i < 5; i++)
        {
            loop.StepOnce();
            Assert.True(loop.Frames.TryRead(out var frame));
            Assert.Equal(i < 3 ? 2 : 0, frame.DisturbanceForce);
            Assert.Equal(target, frame.DisturbanceTarget);
        }
        Assert.Equal(target, p.DisturbanceTarget);
        Assert.InRange(Math.Abs(loop.PausedState.Time - 0.005), 0, 1e-12);
        Assert.True(Math.Abs(loop.PausedState.Theta1) > 0);
    }
    [Fact]
    public void CartPulseExpiresAtFixedStepBoundary()
    {
        var p = new NonlinearEulerLagrangePlant();
        using var loop = new SimulationLoop(p, new Rk4Solver());
        loop.PulseCart(4.5, 0.0025); // rounds to 3 x 1ms
        for (int i = 0; i < 5; i++)
        {
            loop.StepOnce();
            Assert.True(loop.Frames.TryRead(out var frame));
            Assert.Equal(i < 3 ? 4.5 : 0, frame.ControlForceU);
        }
        Assert.True(Math.Abs(loop.PausedState.X) > 0);
    }
    [Fact]
    public void CartBoundaryEnforcesLimitAndZerosInwardVelocity()
    {
        var p = new NonlinearEulerLagrangePlant();
        using var loop = new SimulationLoop(p, new Rk4Solver());
        loop.SetState(PendulumState.Zero with { X = 1.799, Dx = 2.0 });
        loop.ManualForce = 30;
        loop.StepOnce();
        Assert.Equal(1.8, loop.PausedState.X, 4);
        Assert.Equal(0, loop.PausedState.Dx, 4);

        for (int i = 0; i < 200; i++)
        {
            loop.StepOnce();
            Assert.True(loop.PausedState.X <= 1.8 + 1e-9);
            Assert.True(loop.PausedState.X >= -1.8 - 1e-9);
        }

        loop.ManualForce = -30;
        loop.StepOnce();
        Assert.True(loop.PausedState.X < 1.8);
        Assert.True(loop.PausedState.Dx < 0);
    }
    [Fact]
    public void ResetClearsQueuedPulseAndCartForce()
    {
        using var loop = new SimulationLoop(new NonlinearEulerLagrangePlant(), new Rk4Solver());
        loop.ManualForce = 3;
        loop.Push(DisturbanceTarget.UpperLinkTip, 5, 1);
        loop.PulseCart(4, 1);
        loop.SetState(PendulumState.Zero);
        while (loop.Frames.TryRead(out _)) { }
        loop.StepOnce();
        Assert.True(loop.Frames.TryRead(out var frame));
        Assert.Equal(0, frame.ControlForceU);
        Assert.Equal(0, frame.DisturbanceForce);
        Assert.Equal(PendulumState.Zero with { Time = 0.001 }, frame.State);
    }
    [Fact]
    public void ChangingSpeedDoesNotChangeNumericalStep()
    {
        using var loop = new SimulationLoop(new NonlinearEulerLagrangePlant(), new Rk4Solver());
        loop.SpeedMultiplier = 2;
        loop.StepOnce();
        Assert.Equal(0.001, loop.PausedState.Time);
    }
    [Fact]
    public void WorkerPausesWithoutFurtherWritesAndCanResume()
    {
        using var loop = new SimulationLoop(new NonlinearEulerLagrangePlant(), new Rk4Solver());
        loop.SetState(PendulumState.Zero with { Theta1 = 0.05 });
        while (loop.Frames.TryRead(out _)) { }
        loop.Start();
        Assert.True(SpinWait.SpinUntil(() => loop.Frames.TryPeek(out _), 3000));
        Assert.Throws<InvalidOperationException>(() => loop.SetState(PendulumState.Zero));
        loop.Pause();
        var paused = loop.PausedState;
        Assert.True(paused.Time > 0);
        Assert.Null(loop.Fault);
        while (loop.Frames.TryRead(out _)) { }
        loop.Start();
        Assert.True(SpinWait.SpinUntil(() => loop.Frames.TryPeek(out _), 3000));
        loop.Pause();
        Assert.True(loop.PausedState.Time > paused.Time);
    }

    // DLS.IT.18 / F.18: a non-finite state stops the run at that step, names the time and the
    // variable, and a new run can be started after a reset.
    [Fact]
    public void NonFiniteStateStopsWithTimeAndVariableAndRunCanRestart()
    {
        using var loop = new SimulationLoop(new NanFromHalfSecondPlant(), new Rk4Solver());
        loop.SetState(PendulumState.Zero);
        var ex = Assert.Throws<ArithmeticException>(() => { for (int i = 0; i < 1000; i++) loop.StepOnce(); });
        Assert.Contains("t = 0.500 s", ex.Message);
        Assert.Contains("dtheta2/dt", ex.Message);
        Assert.Contains("not a number", ex.Message);
        Assert.Equal(0.499, loop.PausedState.Time, 9); // the faulty step is not kept

        loop.Configure(new NonlinearEulerLagrangePlant(), new Rk4Solver(), 0.001);
        loop.SetState(PendulumState.Zero with { Theta1 = 0.01 });
        for (int i = 0; i < 10; i++) loop.StepOnce();
        Assert.Equal(0.010, loop.PausedState.Time, 9);
    }

    [Fact]
    public void NumericalFaultDuringLiveRunIsReportedAsFault()
    {
        using var loop = new SimulationLoop(new NanFromHalfSecondPlant(), new Rk4Solver());
        loop.SetState(PendulumState.Zero);
        loop.Start();
        Assert.True(SpinWait.SpinUntil(() => loop.Fault is not null, 5000));
        Assert.Contains("t = 0.500 s", loop.Fault);
        Assert.Contains("dtheta2/dt", loop.Fault);
        Assert.False(loop.IsRunning);
    }

    [Fact]
    public void NumericalFaultMessageUsesDecimalPointInAnyCulture()
    {
        var saved = System.Globalization.CultureInfo.CurrentCulture;
        try
        {
            System.Globalization.CultureInfo.CurrentCulture = new System.Globalization.CultureInfo("tr-TR");
            using var loop = new SimulationLoop(new NanFromHalfSecondPlant(), new Rk4Solver());
            loop.SetState(PendulumState.Zero);
            var ex = Assert.Throws<ArithmeticException>(() => { for (int i = 0; i < 1000; i++) loop.StepOnce(); });
            Assert.Contains("t = 0.500 s", ex.Message);
        }
        finally { System.Globalization.CultureInfo.CurrentCulture = saved; }
    }

    // DLS.IT.22 / P.9: a 30 min run completes; the run log stays bounded and evenly spaced.
    [Fact]
    public void ThirtyMinuteRunCompletesWithBoundedEvenlySpacedLog()
    {
        using var loop = new SimulationLoop(new NonlinearEulerLagrangePlant(), new Rk4Solver(), new LqrController());
        loop.SetState(PendulumState.Zero with { Theta1 = 0.05, Theta2 = 0.05 });
        GC.Collect();
        long before = GC.GetTotalMemory(true);
        for (int i = 0; i < 1_800_000; i++) loop.StepOnce(); // 1800 s at 1 ms
        long retained = GC.GetTotalMemory(true) - before;

        Assert.Equal(1800.0, loop.PausedState.Time, 6);
        var log = loop.Log;
        Assert.True(log.Count <= log.Capacity && log.Capacity <= 1_000_000);
        Assert.Equal(1_800_001, log.Offered);
        Assert.Equal(4, log.Stride); // 1 800 001 samples into 500 000: thinned twice
        double spacing = log[1].Time - log[0].Time;
        Assert.Equal(0.004, spacing, 9);
        for (int k = 1; k < log.Count; k++) Assert.Equal(spacing, log[k].Time - log[k - 1].Time, 9);
        Assert.Equal(0.0, log[0].Time);
        Assert.True(1800.0 - log[log.Count - 1].Time < spacing + 1e-9);
        Assert.True(retained < log.Capacity * 72L + 8 * 1024 * 1024, $"retained {retained} bytes");
    }

    [Theory]
    [InlineData(10, 7)]
    [InlineData(10, 10)]
    [InlineData(10, 11)]
    [InlineData(10, 1000)]
    [InlineData(64, 12_345)]
    public void RunLogKeepsEvenlySpacedSamplesWithinCapacity(int capacity, int offered)
    {
        var log = new RunLog(capacity);
        for (int i = 0; i < offered; i++) log.Add(new RunLogSample(i, 0, 0, 0, 0, 0, 0, 0, 0));
        Assert.InRange(log.Count, 1, capacity);
        Assert.Equal(offered, log.Offered);
        for (int k = 0; k < log.Count; k++) Assert.Equal(k * log.Stride, log[k].Time);
        // The last kept sample is within one stride of the last offered sample.
        Assert.True(offered - 1 - log[log.Count - 1].Time < log.Stride);
        log.Clear();
        Assert.Equal(0, log.Count);
        Assert.Equal(1, log.Stride);
    }

    [Fact]
    public void ResetStartsANewLog()
    {
        using var loop = new SimulationLoop(new NonlinearEulerLagrangePlant(), new Rk4Solver());
        loop.SetState(PendulumState.Zero);
        for (int i = 0; i < 100; i++) loop.StepOnce();
        Assert.Equal(101, loop.Log.Count);
        loop.SetState(PendulumState.Zero with { Theta1 = 0.1 });
        Assert.Equal(1, loop.Log.Count);
        Assert.Equal(0.1, loop.Log[0].Theta1);
    }

    // DLS.F.6 / F.7 / IT.9: the track half length and the actuator limit are plant parameters.
    [Fact]
    public void TrackHalfLengthAndForceLimitComeFromThePlant()
    {
        var plant = new NonlinearEulerLagrangePlant();
        Assert.Equal(1.8, plant.GetParameter("xlim"));
        Assert.Equal(80.0, plant.GetParameter("umax"));
        using var loop = new SimulationLoop(plant, new Rk4Solver(), new ConstantForceController(100));
        loop.SetState(PendulumState.Zero);
        loop.StepOnce();
        Assert.True(loop.Frames.TryRead(out _)); // the t = 0 frame from SetState
        Assert.True(loop.Frames.TryRead(out var frame));
        Assert.Equal(80.0, frame.ControlForceU); // a 100 N request is clipped to u_max

        plant.SetParameter("umax", 30);
        plant.SetParameter("xlim", 1.0);
        loop.SetState(PendulumState.Zero);
        while (loop.Frames.TryRead(out _)) { }
        loop.StepOnce();
        Assert.True(loop.Frames.TryRead(out frame));
        Assert.Equal(30.0, frame.ControlForceU);
        double maxX = 0;
        for (int i = 0; i < 3000; i++) { loop.StepOnce(); maxX = Math.Max(maxX, loop.PausedState.X); }
        Assert.Equal(1.0, maxX, 12); // the cart reaches the new x_lim and never passes it
        Assert.Equal(1.0, loop.TrackHalfLength);
        Assert.Equal(30.0, loop.ForceLimit);
    }

    // DLS.IT.10 / F.26 / F.19: controller runs at Ts (default 5 ms) with ZOH and rejects non-multiple Ts.
    [Fact]
    public void ControllerSamplesAtSampleTimeWithZeroOrderHoldAndRejectsInvalidSampleTime()
    {
        var plant = new NonlinearEulerLagrangePlant();
        var counter = new CountingController();
        using var loop = new SimulationLoop(plant, new Rk4Solver(), counter);
        Assert.Equal(0.005, loop.SampleTime);
        loop.SetState(PendulumState.Zero);
        while (loop.Frames.TryRead(out _)) { }

        for (int i = 0; i < 1000; i++)
        {
            loop.StepOnce();
            Assert.True(loop.Frames.TryRead(out var f));
            // Held value changes only on sample ticks (0, 5, 10, ...)
            double expected = (i / 5 + 1) * 0.01;
            Assert.Equal(expected, f.ControlForceU, 12);
        }
        Assert.Equal(200, counter.Calls);
        Assert.Equal(0.005, counter.LastDt);

        Assert.Throws<ArgumentException>(() => loop.Configure(plant, new Rk4Solver(), counter, 0.001, 0.0045));
        Assert.Throws<ArgumentOutOfRangeException>(() => loop.Configure(plant, new Rk4Solver(), counter, 0.001, 0.0005));
        Assert.Throws<ArgumentOutOfRangeException>(() => loop.Configure(plant, new Rk4Solver(), counter, 0.001, 0.06));

        counter.Reset();
        loop.Configure(plant, new Rk4Solver(), counter, 0.001, 0.01);
        loop.SetState(PendulumState.Zero);
        for (int i = 0; i < 1000; i++) loop.StepOnce();
        Assert.Equal(100, counter.Calls);
        Assert.Equal(0.01, counter.LastDt);
    }

    // DLS.IT.13 / AT.9 / F.11: LQR is designed at Ts = 5 ms ZOH and supports a separate controller plant model.
    [Fact]
    public void LqrDesignMatches5msZohReferenceAndStabilizesImperfectPlantModel()
    {
        var plant = new NonlinearEulerLagrangePlant();
        var lqr = new LqrController { SampleTime = 0.005 };
        lqr.SetParameter("Qx", 10); lqr.SetParameter("QTheta1", 100); lqr.SetParameter("QTheta2", 100);
        lqr.SetParameter("QDx", 1); lqr.SetParameter("QDTheta1", 1); lqr.SetParameter("QDTheta2", 1);
        lqr.SetParameter("R", 0.1); lqr.SetParameter("MaxForce", 80);

        var nominal = plant.GetParameterDescriptors().ToDictionary(d => d.Key, d => plant.GetParameter(d.Key));
        lqr.Initialize(nominal);
        double[] expected = [9.1894, -278.36, 371.96, 15.308, -4.7354, 56.036];
        var gains = lqr.Gains;
        for (int i = 0; i < 6; i++)
            Assert.True(Math.Abs(gains[i] / expected[i] - 1.0) <= 0.005, $"K[{i}]={gains[i]} exp={expected[i]}");

        // Model mismatch (AT.9): true plant has m2 = 0.9 kg, controller designed on nominal m2 = 0.75 kg
        plant.SetParameter("m2", 0.9);
        using var loop = new SimulationLoop(plant, new Rk4Solver(), lqr);
        loop.Configure(plant, new Rk4Solver(), lqr, 0.001, 0.005, nominal);
        loop.SetState(new PendulumState(0, 0, 5.0 * Math.PI / 180.0, 5.0 * Math.PI / 180.0, 0, 0, 0));
        for (int i = 0; i < 6000; i++)
        {
            loop.StepOnce();
            Assert.NotEqual(SimulationRunState.LinksLost, loop.RunState);
        }
        Assert.InRange(Math.Abs(loop.PausedState.Theta1), 0, 0.5 * Math.PI / 180.0);
        Assert.InRange(Math.Abs(loop.PausedState.Theta2), 0, 0.5 * Math.PI / 180.0);
    }

    // DLS.IT.16 / F.28 / F.31: throwing or NaN controller enters StoppedOnFault naming controller, time, and cause.
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ControllerFaultEntersStoppedOnFaultWithControllerNameTimeAndCause(bool returnNaN)
    {
        var ctrl = new FaultingController(returnNaN);
        using var loop = new SimulationLoop(new NonlinearEulerLagrangePlant(), new Rk4Solver(), ctrl);
        loop.SetState(PendulumState.Zero);
        Exception ex = returnNaN
            ? Assert.Throws<ArithmeticException>(() => { for (int i = 0; i < 1000; i++) loop.StepOnce(); })
            : Assert.Throws<InvalidOperationException>(() => { for (int i = 0; i < 1000; i++) loop.StepOnce(); });

        Assert.Equal(SimulationRunState.StoppedOnFault, loop.RunState);
        Assert.NotNull(loop.Fault);
        Assert.Contains(ctrl.Name, loop.Fault);
        Assert.Contains("t = 0.500 s", loop.Fault);
        Assert.Contains(returnNaN ? "NaN" : "boom", loop.Fault);
        Assert.Equal(0.5, loop.PausedState.Time, 9);
        Assert.Throws<InvalidOperationException>(() => loop.StepOnce());

        // Reset restores Ready state
        loop.SetState(PendulumState.Zero);
        Assert.Equal(SimulationRunState.Ready, loop.RunState);
        Assert.Null(loop.Fault);
    }

    // DLS.IT.17 / AT.8 / F.31 / F.32: run supervisor latches LinksLost at |theta| > 30 deg and cuts cart force to 0.
    [Fact]
    public void RunSupervisorLatchesLinksLostAndZeroesCartForce()
    {
        var plant = new NonlinearEulerLagrangePlant();
        var lqr = new LqrController { SampleTime = 0.005 };
        lqr.SetParameter("Qx", 10); lqr.SetParameter("QTheta1", 100); lqr.SetParameter("QTheta2", 100);
        lqr.SetParameter("QDx", 1); lqr.SetParameter("QDTheta1", 1); lqr.SetParameter("QDTheta2", 1);
        lqr.SetParameter("R", 0.1); lqr.SetParameter("MaxForce", 80);

        using var loop = new SimulationLoop(plant, new Rk4Solver(), lqr);
        loop.SetState(PendulumState.Zero);
        while (loop.Frames.TryRead(out _)) { }

        double lostTime = -1;
        double maxUAfterLost = 0;
        int stepsAfterLost = 0;
        for (int i = 0; i < 3000; i++)
        {
            if (i == 1000) loop.Push(DisturbanceTarget.UpperLinkTip, 3.0, 0.1);
            loop.StepOnce();
            Assert.True(loop.Frames.TryRead(out var f));
            if (lostTime < 0 && f.RunState == SimulationRunState.LinksLost)
            {
                lostTime = f.State.Time;
            }
            else if (lostTime >= 0)
            {
                Assert.Equal(SimulationRunState.LinksLost, f.RunState);
                maxUAfterLost = Math.Max(maxUAfterLost, Math.Abs(f.ControlForceU));
                stepsAfterLost++;
            }
        }

        Assert.InRange(lostTime, 1.0, 2.0);
        Assert.True(stepsAfterLost > 500);
        Assert.Equal(0.0, maxUAfterLost);
        Assert.Equal(SimulationRunState.LinksLost, loop.RunState);
    }

    // DLS.F.10 / IT.2 / DM.5: open-loop upright poles match reference and update with parameters (including damping).
    [Fact]
    public void OpenLoopPolesMatchReferenceAndFormatInvariantly()
    {
        var plant = new NonlinearEulerLagrangePlant();
        var poles = OpenLoopAnalysis.ComputePoles(plant);
        Assert.Equal(6, poles.Length);
        Assert.Equal(10.3880, poles[0].Real, 3);
        Assert.Equal(4.1009, poles[1].Real, 3);
        Assert.Equal(0.0, poles[2].Magnitude, 6);
        Assert.Equal(0.0, poles[3].Magnitude, 6);
        Assert.Equal(-4.1009, poles[4].Real, 3);
        Assert.Equal(-10.3880, poles[5].Real, 3);

        plant.SetParameter("L2", 0.6);
        plant.SetParameter("l2", 0.3);
        var polesL2 = OpenLoopAnalysis.ComputePoles(plant);
        Assert.Equal(9.5981, polesL2[0].Real, 3);
        Assert.Equal(4.2447, polesL2[1].Real, 3);

        // Non-zero viscous damping shifts poles cleanly (one zero pole remains for cyclic x)
        plant.SetParameter("b", 0.5);
        plant.SetParameter("c1", 0.05);
        plant.SetParameter("c2", 0.05);
        var damped = OpenLoopAnalysis.ComputePoles(plant);
        Assert.Equal(6, damped.Length);
        Assert.Contains(damped, p => p.Magnitude < 1e-6);

        var saved = System.Globalization.CultureInfo.CurrentCulture;
        try
        {
            System.Globalization.CultureInfo.CurrentCulture = new System.Globalization.CultureInfo("tr-TR");
            string summary = OpenLoopAnalysis.FormatPoles(poles);
            Assert.Contains("+10.388", summary);
            Assert.DoesNotContain("10,388", summary);
        }
        finally { System.Globalization.CultureInfo.CurrentCulture = saved; }
    }

    // DLS.F.36 / I.11 / AT.16: RunLog exports SI-unit CSV with decimal points under any culture.
    [Fact]
    public void RunLogExportsSiCsvWithDecimalPointUnderTurkishCulture()
    {
        var saved = System.Globalization.CultureInfo.CurrentCulture;
        try
        {
            System.Globalization.CultureInfo.CurrentCulture = new System.Globalization.CultureInfo("tr-TR");
            using var loop = new SimulationLoop(new NonlinearEulerLagrangePlant(), new Rk4Solver(), new LqrController());
            loop.SetState(PendulumState.Zero with { Theta1 = 0.05 });
            for (int i = 0; i < 10; i++) loop.StepOnce();
            string csv = loop.Log.ToCsv();
            var lines = csv.Split('\n', StringSplitOptions.RemoveEmptyEntries);
            Assert.Equal(12, lines.Length); // header + 11 samples (t=0..0.010)
            Assert.Equal(RunLog.CsvHeader, lines[0].TrimEnd('\r'));
            Assert.Contains("0.001,", lines[2]);
            Assert.Contains("0.05,", lines[1]);
        }
        finally { System.Globalization.CultureInfo.CurrentCulture = saved; }
    }

    // DLS.F.37 / F.9 / F.17 / AT.17: JSON scenario validates, fires events at exact steps, and is deterministic.
    [Fact]
    public void JsonScenarioRunsDeterministicallyAndRejectsInvalidInput()
    {
        var s7 = SimulationScenario.CreateReferenceS7();
        string json = s7.Serialize();
        Assert.True(SimulationScenario.TryDeserialize(json, out var parsed, out var problems));
        Assert.Empty(problems);
        Assert.NotNull(parsed);
        Assert.Equal(4, parsed!.Events.Count);

        Assert.False(SimulationScenario.TryDeserialize("{not json", out _, out _));
        Assert.False(SimulationScenario.TryDeserialize(json.Replace("\"formatVersion\": 1", "\"formatVersion\": 99"), out _, out var vErr));
        Assert.Contains(vErr, e => e.Contains("formatVersion"));

        (PendulumState end, double maxDistAt9) RunOnce()
        {
            var lqr = new LqrController { SampleTime = 0.005 };
            using var loop = new SimulationLoop(new NonlinearEulerLagrangePlant(), new Rk4Solver(), lqr);
            loop.SetScenario(parsed);
            loop.SetState(PendulumState.Zero);
            while (loop.Frames.TryRead(out _)) { }
            double peak9 = 0;
            for (int i = 0; i < 12000; i++)
            {
                loop.StepOnce();
                if (loop.Frames.TryRead(out var f) && f.State.Time >= 9.0 && f.State.Time <= 9.002)
                    peak9 = Math.Max(peak9, Math.Abs(f.DisturbanceForce));
            }
            return (loop.PausedState, peak9);
        }

        var runA = RunOnce();
        var runB = RunOnce();
        Assert.Equal(runA.end, runB.end);
        Assert.Equal(1.0, runA.maxDistAt9);
    }

    private sealed class ConstantForceController(double force) : IRunSupervisedController
    {
        public bool EnableLinksLostSupervisor => false;
        public string Name => "Constant force";
        public string Description => "";
        public IReadOnlyList<ParameterDescriptor> GetParameterDescriptors() => [];
        public double GetParameter(string key) => throw new ArgumentException(key);
        public void SetParameter(string key, double value) => throw new ArgumentException(key);
        public void Initialize(IReadOnlyDictionary<string, double> plantParameters) { }
        public double ComputeControlInput(in PendulumState state, in PendulumState reference, double dt) => force;
        public void Reset() { }
        public void Dispose() { }
    }

    private sealed class CountingController : IRunSupervisedController
    {
        public bool EnableLinksLostSupervisor => false;
        public int Calls { get; private set; }
        public double LastDt { get; private set; }
        public string Name => "Counting double";
        public string Description => "";
        public IReadOnlyList<ParameterDescriptor> GetParameterDescriptors() => [];
        public double GetParameter(string key) => throw new ArgumentException(key);
        public void SetParameter(string key, double value) => throw new ArgumentException(key);
        public void Initialize(IReadOnlyDictionary<string, double> plantParameters) { }
        public double ComputeControlInput(in PendulumState state, in PendulumState reference, double dt)
        {
            Calls++;
            LastDt = dt;
            return Calls * 0.01;
        }
        public void Reset() { Calls = 0; LastDt = 0; }
        public void Dispose() { }
    }

    private sealed class FaultingController(bool returnNaN) : IController
    {
        public string Name => returnNaN ? "NaN double" : "Throwing double";
        public string Description => "";
        public IReadOnlyList<ParameterDescriptor> GetParameterDescriptors() => [];
        public double GetParameter(string key) => throw new ArgumentException(key);
        public void SetParameter(string key, double value) => throw new ArgumentException(key);
        public void Initialize(IReadOnlyDictionary<string, double> plantParameters) { }
        public double ComputeControlInput(in PendulumState state, in PendulumState reference, double dt)
            => state.Time >= 0.5 - 1e-9 ? (returnNaN ? double.NaN : throw new InvalidOperationException("boom")) : 0.0;
        public void Reset() { }
        public void Dispose() { }
    }

    private sealed class NanFromHalfSecondPlant : DoublePendulumPlant
    {
        private readonly NonlinearEulerLagrangePlant _inner = new();
        public override string Name => "NaN test double";
        public override string Description => "Upper-link acceleration becomes NaN from 0.5 s.";
        public override void ComputeDerivatives(in PendulumState s, double u, double force, out PendulumStateDerivative d)
        {
            _inner.ComputeDerivatives(s, u, force, out d);
            if (s.Time >= 0.5 - 1e-9) d = d with { DdTheta2 = double.NaN };
        }
    }
}
