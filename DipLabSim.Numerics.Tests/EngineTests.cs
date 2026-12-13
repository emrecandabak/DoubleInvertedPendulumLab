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

    private sealed class ConstantForceController(double force) : IController
    {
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
