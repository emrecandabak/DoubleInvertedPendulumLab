using System;
using System.Windows.Media;
using DipLabSim.Core;
using DipLabSim.Engine;

namespace DipLabSim.UI.Services;

/// <summary>WPF adapter only. Physics and engine have no dependency on WPF.</summary>
public sealed class SimulationService : IDisposable
{
    private readonly SimulationLoop _engine;
    private bool _lastRunning;
    private SimulationRunState _lastRunState = SimulationRunState.Ready;
    public event Action<SimulationFrame>? FrameAvailable;
    /// <summary>Peak-preserving frame stream for telemetry plots so 1 ms pulses are never skipped between UI refreshes (DLS.I.4, AT.16).</summary>
    public event Action<SimulationFrame>? ScopeFrameAvailable;
    public event Action? StateChanged;
    public PendulumState CurrentState { get; private set; }
    public IController? Controller => _engine.Controller;
    public bool IsRunning => _engine.IsRunning;
    public SimulationRunState RunState => _engine.RunState;
    public double SampleTime => _engine.SampleTime;
    public string? Fault => _engine.Fault;
    public double SpeedMultiplier { get => _engine.SpeedMultiplier; set => _engine.SpeedMultiplier = value; }
    public double ManualForce { get => _engine.ManualForce; set => _engine.ManualForce = value; }
    public double ReferenceX { get => _engine.ReferenceX; set => _engine.ReferenceX = value; }

    public SimulationService(IPlant plant, IOdeSolver solver, IController? controller = null)
    {
        _engine = new SimulationLoop(plant, solver, controller);
        CompositionTarget.Rendering += OnRendering;
    }
    public void Configure(IPlant plant, IOdeSolver solver, double step) =>
        Configure(plant, solver, _engine.Controller, step, _engine.SampleTime, _engine.ControllerPlantParameters);

    public void Configure(IPlant plant, IOdeSolver solver, IController? controller, double step) =>
        Configure(plant, solver, controller, step, _engine.SampleTime, _engine.ControllerPlantParameters);

    public void Configure(
        IPlant plant,
        IOdeSolver solver,
        IController? controller,
        double step,
        double sampleTime,
        IReadOnlyDictionary<string, double>? controllerPlantParameters = null)
    {
        Pause();
        _engine.Configure(plant, solver, controller, step, sampleTime, controllerPlantParameters);
        Drain();
        Notify();
    }
    public void SetControllerPlantParameters(IReadOnlyDictionary<string, double>? parameters)
    {
        if (IsRunning) return;
        _engine.SetControllerPlantParameters(parameters);
    }
    public void StepOnce()
    {
        if (IsRunning) return;
        _engine.StepOnce();
        Drain();
        Notify();
    }
    public void Start() { _engine.Start(); Notify(); }
    public void Pause() { _engine.Pause(); Drain(); Notify(); }
    public void SetManualState(double x, double theta1, double theta2)
    {
        if (IsRunning) return;
        _engine.SetState(new(CurrentState.Time, x, theta1, theta2, 0, 0, 0));
        Drain();
        Notify();
    }
    /// <summary>While paused, puts a cart that lies outside a shortened track (±x_lim) at its end.</summary>
    public void KeepCartOnTrack(double xlim)
    {
        if (IsRunning || Math.Abs(CurrentState.X) <= xlim) return;
        _engine.SetState(CurrentState with { X = Math.Clamp(CurrentState.X, -xlim, xlim), Dx = 0 });
        Drain();
        Notify();
    }
    public void Reset(PendulumState initial)
    {
        Pause();
        _engine.SetState(initial with { Time = 0 });
        Drain();
        Notify();
    }
    public void Push(DisturbanceTarget target, double force, double seconds) => _engine.Push(target, force, seconds);
    public void PulseCart(double force, double seconds) => _engine.PulseCart(force, seconds);
    public void SetScenario(SimulationScenario? scenario) => _engine.SetScenario(scenario);
    public string ExportLogCsv() => _engine.Log.ToCsv();
    public int LoggedSampleCount => IsRunning ? 0 : _engine.Log.Count;
    private void OnRendering(object? sender, EventArgs e)
    {
        Drain();
        if (_lastRunning != IsRunning || _lastRunState != RunState) Notify();
    }
    private void Drain()
    {
        bool found = false;
        SimulationFrame latest = default;
        SimulationFrame peakDist = default;
        SimulationFrame peakCtrl = default;
        double maxAbsDist = -1;
        double maxAbsCtrl = -1;
        while (_engine.Frames.TryRead(out var frame))
        {
            latest = frame;
            found = true;
            double ad = Math.Abs(frame.DisturbanceForce);
            if (ad > maxAbsDist) { maxAbsDist = ad; peakDist = frame; }
            double ac = Math.Abs(frame.ControlForceU);
            if (ac > maxAbsCtrl) { maxAbsCtrl = ac; peakCtrl = frame; }
        }
        if (!found) return;
        CurrentState = latest.State;
        if (ScopeFrameAvailable is not null)
            EmitPeakPreserving(peakDist, peakCtrl, latest);
        FrameAvailable?.Invoke(latest);
    }
    private void EmitPeakPreserving(in SimulationFrame peakDist, in SimulationFrame peakCtrl, in SimulationFrame latest)
    {
        bool hasDist = Math.Abs(peakDist.DisturbanceForce) > 0 && peakDist.State.Time < latest.State.Time;
        bool hasCtrl = peakCtrl.State.Time < latest.State.Time
                       && (!hasDist || peakCtrl.State.Time != peakDist.State.Time)
                       && Math.Abs(peakCtrl.ControlForceU - latest.ControlForceU) > 1e-6;
        if (hasDist && hasCtrl)
        {
            if (peakDist.State.Time <= peakCtrl.State.Time)
            {
                ScopeFrameAvailable?.Invoke(peakDist);
                ScopeFrameAvailable?.Invoke(peakCtrl);
            }
            else
            {
                ScopeFrameAvailable?.Invoke(peakCtrl);
                ScopeFrameAvailable?.Invoke(peakDist);
            }
        }
        else if (hasDist) ScopeFrameAvailable?.Invoke(peakDist);
        else if (hasCtrl) ScopeFrameAvailable?.Invoke(peakCtrl);
        ScopeFrameAvailable?.Invoke(latest);
    }
    private void Notify() { _lastRunning = IsRunning; _lastRunState = RunState; StateChanged?.Invoke(); }
    public void Dispose()
    {
        CompositionTarget.Rendering -= OnRendering;
        _engine.Dispose();
    }
}
