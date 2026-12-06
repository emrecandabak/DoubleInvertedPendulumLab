using DipLabSim.Simulation;
sealed class ConstCtrl(double force) : IController
{
    public int Calls; public List<double> CallTimes = new();
    public string Name => "Constant force test double"; public string Description => "";
    public IReadOnlyList<ParameterDescriptor> GetParameterDescriptors() => [];
    public double GetParameter(string key) => 0; public void SetParameter(string key, double value) { }
    public void Initialize(IReadOnlyDictionary<string, double> p) { }
    public double ComputeControlInput(in PendulumState s, in PendulumState r, double dt) { Calls++; if (CallTimes.Count < 300) CallTimes.Add(s.Time); return force; }
    public void Reset() { } public void Dispose() { }
}
sealed class FaultCtrl(bool nan) : IController
{
    public string Name => nan ? "NaN test double" : "Throwing test double"; public string Description => "";
    public IReadOnlyList<ParameterDescriptor> GetParameterDescriptors() => [];
    public double GetParameter(string key) => 0; public void SetParameter(string key, double value) { }
    public void Initialize(IReadOnlyDictionary<string, double> p) { }
    public double ComputeControlInput(in PendulumState s, in PendulumState r, double dt)
        => s.Time >= 0.5 - 1e-9 ? (nan ? double.NaN : throw new InvalidOperationException("test double fault")) : 0.0;
    public void Reset() { } public void Dispose() { }
}
sealed class NanPlant : DoublePendulumPlant
{
    readonly NonlinearEulerLagrangePlant _inner = new();
    public override string Name => "NaN plant"; public override string Description => "";
    public override void ComputeDerivatives(in PendulumState s, double u, double f, out PendulumStateDerivative d)
    {
        _inner.ComputeDerivatives(s, u, f, out d);
        if (s.Time >= 0.5 - 1e-9) d = d with { DdTheta2 = double.NaN };
    }
}

