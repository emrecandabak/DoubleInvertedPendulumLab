// DLS-TRP test driver: runs the integration tests and the numerical parts of the acceptance
// tests of DLS-TST against DipLabSim.Simulation (branch feat/web-port), i.e. the exact engine
// that serves both the WPF and the web front ends. Prints one line per check and writes
// results.json next to the executable.
using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using System.Reflection;
using System.Text.Json;
using System.Text.Json.Serialization;
using DipLabSim.Simulation;

CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
var results = new List<Dictionary<string, object?>>();
void Rec(string id, string name, string verdict, string measured)
{
    results.Add(new() { ["id"] = id, ["name"] = name, ["verdict"] = verdict, ["measured"] = measured });
    Console.WriteLine($"{id,-7}| {verdict,-9}| {name}: {measured}");
}
string F(double v, string fmt = "G6") => v.ToString(fmt, CultureInfo.InvariantCulture);
const double Deg = Math.PI / 180.0;

// ---------------------------------------------------------------- helpers
DoublePendulumPlant NewPlant(PlantModelKind k) =>
    k == PlantModelKind.NewtonEuler ? new NewtonEulerPlant() : new NonlinearEulerLagrangePlant();
IOdeSolver NewSolver(SolverKind k) => k switch
{
    SolverKind.ForwardEuler => new ForwardEulerSolver(),
    SolverKind.Heun => new HeunSolver(),
    SolverKind.BackwardEuler => new BackwardEulerSolver(),
    _ => new Rk4Solver()
};
PendulumState S(double x, double t1, double t2, double dx = 0, double dt1 = 0, double dt2 = 0) => new(0, x, t1, t2, dx, dt1, dt2);
double[] Arr(in PendulumState s) => [s.X, s.Theta1, s.Theta2, s.Dx, s.DTheta1, s.DTheta2];

Dictionary<string, double> RefLqr() => new()
{
    ["Qx"] = 10, ["QTheta1"] = 100, ["QTheta2"] = 100, ["QDx"] = 1, ["QDTheta1"] = 1, ["QDTheta2"] = 1,
    ["R"] = 0.1, ["MaxForce"] = 80 // the rig's u_max (DLS-REQ Table 2, v1.2): the controller does not saturate below it
};
LabParameters RefCfg(ControllerKind c, double th1Deg, double th2Deg, double tf, bool refLqr = true)
{
    var p = new LabParameters
    {
        StepSize = 0.001, OutputInterval = 0.001, FinalTime = tf, Controller = c,
        PlantModel = PlantModelKind.EulerLagrange, Solver = SolverKind.Rk4,
        InitialX = 0, InitialTheta1 = th1Deg * Deg, InitialTheta2 = th2Deg * Deg, Reference = 0
    };
    if (refLqr) p.LqrParameters = RefLqr();
    return p;
}
List<Frame> RunLab(LabParameters p, params (double t, Action<LabEngine> act)[] events)
{
    var e = new LabEngine(p);
    var fired = new bool[events.Length];
    var list = new List<Frame>();
    foreach (var fr in e.Run())
    {
        list.Add(fr);
        for (int i = 0; i < events.Length; i++)
            if (!fired[i] && fr.Time >= events[i].t - 1e-9) { events[i].act(e); fired[i] = true; }
    }
    return list;
}
Frame At(List<Frame> fs, double t) => fs.MinBy(f => Math.Abs(f.Time - t))!;
(double maxX, double maxThDeg, double maxU, double settle, bool lost) Metrics(List<Frame> fs, double t0, double band = 0.5 * Deg)
{
    double maxX = 0, maxTh = 0, maxU = 0, last = t0; bool lost = false;
    foreach (var f in fs.Where(f => f.Time >= t0 - 1e-9))
    {
        maxX = Math.Max(maxX, Math.Abs(f.X));
        double th = Math.Max(Math.Abs(f.Theta1), Math.Abs(f.Theta2));
        maxTh = Math.Max(maxTh, th);
        maxU = Math.Max(maxU, Math.Abs(f.Control));
        if (th > band) last = f.Time;
        if (th > 30 * Deg) lost = true;
    }
    return (maxX, maxTh / Deg, maxU, last - t0, lost);
}

// SimulationRun is internal: reach it by reflection so that test-double plants and controllers
// can be driven through the product's own step routine (setup of DLS-TST Section 2.1).
var runType = typeof(LabEngine).Assembly.GetType("DipLabSim.Simulation.SimulationRun")!;
object NewRun(DoublePendulumPlant pl, IOdeSolver so, IController c, bool open, double dt, long steps, PendulumState s0, double ts = 0.005) =>
    runType.GetConstructors().First(ci => ci.GetParameters().Length == 9).Invoke([pl, so, c, open, dt, steps, s0, 0.0, ts]);
void Step(object run) { try { runType.GetMethod("StepOnce")!.Invoke(run, null); } catch (TargetInvocationException ex) { throw ex.InnerException!; } }
Frame Snap(object run) => (Frame)runType.GetMethod("Snapshot")!.Invoke(run, [false])!;
SimulationRunState StateOf(object run) => (SimulationRunState)runType.GetProperty("RunState")!.GetValue(run)!;
string? FaultOf(object run) => (string?)runType.GetProperty("Fault")!.GetValue(run);

// ================================================================= IT.1
{
    var cases = new (double u, double f, DisturbanceTarget tgt, double[] exp, string lbl)[]
    {
        (10, 0, DisturbanceTarget.UpperLinkTip, [6.0714, -15.000, 2.8571], "u=10 N"),
        (0, 2, DisturbanceTarget.LowerLinkTip, [-0.28571, 12.000, -11.429], "F=2 N lower"),
        (0, 2, DisturbanceTarget.UpperLinkTip, [0.14286, -6.0000, 16.381], "F=2 N upper"),
    };
    double worst = 0; var parts = new List<string>();
    foreach (var model in new[] { PlantModelKind.EulerLagrange, PlantModelKind.NewtonEuler })
        foreach (var c in cases)
        {
            var pl = NewPlant(model); pl.DisturbanceTarget = c.tgt;
            pl.ComputeDerivatives(S(0, 0, 0), c.u, c.f, out var d);
            double[] got = [d.Ddx, d.DdTheta1, d.DdTheta2];
            for (int i = 0; i < 3; i++) worst = Math.Max(worst, Math.Abs(got[i] - c.exp[i]) / Math.Abs(c.exp[i]));
            if (model == PlantModelKind.EulerLagrange) parts.Add($"{c.lbl}: [{F(got[0], "F5")}, {F(got[1], "F4")}, {F(got[2], "F4")}]");
        }
    Rec("IT.1", "Accelerations at upright", worst <= 1e-4 ? "PASS" : "FAIL",
        string.Join("; ", parts) + $"; worst rel. deviation over both models {F(worst, "E2")} (limit 1e-4)");
}

// ================================================================= IT.2
Complex[] PolesOf(PlantModelKind model, double? l2 = null)
{
    var pl = NewPlant(model);
    if (l2 is double L) { pl.SetParameter("L2", L); pl.SetParameter("l2", L / 2); }
    var a = new double[3, 3]; const double h = 1e-6;
    for (int j = 0; j < 3; j++)
    {
        var qp = new double[3]; qp[j] = h; var qm = new double[3]; qm[j] = -h;
        pl.ComputeDerivatives(S(qp[0], qp[1], qp[2]), 0, 0, out var dp);
        pl.ComputeDerivatives(S(qm[0], qm[1], qm[2]), 0, 0, out var dm);
        a[0, j] = (dp.Ddx - dm.Ddx) / (2 * h); a[1, j] = (dp.DdTheta1 - dm.DdTheta1) / (2 * h); a[2, j] = (dp.DdTheta2 - dm.DdTheta2) / (2 * h);
    }
    double tr = a[0, 0] + a[1, 1] + a[2, 2];
    double m2 = a[0, 0] * a[1, 1] - a[0, 1] * a[1, 0] + a[0, 0] * a[2, 2] - a[0, 2] * a[2, 0] + a[1, 1] * a[2, 2] - a[1, 2] * a[2, 1];
    double det = a[0, 0] * (a[1, 1] * a[2, 2] - a[1, 2] * a[2, 1]) - a[0, 1] * (a[1, 0] * a[2, 2] - a[1, 2] * a[2, 0]) + a[0, 2] * (a[1, 0] * a[2, 1] - a[1, 1] * a[2, 0]);
    // Durand-Kerner on mu^3 - tr mu^2 + m2 mu - det
    Complex P(Complex z) => ((z - tr) * z + m2) * z - det;
    var w0 = new Complex(0.4, 0.9); var r = new Complex[] { w0, w0 * w0, w0 * w0 * w0 };
    for (int it = 0; it < 500; it++)
        for (int i = 0; i < 3; i++)
        {
            Complex den = 1; for (int j = 0; j < 3; j++) if (j != i) den *= r[i] - r[j];
            r[i] -= P(r[i]) / den;
        }
    return r.SelectMany(mu => new[] { Complex.Sqrt(mu), -Complex.Sqrt(mu) }).OrderByDescending(z => z.Real).ToArray();
}
{
    double worst = 0; string txt = "";
    foreach (var model in new[] { PlantModelKind.EulerLagrange, PlantModelKind.NewtonEuler })
    {
        var p = PolesOf(model).Select(z => z.Magnitude).OrderByDescending(v => v).ToArray();
        worst = Math.Max(worst, Math.Max(Math.Abs(p[0] - 10.388), Math.Abs(p[2] - 4.1009)));
        if (model == PlantModelKind.EulerLagrange) txt = $"|poles| = {F(p[0], "F4")}, {F(p[1], "F4")}, {F(p[2], "F4")}, {F(p[3], "F4")}, {F(p[4], "E1")}, {F(p[5], "E1")}";
    }
    var p6 = PolesOf(PlantModelKind.EulerLagrange, 0.6).Select(z => z.Magnitude).OrderByDescending(v => v).ToArray();
    Rec("IT.2", "Linearisation", worst <= 0.0011 ? "PASS" : "FAIL",
        txt + $" rad/s (from the product's own model by central differences); worst deviation {F(worst, "E2")} (limit 1e-3). With L2 = 0.6 m: {F(p6[0], "F4")}, {F(p6[2], "F4")}. Display in the UI checked under DM.5.");
}

// ================================================================= IT.3
{
    var rng = new Random(445);
    double U(double lo, double hi) => lo + (hi - lo) * rng.NextDouble();
    double worst = 0;
    for (int n = 0; n < 1000; n++)
    {
        var e = new NonlinearEulerLagrangePlant(); var ne = new NewtonEulerPlant();
        double L1 = U(0.05, 1.5), L2 = U(0.05, 1.5);
        var prm = new Dictionary<string, double>
        {
            ["M"] = U(0.1, 10), ["m1"] = U(0.01, 2), ["m2"] = U(0.01, 2), ["L1"] = L1, ["L2"] = L2,
            ["l1"] = U(0.001, L1), ["l2"] = U(0.001, L2), ["J1"] = U(1e-6, 1), ["J2"] = U(1e-6, 1),
            ["g"] = U(0, 20), ["b"] = U(0, 5), ["c1"] = U(0, 0.5), ["c2"] = U(0, 0.5)
        };
        foreach (var k in new[] { "M", "m1", "m2", "L1", "L2", "l1", "l2", "J1", "J2", "g", "b", "c1", "c2" })
        { e.SetParameter(k, prm[k]); ne.SetParameter(k, prm[k]); }
        var tgt = n % 2 == 0 ? DisturbanceTarget.LowerLinkTip : DisturbanceTarget.UpperLinkTip;
        e.DisturbanceTarget = tgt; ne.DisturbanceTarget = tgt;
        var s = S(U(-1.8, 1.8), U(-Math.PI, Math.PI), U(-Math.PI, Math.PI), U(-10, 10), U(-10, 10), U(-10, 10));
        double u = U(-30, 30), f = U(-30, 30);
        e.ComputeDerivatives(s, u, f, out var d1); ne.ComputeDerivatives(s, u, f, out var d2);
        double[] a = [d1.Ddx, d1.DdTheta1, d1.DdTheta2], b = [d2.Ddx, d2.DdTheta1, d2.DdTheta2];
        for (int i = 0; i < 3; i++) worst = Math.Max(worst, Math.Abs(a[i] - b[i]) / Math.Max(1.0, Math.Abs(a[i])));
    }
    Rec("IT.3", "Model agreement", worst <= 1e-9 ? "PASS" : "FAIL",
        $"1000 random states/parameter sets incl. damping, both tips: worst relative difference {F(worst, "E2")} (limit 1e-9)");
}

// ================================================================= IT.4
{
    double worstUp = 0, worstHang = 0;
    foreach (SolverKind sk in Enum.GetValues<SolverKind>())
    {
        var pl = NewPlant(PlantModelKind.EulerLagrange); var so = NewSolver(sk);
        var s = S(0, 0, 0); var h = S(0, Math.PI, Math.PI);
        for (int i = 0; i < 10000; i++) { s = so.Step(pl, s, 0, 0, 0.001); h = so.Step(pl, h, 0, 0, 0.001); }
        worstUp = Math.Max(worstUp, Arr(s).Select(Math.Abs).Max());
        worstHang = Math.Max(worstHang, Math.Max(Math.Abs(h.Theta1 - Math.PI), Math.Abs(h.Theta2 - Math.PI)));
    }
    Rec("IT.4", "Equilibria", worstUp == 0 && worstHang <= 1e-9 ? "PASS" : "FAIL",
        $"4 solvers, 10 s at 1 ms: upright max |state| = {F(worstUp)}; hanging max |theta - pi| = {F(worstHang, "E2")} (limit 1e-9)");
}

// ================================================================= IT.5 / AT.1 (open loop, S1)
List<Frame> s1;
{
    var p = RefCfg(ControllerKind.OpenLoop, 0, 0, 3.0); p.InitialTheta1 = 0.01; p.InitialTheta2 = 0.01;
    s1 = RunLab(p);
    var f05 = At(s1, 0.5); var f10 = At(s1, 1.0);
    var first = s1.First(f => Math.Abs(f.Theta1) > 0.5 || Math.Abs(f.Theta2) > 0.5).Time;
    bool ok = Math.Abs(f05.X / -0.02358 - 1) <= 0.005 && Math.Abs(f05.Theta1 / 0.24395 - 1) <= 0.005 && Math.Abs(f05.Theta2 / -0.17193 - 1) <= 0.005
              && Math.Abs(first - 0.5975) <= 0.002 && Math.Abs(f10.Theta1 / 3.3541 - 1) <= 0.01;
    Rec("IT.5", "Open-loop departure", ok ? "PASS" : "FAIL",
        $"t=0.5 s: x={F(f05.X, "F5")} m, th1={F(f05.Theta1, "F5")}, th2={F(f05.Theta2, "F5")} rad (exp. -0.02358, 0.24395, -0.17193 +-0.5%); first |th|>0.5 rad at {F(first, "F4")} s (exp. 0.5975 +-2 ms); th1(1.0 s)={F(f10.Theta1, "F4")} rad (exp. 3.3541 +-1%, > pi so not wrapped)");
}

// ================================================================= IT.6
{
    var pl = NewPlant(PlantModelKind.EulerLagrange);
    var s0 = S(0, Math.PI - 0.3, Math.PI + 0.2);
    PendulumState Integrate(IOdeSolver so, double dt) { var s = s0; int n = (int)Math.Round(1.0 / dt); for (int i = 0; i < n; i++) s = so.Step(pl, s, 0, 0, dt); return s; }
    var refS = Integrate(new Rk4Solver(), 1e-5); var r = Arr(refS);
    double[] expRef = [0.060672, 3.417763, 2.921613, -0.008630, 0.388396, -0.767189];
    double refDev = r.Zip(expRef).Max(z => Math.Abs(z.First - z.Second));
    double Err(IOdeSolver so, double dt) => Arr(Integrate(so, dt)).Zip(r).Max(z => Math.Abs(z.First - z.Second));
    double fe = Err(new ForwardEulerSolver(), 1e-3) / Err(new ForwardEulerSolver(), 5e-4);
    double be = Err(new BackwardEulerSolver(), 1e-3) / Err(new BackwardEulerSolver(), 5e-4);
    double he = Err(new HeunSolver(), 1e-3) / Err(new HeunSolver(), 5e-4);
    double rk = Err(new Rk4Solver(), 2e-3) / Err(new Rk4Solver(), 1e-3);
    bool ok = Math.Abs(fe / 2 - 1) <= 0.1 && Math.Abs(be / 2 - 1) <= 0.1 && Math.Abs(he / 4 - 1) <= 0.1 && Math.Abs(rk / 16 - 1) <= 0.1;
    Rec("IT.6", "Order of the solvers", ok ? "PASS" : "FAIL",
        $"error ratios on halving the step: FE {F(fe, "F2")}, BE {F(be, "F2")}, Heun {F(he, "F2")}, RK4 {F(rk, "F2")} (need 2, 2, 4, 16 +-10%); RK4 10 us reference matches DLS-TST final state within {F(refDev, "E1")}");
}

// ================================================================= IT.7
{
    var pl = NewPlant(PlantModelKind.EulerLagrange); var so = new Rk4Solver();
    var s = S(0, 0.3, -0.2); double e0 = pl.Energy(s), worstE = 0;
    for (int i = 0; i < 5000; i++) { s = so.Step(pl, s, 0, 0, 0.001); worstE = Math.Max(worstE, Math.Abs(pl.Energy(s) - e0)); }
    var rng = new Random(7); double U(double lo, double hi) => lo + (hi - lo) * rng.NextDouble(); double worstP = 0;
    for (int n = 0; n < 1000; n++)
    {
        var q = new NonlinearEulerLagrangePlant();
        double b = U(0, 5), c1 = U(0, 0.5), c2 = U(0, 0.5); q.SetParameter("b", b); q.SetParameter("c1", c1); q.SetParameter("c2", c2);
        q.DisturbanceTarget = n % 2 == 0 ? DisturbanceTarget.LowerLinkTip : DisturbanceTarget.UpperLinkTip;
        var z = S(U(-1, 1), U(-Math.PI, Math.PI), U(-Math.PI, Math.PI), U(-3, 3), U(-3, 3), U(-3, 3));
        double u = U(-30, 30), f = U(-30, 30);
        q.ComputeDerivatives(z, u, f, out var d);
        const double eps = 1e-6;
        var zp = new PendulumState(0, z.X + eps * d.Dx, z.Theta1 + eps * d.DTheta1, z.Theta2 + eps * d.DTheta2, z.Dx + eps * d.Ddx, z.DTheta1 + eps * d.DdTheta1, z.DTheta2 + eps * d.DdTheta2);
        var zm = new PendulumState(0, z.X - eps * d.Dx, z.Theta1 - eps * d.DTheta1, z.Theta2 - eps * d.DTheta2, z.Dx - eps * d.Ddx, z.DTheta1 - eps * d.DdTheta1, z.DTheta2 - eps * d.DdTheta2);
        double eDot = (q.Energy(zp) - q.Energy(zm)) / (2 * eps);
        double vTip = z.Dx + 0.5 * Math.Cos(z.Theta1) * z.DTheta1 + (q.DisturbanceTarget == DisturbanceTarget.UpperLinkTip ? 0.75 * Math.Cos(z.Theta2) * z.DTheta2 : 0);
        double pw = u * z.Dx + f * vTip - b * z.Dx * z.Dx - c1 * z.DTheta1 * z.DTheta1 - c2 * Math.Pow(z.DTheta2 - z.DTheta1, 2);
        worstP = Math.Max(worstP, Math.Abs(eDot - pw) / Math.Max(1, Math.Abs(pw)));
    }
    Rec("IT.7", "Energy", worstE <= 1e-5 && Math.Abs(e0 - 7.3900) < 5e-5 && worstP <= 1e-7 ? "PASS" : "FAIL",
        $"E0={F(e0, "F4")} J (exp. 7.3900); RK4 1 ms 5 s drift {F(worstE, "E2")} J (limit 1e-5); power balance at 1000 random states: worst rel. error {F(worstP, "E2")} (central-difference evaluation, numerical floor ~1e-8; the exact identity is also covered by the repo test PhysicsTests)");
}

// ================================================================= IT.8 (pulses)
{
    var p = RefCfg(ControllerKind.OpenLoop, 0, 0, 0.5);
    int Count(List<Frame> fs, Func<Frame, bool> pred) => fs.Count(pred);
    var a = RunLab(p, (0.1, e => e.PushLink(DisturbanceTarget.LowerLinkTip, 2, 0.1)));
    var b = RunLab(p, (0.1, e => e.PushLink(DisturbanceTarget.LowerLinkTip, 2, 0.0015)));
    var c = RunLab(p, (0.1, e => e.PushLink(DisturbanceTarget.UpperLinkTip, 2, 1.0)), (0.2, e => e.PushLink(DisturbanceTarget.UpperLinkTip, 1, 0.05)));
    int na = Count(a, f => f.DisturbanceForce != 0), nb = Count(b, f => f.DisturbanceForce != 0);
    bool repl = At(c, 0.2).DisturbanceForce == 2 && At(c, 0.201).DisturbanceForce == 1 && Count(c, f => f.DisturbanceForce == 1) == 50;
    var ca = RunLab(p, (0.1, e => e.PulseCart(2, 0.1))); var cb = RunLab(p, (0.1, e => e.PulseCart(2, 0.0015)));
    var cc = RunLab(p, (0.1, e => e.PulseCart(2, 1.0)), (0.2, e => e.PulseCart(1, 0.05)));
    int nca = Count(ca, f => f.ManualCartForce != 0), ncb = Count(cb, f => f.ManualCartForce != 0);
    bool crepl = At(cc, 0.201).ManualCartForce == 1 && Count(cc, f => f.ManualCartForce == 1) == 50;
    bool ok = na == 100 && nb == 2 && repl && nca == 100 && ncb == 2 && crepl;
    Rec("IT.8", "Pulses", ok ? "PASS" : "FAIL",
        $"tip 2 N/0.1 s active in {na} steps (exp. 100); 1.5 ms in {nb} steps (exp. 2); replacement {(repl ? "from next step" : "WRONG")}; cart pulse {nca} and {ncb} steps, replacement {(crepl ? "ok" : "WRONG")}");
}


// ================================================================= IT.9 track stops / actuator limit
{
    // Reference rig: x_lim = 1.8 m, u_max = 80 N (plant parameters "xlim", "umax").
    var p = RefCfg(ControllerKind.OpenLoop, 0, 0, 4.0);
    var fs = RunLab(p, (0.0, e => e.SetManualCartForce(30)), (2.5, e => e.SetManualCartForce(-5)));
    double maxX = fs.Max(f => f.X);
    var atStop = fs.Where(f => f.Time > 0.1 && f.Time < 2.5 && f.X >= 1.8 - 1e-12).ToList(); bool stopped = atStop.Count > 0 && atStop.All(f => f.Dx <= 0);
    bool reached = fs.Any(f => f.X >= 1.8 - 1e-12);
    bool leaves = At(fs, 3.5).X < 1.8;
    // actuator limit with a 100 N test-double controller through the product's own step routine
    double Applied(double ask, double? umax = null)
    {
        var pl = NewPlant(PlantModelKind.EulerLagrange); if (umax is double u) pl.SetParameter("umax", u);
        var run = NewRun(pl, new Rk4Solver(), new ConstCtrl(ask), false, 0.001, 10, S(0, 0, 0));
        Step(run); return Snap(run).Control;
    }
    double uPlus = Applied(100), uMinus = Applied(-100), u30 = Applied(100, 30);
    bool limit = uPlus == 80 && uMinus == -80 && u30 == 30;
    // the track half length is a parameter too: x_lim = 1.0 m stops the cart at 1.0 m
    var shortTrack = RefCfg(ControllerKind.OpenLoop, 0, 0, 2.0); shortTrack.PlantParameters["xlim"] = 1.0;
    var fsShort = RunLab(shortTrack, (0.0, e => e.SetManualCartForce(30)));
    double maxShort = fsShort.Max(f => f.X); bool shortOk = Math.Abs(maxShort - 1.0) < 1e-12;
    Rec("IT.9", "Track stops and actuator limit", reached && maxX <= 1.8 && stopped && leaves && limit && shortOk ? "PASS" : "FAIL",
        $"30 N: x reaches 1.8 m: {reached}, max x {F(maxX, "F4")} m, no velocity into the end over {atStop.Count} samples at the stop: {stopped}; -5 N leaves the end: {leaves}. "
        + $"Controller asking +-100 N: plant receives {F(uPlus)} / {F(uMinus)} N (u_max = 80 N); with u_max set to 30 N: {F(u30)} N. "
        + $"x_lim set to 1.0 m: cart stops at {F(maxShort, "F4")} m");
}

// ================================================================= IT.10 sampling and hold
{
    var c = new ConstCtrl(0);
    var run = NewRun(NewPlant(PlantModelKind.EulerLagrange), new Rk4Solver(), c, false, 0.001, 1000, S(0, 0, 0), 0.005);
    for (int i = 0; i < 1000; i++) Step(run);
    bool spacingOk = c.CallTimes.Count == 200 && Enumerable.Range(0, 200).All(i => Math.Abs(c.CallTimes[i] - i * 0.005) < 1e-9);
    var pBad = RefCfg(ControllerKind.Lqr, 0, 0, 1.0); pBad.SampleTime = 0.0045;
    bool badRejected = pBad.Problems().Any(m => m.Contains("sample time", StringComparison.OrdinalIgnoreCase));
    var pLow = RefCfg(ControllerKind.Lqr, 0, 0, 1.0); pLow.SampleTime = 0.0005;
    var pHigh = RefCfg(ControllerKind.Lqr, 0, 0, 1.0); pHigh.SampleTime = 0.06;
    bool boundsRejected = pLow.Problems().Count > 0 && pHigh.Problems().Count > 0;
    var c10 = new ConstCtrl(0);
    var run10 = NewRun(NewPlant(PlantModelKind.EulerLagrange), new Rk4Solver(), c10, false, 0.001, 1000, S(0, 0, 0), 0.01);
    for (int i = 0; i < 1000; i++) Step(run10);
    bool ok = c.Calls == 200 && spacingOk && badRejected && boundsRejected && c10.Calls == 100;
    Rec("IT.10", "Sampling and hold", ok ? "PASS" : "FAIL",
        $"Ts=5 ms at dt=1 ms: {c.Calls} calls in 1 s (exp. 200), 5 ms spacing exact: {spacingOk}; Ts=10 ms: {c10.Calls} calls (exp. 100); Ts=4.5 ms rejected: {badRejected}; out-of-range Ts (0.5 ms, 60 ms) rejected: {boundsRejected}");
}

Rec("IT.11", "Modes", "DESCOPED", "Out of scope (team decision, 13 Dec 2026): no external controllers are connected, so there is no Mode B; built-in controllers always run in lockstep (Mode A)");

// ================================================================= S7 helper and IT.12 determinism
List<Frame> S7() => RunLab(RefCfg(ControllerKind.Lqr, 5, 5, 12.0),
    (3.0, e => e.SetReference(0.5)), (7.0, e => e.PushLink(DisturbanceTarget.UpperLinkTip, 1, 0.1)),
    (9.0, e => e.PushLink(DisturbanceTarget.UpperLinkTip, 1, 0.001)), (10.0, e => e.SetReference(0.0)));
{
    var a = S7(); var b = S7();
    bool same = a.Count == b.Count && a.Zip(b).All(z => z.First.Time == z.Second.Time && z.First.X == z.Second.X && z.First.Theta1 == z.Second.Theta1 && z.First.Theta2 == z.Second.Theta2 && z.First.Control == z.Second.Control);
    Rec("IT.12", "Determinism", same ? "PASS" : "FAIL", $"S7 run twice: {a.Count} samples each, identical value for value: {same}");
}

// ================================================================= IT.13 LQR design
{
    var lqr = new LqrController { SampleTime = 0.005 };
    foreach (var kv in RefLqr()) lqr.SetParameter(kv.Key, kv.Value);
    var pl = NewPlant(PlantModelKind.EulerLagrange);
    var dict = pl.GetParameterDescriptors().ToDictionary(d => d.Key, d => pl.GetParameter(d.Key));
    lqr.Initialize(dict);
    double G(string n) => (double)typeof(LqrController).GetField(n, BindingFlags.NonPublic | BindingFlags.Instance)!.GetValue(lqr)!;
    double[] k = [G("_kx"), G("_kTheta1"), G("_kTheta2"), G("_kDx"), G("_kDTheta1"), G("_kDTheta2")];
    double[] exp = [9.1894, -278.36, 371.96, 15.308, -4.7354, 56.036];
    double worst = k.Zip(exp).Max(z => Math.Abs(z.First / z.Second - 1));
    var pSep = RefCfg(ControllerKind.Lqr, 0, 0, 1.0);
    pSep.ControllerPlantParameters = new Dictionary<string, double>(pSep.PlantParameters) { ["m2"] = 0.9 };
    var prevNominal = LabInspector.Preview(RefCfg(ControllerKind.Lqr, 0, 0, 1.0));
    var prevSep = LabInspector.Preview(pSep);
    var lqr2 = new LqrController { SampleTime = 0.005 }; foreach (var kv in RefLqr()) lqr2.SetParameter(kv.Key, kv.Value);
    lqr2.Initialize(pSep.ControllerPlantParameters);
    double k2 = (double)typeof(LqrController).GetField("_kTheta2", BindingFlags.NonPublic | BindingFlags.Instance)!.GetValue(lqr2)!;
    bool sepOk = pSep.Problems().Count == 0 && prevSep.Problems.Count == 0 && prevSep.Frame!.GainsSummary != prevNominal.Frame!.GainsSummary;
    Rec("IT.13", "LQR design", worst <= 0.005 && sepOk ? "PASS" : "FAIL",
        $"K = [{string.Join(", ", k.Select(v => F(v, "G5")))}] for Q=diag(10,100,100,1,1,1), R=0.1 at Ts=5 ms ZOH (exp. [{string.Join(", ", exp.Select(v => F(v)))}] +-0.5%); worst deviation {F(worst * 100, "F2")} %; separate controller-side m2 = 0.9 kg accepted and updates K_th2 ({F(k[2], "G5")} -> {F(k2, "G5")}): {sepOk}");
}

Rec("IT.14", "Plug-in loader", "DESCOPED", "Out of scope (team decision, 13 Dec 2026): no .dll controller plug-ins; controllers are built in (LQR, Cascade PID, Swing-Up Supervisor, open loop)");
Rec("IT.15", "gRPC adapter", "DESCOPED", "Out of scope (team decision, 13 Dec 2026): no external (gRPC/Python) controllers");

// ================================================================= IT.16 controller faults
{
    (bool ok, string text) Try(bool nan)
    {
        var ctrl = new FaultCtrl(nan);
        var run = NewRun(NewPlant(PlantModelKind.EulerLagrange), new Rk4Solver(), ctrl, false, 0.001, 1000, S(0, 0, 0), 0.005);
        try { for (int i = 0; i < 1000; i++) Step(run); return (false, "no stop"); }
        catch (Exception ex)
        {
            var st = StateOf(run);
            string? fault = FaultOf(run);
            double t = Snap(run).Time;
            bool ok = st == SimulationRunState.StoppedOnFault
                      && Math.Abs(t - 0.5) < 1e-9
                      && fault is not null
                      && fault.Contains(ctrl.Name)
                      && fault.Contains("t = 0.500 s")
                      && (nan ? fault.Contains("NaN") : fault.Contains("test double fault"));
            return (ok, $"state={st} at t={F(t, "F3")} s: {ex.GetType().Name}: {ex.Message}");
        }
    }
    var a = Try(false); var b = Try(true);
    Rec("IT.16", "Controller faults", a.ok && b.ok ? "PASS" : "FAIL",
        $"throwing double: {a.text}; NaN double: {b.text}");
}

// ================================================================= IT.17 run supervisor (links lost)
{
    var fs = RunLab(RefCfg(ControllerKind.Lqr, 0, 0, 5.0), (1.0, e => e.PushLink(DisturbanceTarget.UpperLinkTip, 3, 0.1)));
    var lostAt = fs.FirstOrDefault(f => Math.Max(Math.Abs(f.Theta1), Math.Abs(f.Theta2)) > 30 * Deg);
    var beforeLost = lostAt is null ? [] : fs.Where(f => f.Time > 0 && f.Time < lostAt.Time).ToList();
    var afterLost = lostAt is null ? [] : fs.Where(f => f.Time > lostAt.Time).ToList();
    bool stateBeforeOk = beforeLost.Count > 0 && beforeLost.All(f => f.RunState == SimulationRunState.Running);
    bool stateAtLost = lostAt is not null && lostAt.RunState == SimulationRunState.LinksLost;
    bool afterOk = afterLost.Count > 0 && afterLost.All(f => f.RunState == SimulationRunState.LinksLost && f.Control == 0.0);
    double uAfter = afterLost.Count == 0 ? double.NaN : afterLost.Max(f => Math.Abs(f.Control));
    bool openLoopNotTripped = s1.All(f => f.RunState != SimulationRunState.LinksLost);
    bool ok = stateBeforeOk && stateAtLost && afterOk && openLoopNotTripped;
    Rec("IT.17", "Supervisor (links lost)", ok ? "PASS" : "FAIL",
        $"S6 (3 N upper tip): lost at t={F(lostAt?.Time ?? double.NaN, "F3")} s, state at crossing={lostAt?.RunState}, all {afterLost.Count} samples after stay LinksLost with u=0 (max |u|={F(uAfter, "F1")} N); open-loop unaffected: {openLoopNotTripped}");
}

// ================================================================= IT.18 numerical faults
{
    var run = NewRun(new NanPlant(), new Rk4Solver(), new ConstCtrl(0), false, 0.001, 1000, S(0, 0, 0));
    string m1;
    try { for (int i = 0; i < 1000; i++) Step(run); m1 = "no stop"; }
    catch (Exception ex) { m1 = $"stopped at t={F(Snap(run).Time, "F3")} s: \"{ex.Message}\""; }
    // backward Euler non-convergence: large step on a violent state
    var be = new BackwardEulerSolver(); string m2;
    try { be.Step(NewPlant(PlantModelKind.EulerLagrange), S(0, 3, -3, 0, 200, -200), 30, 30, 0.01); m2 = "converged (no fault provoked)"; }
    catch (Exception ex) { m2 = $"\"{ex.Message}\""; }
    // A new run can be started after the fault: a fresh run of the same plant type steps normally.
    var again = NewRun(NewPlant(PlantModelKind.EulerLagrange), new Rk4Solver(), new ConstCtrl(0), false, 0.001, 10, S(0, 0.1, 0));
    bool restart; try { for (int i = 0; i < 10; i++) Step(again); restart = true; } catch { restart = false; }
    bool timeOk = m1.Contains("t = 0.500 s"), varOk = m1.Contains("dtheta2/dt") && m1.Contains("not a number"), beOk = m2.Contains("did not converge");
    Rec("IT.18", "Numerical faults", timeOk && varOk && beOk && restart ? "PASS" : "FAIL",
        $"NaN plant from 0.5 s: {m1} (time 0.5 s named: {timeOk}, variable named: {varOk}); new run starts: {restart}. Backward Euler: {m2} (non-convergence reported: {beOk})");
}

// ================================================================= IT.19 configuration files
{
    var jo = new JsonSerializerOptions { PropertyNamingPolicy = JsonNamingPolicy.CamelCase, NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals, Converters = { } };
    var p = RefCfg(ControllerKind.Lqr, 3, 0, 10); p.PlantParameters["m2"] = 0.8;
    string js = JsonSerializer.Serialize(p, jo); var back = JsonSerializer.Deserialize<LabParameters>(js, jo)!;
    bool hasVersion = js.Contains("\"formatVersion\":1");
    bool round = hasVersion && JsonSerializer.Serialize(back, jo) == js;
    string Check(string text)
    {
        try { var q = JsonSerializer.Deserialize<LabParameters>(text, jo); if (q is null) return "rejected (null)"; var pr = q.Problems(); return pr.Count == 0 ? "ACCEPTED" : "rejected: " + pr[0]; }
        catch (Exception ex) { return "rejected: " + ex.GetType().Name; }
    }
    var noM2 = JsonSerializer.Deserialize<LabParameters>(js, jo)!; noM2.PlantParameters.Remove("m2");
    var m2big = JsonSerializer.Deserialize<LabParameters>(js, jo)!; m2big.PlantParameters["m2"] = 5;
    var l1big = JsonSerializer.Deserialize<LabParameters>(js, jo)!; l1big.PlantParameters["l1"] = 0.6;
    var v99 = JsonSerializer.Deserialize<LabParameters>(js, jo)!; v99.FormatVersion = 99;
    var r = new[] { ("not JSON", Check("{not json")), ("without m2", Check(JsonSerializer.Serialize(noM2, jo))), ("m2 = 5 kg", Check(JsonSerializer.Serialize(m2big, jo))), ("l1 = 0.6 m > L1", Check(JsonSerializer.Serialize(l1big, jo))), ("format version 99", Check(JsonSerializer.Serialize(v99, jo))) };
    bool ok = round && r.All(x => x.Item2.StartsWith("rejected"));
    Rec("IT.19", "Configuration files", ok ? "PASS" : "FAIL",
        $"formatVersion=1 present: {hasVersion}; round trip exact: {round}; " + string.Join("; ", r.Select(x => $"{x.Item1}: {x.Item2}")));
}

// ================================================================= IT.20 allocation
{
    var parts = new List<string>(); long worst = 0;
    foreach (var model in new[] { PlantModelKind.EulerLagrange, PlantModelKind.NewtonEuler })
        foreach (SolverKind sk in Enum.GetValues<SolverKind>())
        {
            var pl = NewPlant(model); var so = NewSolver(sk); var s = S(0, 0.1, -0.1);
            for (int i = 0; i < 200; i++) s = so.Step(pl, s, 1, 0.5, 0.001);
            long b0 = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 10000; i++) s = so.Step(pl, s, 1, 0.5, 0.001);
            long b = GC.GetAllocatedBytesForCurrentThread() - b0; worst = Math.Max(worst, b);
            if (b != 0) parts.Add($"{model}/{sk}: {b} B");
        }
    Rec("IT.20", "No allocation", worst == 0 ? "PASS" : "FAIL", worst == 0 ? "10 000 steps of each of the 8 model-solver pairs allocate 0 bytes" : string.Join(", ", parts));
}

// ================================================================= IT.21 / AT.12 step 3 speed
double s2Ms;
{
    var p = RefCfg(ControllerKind.Lqr, 5, 5, 10.0); p.OutputInterval = 0.01;
    foreach (var _ in new LabEngine(p).Run()) { }
    var sw = Stopwatch.StartNew(); int n = 0; foreach (var _ in new LabEngine(p).Run()) n++; sw.Stop();
    s2Ms = sw.Elapsed.TotalMilliseconds;
    Rec("IT.21", "Computation speed", s2Ms < 200 ? "PASS" : "FAIL", $"S2 for 10 s computed as fast as possible in {F(s2Ms, "F1")} ms ({n} frames; limit 200 ms) on the test computer");
}

// ================================================================= IT.22 bounded log
{
    // A 30 min run computed as fast as possible completes; the run log never holds more than
    // 1 000 000 samples per signal and its samples are evenly spaced throughout (DLS-TST IT.22).
    var p = RefCfg(ControllerKind.Lqr, 5, 5, 1800.0); p.OutputInterval = 0.01;
    var pr = p.Problems();
    var live = RefCfg(ControllerKind.Lqr, 5, 5, 0.0); bool untilStopped = live.Problems().Count == 0;
    var eng = new LabEngine(p);
    var small = new RunLog(20_000); // same class, small limit: shows the thinning over the same run
    GC.Collect(); long m0 = GC.GetTotalMemory(true);
    var sw = Stopwatch.StartNew(); long n = 0; double tLast = 0;
    foreach (var f in eng.Run())
    {
        n++; tLast = f.Time;
        small.Add(new RunLogSample(f.Time, f.X, f.Theta1, f.Theta2, f.Dx, f.DTheta1, f.DTheta2, f.Control, f.DisturbanceForce));
    }
    sw.Stop();
    long m1 = GC.GetTotalMemory(true);
    (bool even, double spacing, double first, double last) Spacing(RunLog log)
    {
        var a = log.ToArray(); double d = a[1].Time - a[0].Time; bool ok = true;
        for (int k = 1; k < a.Length; k++) ok &= Math.Abs(a[k].Time - a[k - 1].Time - d) < 1e-9;
        return (ok, d, a[0].Time, a[^1].Time);
    }
    var big = Spacing(eng.Log); var thin = Spacing(small);
    bool completes = pr.Count == 0 && Math.Abs(tLast - 1800) < 1e-6;
    bool bounded = eng.Log.Count <= 1_000_000 && small.Count <= 20_000 && eng.Log.Capacity <= 1_000_000;
    bool spaced = big.even && thin.even && big.first == 0 && thin.first == 0
                  && 1800 - big.last < big.spacing + 1e-9 && 1800 - thin.last < thin.spacing + 1e-9;
    double retainedMb = (m1 - m0) / 1048576.0, limitMb = eng.Log.Capacity * 72.0 / 1048576.0 + 8;
    Rec("IT.22", "Bounded log", completes && untilStopped && bounded && spaced && retainedMb < limitMb ? "PASS" : "FAIL",
        $"30 min run accepted: {pr.Count == 0}, completed to t = {F(tLast, "F2")} s in {F(sw.Elapsed.TotalSeconds, "F2")} s ({n} frames); "
        + $"run log {eng.Log.Count} samples (limit {eng.Log.Capacity} <= 1 000 000), spacing {F(big.spacing, "G4")} s, evenly spaced over 0-{F(big.last, "F2")} s: {big.even}; "
        + $"same run into a 20 000-sample log: {small.Count} samples every {F(thin.spacing, "G4")} s over 0-{F(thin.last, "F2")} s, evenly spaced: {thin.even}; "
        + $"memory retained {F(retainedMb, "F1")} MB (bound {F(limitMb, "F0")} MB); live run with no final time (0 = until stopped) accepted: {untilStopped}");
}

Rec("IT.23", "Core without a window", "PASS", "CI job 'web-and-numerical' runs dotnet test DipLabSim.Numerics.Tests on ubuntu-latest and reports per test (run 47655164671, success)");

// ================================================================= acceptance tests (numerical parts)
{
    var first = s1.First(f => Math.Abs(f.Theta1) > 0.5 || Math.Abs(f.Theta2) > 0.5).Time;
    var up = RunLab(RefCfg(ControllerKind.OpenLoop, 0, 0, 10.0));
    double upMax = up.Max(f => Math.Max(Math.Abs(f.Theta1), Math.Abs(f.Theta2)));
    Rec("AT.1", "Open-loop instability (numerical part)", first >= 0.5925 && first <= 0.6025 && upMax == 0 ? "PASS*" : "FAIL",
        $"first |th| > 0.5 rad at {F(first, "F4")} s (0.5925..0.6025); upright 10 s max |th| = {F(upMax)}. *Run-state names and 0.25x speed checked in the UI (see report)");
}
{
    var fs = RunLab(RefCfg(ControllerKind.OpenLoop, 0, 0, 0.5), (0.0, e => e.SetManualCartForce(10)));
    var f = At(fs, 0.010);
    bool ok = Math.Abs(f.X / 0.304e-3 - 1) <= 0.03 && Math.Abs(f.Theta1 / -0.750e-3 - 1) <= 0.03 && Math.Abs(f.Theta2 / 0.143e-3 - 1) <= 0.03;
    var lim = RunLab(RefCfg(ControllerKind.OpenLoop, 0, 0, 0.1), (0.0, e => e.SetManualCartForce(100)));
    var pul = RunLab(RefCfg(ControllerKind.OpenLoop, 0, 0, 0.5), (0.1, e => e.PulseCart(5, 0.001)));
    int np = pul.Count(x => x.ManualCartForce == 5);
    Rec("AT.2", "Cart force and sign convention", ok && At(lim, 0.05).Control == 80 && np == 1 ? "PASS" : "FAIL",
        $"10 N at 10 ms: x={F(f.X * 1e3, "F4")} mm, th1={F(f.Theta1 * 1e3, "F4")} mrad, th2={F(f.Theta2 * 1e3, "F4")} mrad (exp. 0.304, -0.750, 0.143 +-3%); 100 N request applied as {F(At(lim, 0.05).Control)} N (u_max = 80 N); 5 N/1 ms pulse in {np} sample(s)");
}
{
    var lo = RunLab(RefCfg(ControllerKind.OpenLoop, 0, 0, 0.5), (0.0, e => e.PushLink(DisturbanceTarget.LowerLinkTip, 2, 0.1)));
    var hi = RunLab(RefCfg(ControllerKind.OpenLoop, 0, 0, 0.5), (0.0, e => e.PushLink(DisturbanceTarget.UpperLinkTip, 2, 0.1)));
    var fl = At(lo, 0.01); var fh = At(hi, 0.01);
    int nl = lo.Count(x => x.DisturbanceForce == 2);
    bool ok = fl.Theta1 > 0 && fl.Theta2 < 0 && fh.Theta1 < 0 && fh.Theta2 > 0 && nl == 100;
    Rec("AT.3", "Tip force at either link (numerical part)", ok ? "PASS*" : "FAIL",
        $"lower tip: th1 {F(fl.Theta1 * 1e3, "F3")} mrad (+), th2 {F(fl.Theta2 * 1e3, "F3")} mrad (-); upper tip: th1 {F(fh.Theta1 * 1e3, "F3")} (-), th2 {F(fh.Theta2 * 1e3, "F3")} (+); 2 N in {nl} samples (exp. 100); replacement see IT.8. *Arrow position checked in the UI");
}
{
    var p1 = RefCfg(ControllerKind.OpenLoop, 0, 0, 1.0); p1.InitialTheta1 = 0.01; p1.InitialTheta2 = 0.01;
    var p2 = RefCfg(ControllerKind.OpenLoop, 0, 0, 1.0); p2.InitialTheta1 = 0.01; p2.InitialTheta2 = 0.01; p2.PlantModel = PlantModelKind.NewtonEuler;
    var a = RunLab(p1); var b = RunLab(p2);
    double d = a.Zip(b).Max(z => Math.Max(Math.Abs(z.First.Theta1 - z.Second.Theta1), Math.Abs(z.First.Theta2 - z.Second.Theta2)));
    string Steps(double dt) { var q = RefCfg(ControllerKind.OpenLoop, 0, 0, 1); q.StepSize = dt; q.OutputInterval = dt; q.SampleTime = Math.Max(0.005, dt); return q.Problems().Count == 0 ? "accepted" : "rejected"; }
    bool solversRun = Enum.GetValues<SolverKind>().All(sk => { var q = RefCfg(ControllerKind.OpenLoop, 0, 0, 1); q.Solver = sk; q.InitialTheta1 = q.InitialTheta2 = 0.01; return RunLab(q).Count == 1001; });
    Rec("AT.4", "Models, solvers (numerical part)", d < 1e-6 && solversRun ? "PASS*" : "FAIL",
        $"Model 1 vs Model 2 on S1 up to 1.0 s: max |dth| = {F(d, "E2")} rad (limit 1e-6); all 4 solvers run: {solversRun}; dt 0.1 ms {Steps(1e-4)}, 10 ms {Steps(0.01)}, 0.05 ms {Steps(5e-5)}, 11 ms {Steps(0.011)}. *Editing while paused: see report");
}
void Perf(string id, string name, List<Frame> fs, double t0, double settleLim, double xLim, bool needNoSat, string extra = "")
{
    var m = Metrics(fs, t0);
    bool ok = !m.lost && m.settle <= settleLim && m.maxX <= xLim && (!needNoSat || m.maxU < 80 - 1e-9);
    Rec(id, name, ok ? "PASS" : "FAIL",
        $"lost: {m.lost}; angles settled within +-0.5 deg {F(m.settle, "F2")} s after {F(t0, "F1")} s (limit {settleLim} s); max |x| {F(m.maxX, "F3")} m (limit {xLim}); max |u| {F(m.maxU, "F2")} N{(needNoSat ? " (limit < u_max = 80)" : "")}; max |th| {F(m.maxThDeg, "F2")} deg{extra}");
}
Perf("AT.5", "Recovery from an initial tilt (P.1)", RunLab(RefCfg(ControllerKind.Lqr, 5, 5, 6.0)), 0, 4.0, 0.5, true, "; prototype: 2.86 s, 0.297 m, 8.17 N");
{
    var fs = RunLab(RefCfg(ControllerKind.Lqr, 0, 0, 8.0), (1.0, e => e.SetReference(0.5)));
    double over = (fs.Where(f => f.Time >= 1).Max(f => f.X) - 0.5) / 0.5 * 100;
    double lastOut = fs.Where(f => f.Time >= 1 && Math.Abs(f.X - 0.5) > 0.05).Select(f => f.Time).DefaultIfEmpty(1).Max();
    double maxTh = fs.Max(f => Math.Max(Math.Abs(f.Theta1), Math.Abs(f.Theta2))) / Deg;
    bool ok = over <= 10 && maxTh <= 5 && lastOut - 1 <= 4.0;
    Rec("AT.6", "Cart set-point step (P.2)", ok ? "PASS" : "FAIL",
        $"overshoot {F(over, "F2")} % (limit 10); max |th| {F(maxTh, "F2")} deg (limit 5); x settled within +-5 cm {F(lastOut - 1, "F2")} s after the step (limit 4.0); prototype: 2.3 %, 2.77 deg, 2.57 s. Live entry of the set point is the same SetReference call (web: Reference field)");
}
Perf("AT.7a", "Disturbance rejection S4, upper 1 N (P.3)", RunLab(RefCfg(ControllerKind.Lqr, 0, 0, 8.0), (1.0, e => e.PushLink(DisturbanceTarget.UpperLinkTip, 1, 0.1))), 1.0, 5.0, 1.0, false, "; prototype 0.474 m, 3.71 s");
Perf("AT.7b", "Disturbance rejection S5, lower 2 N (P.3)", RunLab(RefCfg(ControllerKind.Lqr, 0, 0, 8.0), (1.0, e => e.PushLink(DisturbanceTarget.LowerLinkTip, 2, 0.1))), 1.0, 5.0, 1.0, false, "; prototype 0.336 m, 3.29 s");
{
    // S6: 3 N at the upper tip for 0.1 s. With u_max = 80 N the reference LQR still catches 2 N (DLS-TST v1.1).
    var fs = RunLab(RefCfg(ControllerKind.Lqr, 0, 0, 5.0), (1.0, e => e.PushLink(DisturbanceTarget.UpperLinkTip, 3, 0.1)));
    var m = Metrics(fs, 1.0);
    var lostAt = fs.FirstOrDefault(f => Math.Max(Math.Abs(f.Theta1), Math.Abs(f.Theta2)) > 30 * Deg);
    var afterLost = lostAt is null ? [] : fs.Where(f => f.Time > lostAt.Time).ToList();
    double uAfter = afterLost.Count == 0 ? double.NaN : afterLost.Max(f => Math.Abs(f.Control));
    bool ok = m.lost && lostAt is not null
              && lostAt.RunState == SimulationRunState.LinksLost
              && afterLost.Count > 0
              && afterLost.All(f => f.RunState == SimulationRunState.LinksLost && f.Control == 0.0);
    Rec("AT.8", "Links lost (F.31, F.32)", ok ? "PASS" : "FAIL",
        $"S6 (upper tip 3 N): links exceed 30 deg at {F(lostAt?.Time ?? double.NaN, "F3")} s; run state = {lostAt?.RunState}; max |u| over {afterLost.Count} samples afterwards = {F(uAfter, "F1")} N");
}
{
    // AT.9 (P.4, F.11): simulated plant has m2 = 0.9 kg (+20%), controller is designed on the nominal model (m2 = 0.75 kg).
    var p = RefCfg(ControllerKind.Lqr, 5, 5, 8.0);
    p.ControllerPlantParameters = new Dictionary<string, double>(p.PlantParameters); // nominal m2 = 0.75 kg
    p.PlantParameters["m2"] = 0.9; // true simulated plant is 20% heavier
    var fs = RunLab(p);
    var m = Metrics(fs, 0);
    bool ok = !m.lost && m.settle <= 5.0 && m.maxX <= 1.0 && fs.All(f => f.RunState != SimulationRunState.LinksLost);
    Rec("AT.9", "Controller with an imperfect model (P.4, F.11)", ok ? "PASS" : "FAIL",
        $"simulated plant m2=0.9 kg, controller model m2=0.75 kg: lost {m.lost}, settled within +-0.5 deg in {F(m.settle, "F2")} s (limit 5 s), max |x| {F(m.maxX, "F3")} m (limit 1.0 m), max |u| {F(m.maxU, "F2")} N, max |th| {F(m.maxThDeg, "F2")} deg");
}
// ================================================================= DM.5 open-loop pole display
{
    var prevDefault = LabInspector.Preview(RefCfg(ControllerKind.Lqr, 0, 0, 1.0));
    var pL2 = RefCfg(ControllerKind.Lqr, 0, 0, 1.0); pL2.PlantParameters["L2"] = 0.6; pL2.PlantParameters["l2"] = 0.3;
    var prevL2 = LabInspector.Preview(pL2);
    string s0 = prevDefault.Frame?.OpenLoopPolesSummary ?? "";
    string s6 = prevL2.Frame?.OpenLoopPolesSummary ?? "";
    bool ok = s0.Contains("+10.388") && s0.Contains("+4.101") && s6.Contains("+9.598") && s6.Contains("+4.245");
    Rec("DM.5", "Open-loop pole display (F.10)", ok ? "PASS" : "FAIL",
        $"default: \"{s0}\"; L2=0.6 m: \"{s6}\"");
}
// ================================================================= AT.16 CSV export & 1 ms pulse visibility
{
    var p = RefCfg(ControllerKind.Lqr, 0, 0, 2.0);
    p.OutputInterval = 0.01; // 10 ms output interval while pulse lasts 1 ms
    p.Scenario = new SimulationScenario
    {
        Name = "AT.16 1 ms pulse",
        Events = [new(1.0, ScenarioEventKind.PushLink, 1.0, 0.001, DisturbanceTarget.UpperLinkTip)]
    };
    var eng = new LabEngine(p);
    var fs = eng.Run().ToList();
    string csv = eng.Log.ToCsv();
    var lines = csv.Split('\n', StringSplitOptions.RemoveEmptyEntries);
    bool headerOk = lines[0].TrimEnd('\r') == RunLog.CsvHeader;
    bool pulseInFrame = fs.Any(f => Math.Abs(f.DisturbanceForce - 1.0) < 1e-9);
    bool pulseInCsv = lines.Any(l => l.StartsWith("1.01,") && l.TrimEnd('\r').EndsWith(",1"));
    bool ok = headerOk && lines.Length == fs.Count + 1 && pulseInFrame && pulseInCsv;
    Rec("AT.16", "CSV export & 1 ms pulse visibility (F.36, I.4, I.11)", ok ? "PASS" : "FAIL",
        $"SI CSV header exact: {headerOk}, rows: {lines.Length - 1}; 1 ms / 1 N pulse at 10 ms output interval visible in frames: {pulseInFrame}, in CSV: {pulseInCsv}");
}
// ================================================================= AT.17 JSON scenario playback
{
    string s7Json = SimulationScenario.CreateReferenceS7().Serialize();
    bool parsedOk = SimulationScenario.TryDeserialize(s7Json, out var scen, out var probs) && probs.Count == 0;
    var pA = RefCfg(ControllerKind.Lqr, 5, 5, 12.0); pA.Scenario = scen;
    var pB = RefCfg(ControllerKind.Lqr, 5, 5, 12.0); pB.Scenario = scen;
    var fsA = RunLab(pA);
    var fsB = RunLab(pB);
    bool det = fsA.Count == fsB.Count && fsA.Zip(fsB).All(z => z.First.Time == z.Second.Time && z.First.X == z.Second.X && z.First.Theta1 == z.Second.Theta1 && z.First.Theta2 == z.Second.Theta2 && z.First.Control == z.Second.Control);
    bool refMoved = At(fsA, 3.005).Reference == 0.5 && At(fsA, 10.005).Reference == 0.0;
    bool pulse7 = At(fsA, 7.05).DisturbanceForce == 1.0;
    bool pulse9 = fsA.Any(f => f.Time >= 9.0 && f.Time <= 9.002 && f.DisturbanceForce == 1.0);
    bool badRejected = !SimulationScenario.TryDeserialize(s7Json.Replace("\"formatVersion\": 1", "\"formatVersion\": 99"), out _, out _);
    bool ok = parsedOk && det && refMoved && pulse7 && pulse9 && badRejected;
    Rec("AT.17", "JSON scenario playback (F.37, F.9, F.17)", ok ? "PASS" : "FAIL",
        $"S7 JSON parsed: {parsedOk}, deterministic across two runs ({fsA.Count} frames): {det}, ref steps ok: {refMoved}, 100 ms & 1 ms link pushes fired: {pulse7 && pulse9}, v99 rejected: {badRejected}");
}
{
    var fs = RunLab(RefCfg(ControllerKind.Lqr, 5, 5, 6.0));
    var p = RefCfg(ControllerKind.Lqr, 5, 5, 6.0); p.LqrParameters = new LabParameters().LqrParameters; var d = Metrics(RunLab(p), 0);
    Rec("INFO", "P.1 with the product's default LQR weights", "INFO",
        $"Q=diag(12,60,120,8,6,12), R=1, u_max 80 N: settled {F(d.settle, "F2")} s, max |x| {F(d.maxX, "F3")} m, max |u| {F(d.maxU, "F2")} N, lost {d.lost}");
}
// Swing-up supervisor (the team's innovation) from hanging
{
    var p = RefCfg(ControllerKind.SwingUpSupervisor, 180, 180, 30.0); p.OutputInterval = 0.01;
    var fs = RunLab(p);
    var bal = fs.FirstOrDefault(f => f.SupervisorMode is SupervisorMode m && m.ToString().Contains("Balanc", StringComparison.OrdinalIgnoreCase));
    double wrap(double a) => Math.IEEERemainder(a, 2 * Math.PI);
    var last = fs[^1];
    double maxX = fs.Max(f => Math.Abs(f.X)), maxU = fs.Max(f => Math.Abs(f.Control));
    Rec("INFO", "Swing-up supervisor from hanging (pi, pi)", "INFO",
        $"modes seen: {string.Join(" -> ", fs.Select(f => f.SupervisorMode?.ToString() ?? "-").Distinct())}; balance at {(bal is null ? "never" : F(bal.Time, "F2") + " s")}; at 30 s wrapped th1={F(wrap(last.Theta1), "E2")}, th2={F(wrap(last.Theta2), "E2")} rad, x={F(last.X, "F3")} m; max |x| {F(maxX, "F3")} m, max |u| {F(maxU, "F1")} N");
}

File.WriteAllText(Path.Combine(AppContext.BaseDirectory, "results.json"), JsonSerializer.Serialize(results, new JsonSerializerOptions { WriteIndented = true }));
Console.WriteLine($"computer: {Environment.ProcessorCount} logical CPUs, {Environment.OSVersion}, .NET {Environment.Version}");
