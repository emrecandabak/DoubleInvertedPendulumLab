// Checks the numbers the student lab guide asks for, with the product engine.
using System.Globalization;
using System.Text;
using DipLabSim.Simulation;
CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;

if (args.Length >= 2 && args[0] == "--export-report")
{
    var outDir = args[1];
    Directory.CreateDirectory(outDir);
    var defP = new LabParameters();
    var lqr = new LqrController();
    lqr.Initialize(defP.PlantParameters);
    var pid = new CascadePidController();
    pid.Initialize(defP.PlantParameters);
    var sup = new SwingUpSupervisorController();
    sup.Initialize(defP.PlantParameters);
    Console.WriteLine("DEFAULT_LQR: " + lqr.GainsSummary);
    Console.WriteLine("DEFAULT_PID: " + pid.GainsSummary);
    Console.WriteLine($"DEFAULT_PID_PARAMS: KpX={pid.GetParameter("KpX"):F4}, KdX={pid.GetParameter("KdX"):F4}, Kp2={pid.GetParameter("Kp2"):F3}, Kd2={pid.GetParameter("Kd2"):F4}, Kp1={pid.GetParameter("Kp1"):F2}, Kd1={pid.GetParameter("Kd1"):F2}");
    Console.WriteLine($"DEFAULT_SUP_CSAT: {sup.SaturationLevel:F2}");

    static void WritePlotCsv(string path, IEnumerable<Frame> frames)
    {
        var sb = new StringBuilder();
        sb.AppendLine("t,x,x_ref,th1,th2,u,f,mode");
        foreach (var f in frames)
            sb.AppendFormat(CultureInfo.InvariantCulture, "{0:F4},{1:G9},{2:G9},{3:G9},{4:G9},{5:G9},{6:G9},{7}\n",
                f.Time, f.X, f.Reference ?? 0.0, f.Theta1, f.Theta2, f.Control, f.DisturbanceForce, (int)(f.SupervisorMode ?? SupervisorMode.SwingUp));
        File.WriteAllText(path, sb.ToString(), Encoding.UTF8);
    }

    static LabParameters RefLqr(double finalTime, double th1 = 0, double th2 = 0)
    {
        var p = new LabParameters
        {
            PlantModel = PlantModelKind.EulerLagrange,
            Solver = SolverKind.Rk4,
            Controller = ControllerKind.Lqr,
            StepSize = 0.001,
            SampleTime = 0.005,
            OutputInterval = 0.01,
            FinalTime = finalTime,
            InitialTheta1 = th1,
            InitialTheta2 = th2,
        };
        p.LqrParameters["Qx"] = 10;
        p.LqrParameters["QTheta1"] = 100;
        p.LqrParameters["QTheta2"] = 100;
        p.LqrParameters["QDx"] = 1;
        p.LqrParameters["QDTheta1"] = 1;
        p.LqrParameters["QDTheta2"] = 1;
        p.LqrParameters["R"] = 0.1;
        p.LqrParameters["MaxForce"] = 80;
        return p;
    }

    double deg5 = 5.0 * Math.PI / 180.0;
    WritePlotCsv(Path.Combine(outDir, "s2.csv"), new LabEngine(RefLqr(6.0, deg5, deg5)).Run());

    var ps3 = RefLqr(8.0);
    ps3.Scenario = new SimulationScenario { Name = "S3", Events = [new ScenarioEvent(1.0, ScenarioEventKind.SetReference, 0.5)] };
    WritePlotCsv(Path.Combine(outDir, "s3.csv"), new LabEngine(ps3).Run());

    var ps4 = RefLqr(8.0);
    ps4.Scenario = new SimulationScenario { Name = "S4", Events = [new ScenarioEvent(1.0, ScenarioEventKind.PushLink, 1.0, 0.1, DisturbanceTarget.UpperLinkTip)] };
    WritePlotCsv(Path.Combine(outDir, "s4.csv"), new LabEngine(ps4).Run());

    var psup = new LabParameters
    {
        PlantModel = PlantModelKind.EulerLagrange,
        Solver = SolverKind.Rk4,
        Controller = ControllerKind.SwingUpSupervisor,
        StepSize = 0.001,
        SampleTime = 0.005,
        OutputInterval = 0.01,
        FinalTime = 18.0,
        InitialTheta1 = Math.PI,
        InitialTheta2 = Math.PI,
    };
    var supFrames = new LabEngine(psup).Run().ToList();
    var balFrame = supFrames.FirstOrDefault(f => f.SupervisorMode == SupervisorMode.Balance);
    Console.WriteLine($"SWINGUP_HANDOVER: {balFrame?.Time:F2} s, max|x|={supFrames.Max(f => Math.Abs(f.X)):F3} m");
    WritePlotCsv(Path.Combine(outDir, "swingup.csv"), supFrames);
    return;
}
double W(double a) => Math.IEEERemainder(a, 2 * Math.PI);
List<Frame> Run(LabParameters p, params (double t, Action<LabEngine> a)[] ev)
{
    var e = new LabEngine(p); var fired = new bool[ev.Length]; var l = new List<Frame>();
    try {
    foreach (var f in e.Run())
    {
        l.Add(f);
        for (int i = 0; i < ev.Length; i++) if (!fired[i] && f.Time >= ev[i].t - 1e-9) { ev[i].a(e); fired[i] = true; }
    } } catch (Exception ex) { Console.WriteLine("  run stopped: " + ex.Message); }
    return l;
}
LabParameters P(ControllerKind c, double t1, double t2, double tf, SolverKind s = SolverKind.Rk4, double dt = 0.001) => new()
{ StepSize = dt, OutputInterval = Math.Max(0.01, dt), FinalTime = tf, Controller = c, Solver = s, InitialTheta1 = t1, InitialTheta2 = t2 };
double Settle(List<Frame> fs, double from = 0, double tol = 0.0175, double to = 1e9) // last time any angle > tol (1 deg) after 'from'
{ double last = from; foreach (var f in fs) if (f.Time >= from && f.Time < to && (Math.Abs(W(f.Theta1)) > tol || Math.Abs(W(f.Theta2)) > tol)) last = f.Time; return last - from; }
double Max(List<Frame> fs, Func<Frame, double> g, double a = 0, double b = 1e9) => fs.Where(f => f.Time >= a && f.Time <= b).Max(f => Math.Abs(g(f)));

Console.WriteLine("== Exp 1 open loop from Perturbed");
foreach (var m in new[] { PlantModelKind.EulerLagrange, PlantModelKind.NewtonEuler })
{
    var p = P(ControllerKind.OpenLoop, 0.05, -0.03, 3); p.PlantModel = m; var fs = Run(p);
    var f = fs.First(f => Math.Abs(f.Theta1) > 0.5 || Math.Abs(f.Theta2) > 0.5);
    Console.WriteLine($"  {m}: first |theta|>0.5 rad at t = {f.Time:F2} s; th1={f.Theta1:F3} th2={f.Theta2:F3}; state at 1.0 s: x={fs.First(q=>q.Time>=1).X:F4} th1={fs.First(q=>q.Time>=1).Theta1:F4}");
}
Console.WriteLine("== Exp 1 solvers from hanging tilt (theta1 = pi-0.3, theta2 = pi), dt = 0.005, 20 s");
foreach (var s in new[] { SolverKind.ForwardEuler, SolverKind.Heun, SolverKind.Rk4, SolverKind.BackwardEuler })
{
    var fs = Run(P(ControllerKind.OpenLoop, Math.PI - 0.3, Math.PI, 20, s, 0.005));
    if (fs.Count == 0) continue;
    double a0 = Max(fs, f => W(f.Theta1 - Math.PI), 0, 2), a1 = Max(fs, f => W(f.Theta1 - Math.PI), 18, 20);
    Console.WriteLine($"  {s}: swing amplitude of theta1 first 2 s {a0 * 180 / Math.PI:F1} deg, last 2 s {a1 * 180 / Math.PI:F1} deg (frames {fs.Count}, end t {fs[^1].Time:F2})");
}
Console.WriteLine("== Exp 2 LQR from Perturbed, push 2 N 0.1 s at 5 s, reference +0.5 at 12 s");
foreach (var tgt in new[] { DisturbanceTarget.UpperLinkTip, DisturbanceTarget.LowerLinkTip })
foreach (var R in new[] { 1.0, 10.0 })
{
    var p = P(ControllerKind.Lqr, 0.05, -0.03, 20); p.LqrParameters["R"] = R;
    var fs = Run(p, (5.0, e => e.PushLink(tgt, 2, 0.1)), (12.0, e => e.SetReference(0.5)));
    Console.WriteLine($"  {tgt} R={R}: settle(1deg) {Settle(fs, 0, 0.0175, 5):F2} s, max|x| first 5 s {Max(fs, f => f.X, 0, 5):F3} m, max|u| first 5 s {Max(fs, f => f.Control, 0, 5):F2} N | after push: max|u| {Max(fs, f => f.Control, 5, 8):F2} N, max angle {Max(fs, f => W(f.Theta2), 5, 8) * 57.3:F2} deg, recover {Settle(fs, 5, 0.0175, 12):F2} s | ref: x at 20 s {fs[^1].X:F3}, max x {fs.Where(f=>f.Time>=12).Max(f=>f.X):F3}, x reaches 0.48 at {fs.First(f=>f.Time>=12 && f.X>=0.48).Time-12:F2} s after step, min x after step {fs.Where(f=>f.Time>=12).Min(f=>f.X):F3}");
}
Console.WriteLine("== Exp 3 cascade PID, Perturbed, cart force 5 N from 4 s");
foreach (var ki in new[] { 0.0, 0.005, 0.01, 0.02, 0.05 })
{
    var p = P(ControllerKind.CascadePid, 0.05, -0.03, 30); p.CascadePidParameters["KiX"] = ki;
    var fs = Run(p, (4.0, e => e.SetManualCartForce(5)));
    Console.WriteLine($"  KiX={ki}: settle {Settle(fs,0,0.0175):F2} s; x at 10 s {fs.First(f=>f.Time>=10).X:F3}, x at 20 s {fs.First(f=>f.Time>=20).X:F3}, x at 30 s {fs[^1].X:F3}, max|x| {Max(fs,f=>f.X):F3}, max ang {Max(fs,f=>W(f.Theta1),4)*57.3:F1} deg");
}
Console.WriteLine("== Exp 3 parameter change m2 = 0.9 (LQR and PID), default gains vs auto");
foreach (var c in new[] { ControllerKind.CascadePid, ControllerKind.Lqr })
{
    var p = P(c, 0.05, -0.03, 10); p.PlantParameters["m2"] = 0.9;
    var fs = Run(p); Console.WriteLine($"  {c} default gains: settle {Settle(fs):F2} s, max|x| {Max(fs,f=>f.X):F3}, final th {fs[^1].Theta1:F4}");
    var a = LabInspector.AutoCalculate(p); var fs2 = Run(a.Parameters);
    Console.WriteLine($"  {c} auto gains: settle {Settle(fs2):F2} s, max|x| {Max(fs2,f=>f.X):F3}; {string.Join(", ", (c==ControllerKind.Lqr? a.Parameters.LqrParameters : a.Parameters.CascadePidParameters).Select(kv=>kv.Key+"="+kv.Value.ToString("G4")))}");
    var p3 = P(c, 0.05, -0.03, 10); p3.PlantParameters["L2"] = 0.6; p3.PlantParameters["l2"] = 0.3;
    var fs3 = Run(p3); Console.WriteLine($"  {c} L2=0.6 default gains: settle {Settle(fs3):F2} s");
}
Console.WriteLine("== Exp 4 swing-up from hanging");
{
    var fs = Run(P(ControllerKind.SwingUpSupervisor, Math.PI, Math.PI, 20), (14.0, e => e.PushLink(DisturbanceTarget.UpperLinkTip, 2, 0.1)));
    var cap = fs.FirstOrDefault(f => f.SupervisorMode == SupervisorMode.Capture); var bal = fs.FirstOrDefault(f => f.SupervisorMode == SupervisorMode.Balance);
    Console.WriteLine($"  first Capture {cap?.Time:F2} s, Balance {bal?.Time:F2} s, max|x| {Max(fs,f=>f.X):F3} m, max|u| {Max(fs,f=>f.Control):F1} N, modes after push {string.Join(",", fs.Where(f=>f.Time>14).Select(f=>f.SupervisorMode).Distinct())}");
    var fs2 = Run(P(ControllerKind.SwingUpSupervisor, Math.PI, Math.PI, 20), (14.0, e => e.PushLink(DisturbanceTarget.UpperLinkTip, 25, 0.3)));
    Console.WriteLine($"  big push 25 N 0.3 s: modes after {string.Join(",", fs2.Where(f=>f.Time>14).Select(f=>f.SupervisorMode).Distinct())}, final mode {fs2[^1].SupervisorMode}, rebalance at {fs2.Where(f=>f.Time>14.5 && f.SupervisorMode==SupervisorMode.Balance).Select(f=>(double?)f.Time).FirstOrDefault():F2}");
    var lq = Run(P(ControllerKind.Lqr, Math.PI, Math.PI, 3)); Console.WriteLine($"  LQR from hanging: end theta1 {lq[^1].Theta1:F2}");
    var lq2 = Run(P(ControllerKind.Lqr, 0.6, 0.0, 6)); Console.WriteLine($"  LQR from 0.6 rad: end x {lq2[^1].X:F2}, th1 {W(lq2[^1].Theta1):F2}, max|u| {Max(lq2,f=>f.Control):F1}");
}
