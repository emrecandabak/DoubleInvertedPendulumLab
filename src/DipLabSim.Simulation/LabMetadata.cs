namespace DipLabSim.Simulation;

public sealed record SelectOption(
    int Value,
    string Name,
    string Description);

public sealed record LabHelpCatalog(
    string PlantOverview,
    string ControllerOverview,
    string Solver,
    string TimeStep,
    string SampleTime,
    string FinalTime,
    string OutputInterval,
    string PlayReset,
    string SaveLoad,
    string ResetPlantParameters,
    string PlantParameters,
    string AutoCalculate,
    string ResetControllerDefaults,
    string GainsSummary,
    string InitialState,
    string Presets,
    string CartPosition,
    string Theta1,
    string Theta2,
    string Reference,
    string CartForce,
    string ContinuousForce,
    string CartPulse,
    string PulseDuration,
    string DisturbanceTarget,
    string PushMagnitude,
    string PushDuration);

public sealed record LabMetadata(
    IReadOnlyList<SelectOption> Plants,
    IReadOnlyList<SelectOption> Solvers,
    IReadOnlyList<SelectOption> Controllers,
    IReadOnlyList<SelectOption> DisturbanceTargets,
    IReadOnlyList<double> AvailableSteps,
    IReadOnlyList<double> AvailableSampleTimes,
    IReadOnlyList<ParameterDescriptor> PlantDescriptors,
    IReadOnlyList<ParameterDescriptor> LqrDescriptors,
    IReadOnlyList<ParameterDescriptor> CascadePidDescriptors,
    IReadOnlyList<ParameterDescriptor> SwingUpDescriptors,
    LabHelpCatalog Help)
{
    public static LabMetadata Build()
    {
        var model1 = new NonlinearEulerLagrangePlant();
        var model2 = new NewtonEulerPlant();
        var lqr = new LqrController();
        var pid = new CascadePidController();
        var sup = new SwingUpSupervisorController();
        var open = new OpenLoopController();

        SelectOption[] plants =
        [
            new((int)PlantModelKind.EulerLagrange, model1.Name, model1.Description),
            new((int)PlantModelKind.NewtonEuler, model2.Name, model2.Description)
        ];

        SelectOption[] solvers =
        [
            new((int)SolverKind.ForwardEuler, new ForwardEulerSolver().Name, "1st-order explicit Euler integrator."),
            new((int)SolverKind.Heun, new HeunSolver().Name, "2nd-order explicit predictor-corrector integrator."),
            new((int)SolverKind.Rk4, new Rk4Solver().Name, "4th-order explicit Runge–Kutta integrator (recommended default)."),
            new((int)SolverKind.BackwardEuler, new BackwardEulerSolver().Name, "1st-order implicit damped-Newton integrator.")
        ];

        SelectOption[] controllers =
        [
            new((int)ControllerKind.Lqr, lqr.Name, lqr.Description),
            new((int)ControllerKind.CascadePid, pid.Name, pid.Description),
            new((int)ControllerKind.SwingUpSupervisor, sup.Name, sup.Description),
            new((int)ControllerKind.OpenLoop, open.Name, open.Description)
        ];

        SelectOption[] targets =
        [
            new((int)DisturbanceTarget.LowerLinkTip, "LowerLinkTip", "Horizontal force pulse at the top of Link 1 (middle joint)."),
            new((int)DisturbanceTarget.UpperLinkTip, "UpperLinkTip", "Horizontal force pulse at the free tip of Link 2.")
        ];

        double[] steps = [0.0001, 0.0005, 0.001, 0.002, 0.005, 0.01];
        double[] sampleTimes = [0.001, 0.002, 0.005, 0.01, 0.02, 0.05];

        string plantIntro =
            "Which set of equations of motion is simulated. Model 1 (Euler–Lagrange, energy method) and Model 2 "
            + "(Newton–Euler, force and moment balances) are two independent derivations of the same cart with two "
            + "links and use the same parameters, so they should produce the same motion."
            + $"\n\n• {model1.Name}: {model1.Description}\n\n• {model2.Name}: {model2.Description}";

        string controllerIntro =
            "The feedback law that computes the cart force u at every physics step. Only editable while idle/stopped."
            + $"\n\n• {lqr.Name}: {lqr.Description}\n\n• {pid.Name}: {pid.Description}"
            + $"\n\n• {sup.Name}: {sup.Description}\n\n• {open.Name}: {open.Description}";

        var help = new LabHelpCatalog(
            PlantOverview: plantIntro,
            ControllerOverview: controllerIntro,
            Solver:
                "Numerical method that advances the equations by one step dt.\n"
                + "• Forward Euler (1st order): simplest; an undamped swing slowly gains energy.\n"
                + "• Heun (2nd order): predictor-corrector, much more accurate than Euler.\n"
                + "• Runge–Kutta 4 (4th order): recommended default; very accurate at dt = 1 ms.\n"
                + "• Backward Euler (implicit, 1st order): very stable, adds slight numerical damping.",
            TimeStep:
                "Physics step size dt [s]. Smaller: more accurate but more server computation per frame. "
                + "Must divide SampleTime Ts and OutputInterval evenly.",
            SampleTime:
                "Controller sample time Ts [s] (0.001 to 0.05 s, default 0.005 s = 200 Hz). The controller output is held constant (ZOH) between samples, and LQR is discretized at Ts. Must be a whole multiple of dt.",
            FinalTime:
                "Total simulated duration T_final [s] (default 120 s, no upper limit). Leave it empty or 0 to run until you press Stop. The live run paces at 1.0x real-time wall clock.",
            OutputInterval:
                "Time [s] between consecutive frames streamed from the server (default 0.01 s = 100 Hz, sent in ~66 ms SignalR batches).",
            PlayReset:
                "Play starts a real-time 1x simulation on the C# server. Pause/Resume holds and continues the run without counting pause time against the wall clock. Stop/Reset ends the run and returns to the Initial State.",
            SaveLoad:
                "Save writes the current LabParameters JSON file through your browser. Load reads a JSON file and validates every rule on the server.",
            ResetPlantParameters:
                "Restores all plant parameters to their Report-2 defaults and re-evaluates controller gains on the server.",
            PlantParameters:
                "Physical parameters of the cart and two links in SI units. Hover over '?' on any item for its meaning and valid range.",
            AutoCalculate:
                "Asks the C# server to re-tune the selected controller for the current plant parameters (Bryson-scaled Riccati for LQR / Supervisor; LQR-factored 3-loop gains for Cascade PID).",
            ResetControllerDefaults:
                "Restores the selected controller's default parameter values from the server defaults.",
            GainsSummary:
                "Live summary computed on the server. LQR: gain vector K. Cascade PID: P/D gains of the 3 nested loops. Swing-Up Supervisor: active mode, predictive window status, V/c_sat, c_sat, and K.",
            InitialState:
                "Starting position used when starting a run; velocities always start at zero. Both angles are absolute, measured clockwise from upright vertical (0 = upright, ±π = hanging down).",
            Presets:
                "Upright (0, 0): unstable upright equilibrium.\n"
                + "Hanging (π, π): stable downward equilibrium — use Swing-Up Supervisor to swing up.\n"
                + "Perturbed (0.05, −0.03): small tilt for testing LQR and Cascade PID.\n"
                + "Zero All: identical to Upright.",
            CartPosition:
                "Initial cart position x(0) in m. Physical rail stops are at ±x_lim (Plant tab, default 1.8 m).",
            Theta1:
                "Initial angle of the lower link from upright [rad]. 0 = upright, ±π = hanging down.",
            Theta2:
                "Initial angle of the upper link from upright [rad] (absolute, not relative to Link 1).",
            Reference:
                "Target cart position x_ref [m] within ±x_lim (default 1.8 m). Can also be changed live during a run.",
            CartForce:
                "Magnitude [N] used by the Cart ← / → and Pulse Cart buttons. Total actuator + manual cart force is clipped to ±u_max (Plant tab, default 80 N).",
            ContinuousForce:
                "Applies a continuous manual force on the cart (queued on the server between frames) until Stop force or Stop/Reset.",
            CartPulse:
                "Applies a momentary rectangular force pulse on the cart during a live run.",
            PulseDuration:
                "Duration [s] of a momentary cart pulse (0.001–5 s), quantized up to whole physics steps.",
            DisturbanceTarget:
                "Where the horizontal link push acts: LowerLinkTip (middle joint) or UpperLinkTip (free upper tip).",
            PushMagnitude:
                "Horizontal force magnitude [N] (0–30 N) applied to the selected link tip during a live run.",
            PushDuration:
                "Duration [s] of the link-tip force pulse (0.001–5 s).");

        return new LabMetadata(
            plants,
            solvers,
            controllers,
            targets,
            steps,
            sampleTimes,
            model1.GetParameterDescriptors(),
            lqr.GetParameterDescriptors(),
            pid.GetParameterDescriptors(),
            sup.GetParameterDescriptors(),
            help);
    }
}

public sealed record PreviewResponse(
    IReadOnlyList<string> Problems,
    Frame? Frame);

public sealed record AutoCalculateResponse(
    IReadOnlyList<string> Problems,
    LabParameters Parameters,
    Frame? Frame);

public static class LabInspector
{
    public static PreviewResponse Preview(LabParameters parameters)
    {
        ArgumentNullException.ThrowIfNull(parameters);
        var problems = parameters.Problems();
        if (problems.Count > 0)
            return new PreviewResponse(problems, null);

        var (plant, _, controller, isOpenLoop) = LabEngine.BuildComponents(parameters);
        try
        {
            var initial = new PendulumState(
                0.0,
                Math.Clamp(parameters.InitialX, -plant.TrackHalfLength, plant.TrackHalfLength),
                parameters.InitialTheta1,
                parameters.InitialTheta2,
                0.0,
                0.0,
                0.0);
            var frame = SimulationRun.CreateFrame(
                in initial,
                isOpenLoop ? null : Math.Clamp(parameters.Reference, -plant.TrackHalfLength, plant.TrackHalfLength),
                0.0,
                0.0,
                0.0,
                0.0,
                DisturbanceTarget.UpperLinkTip,
                plant,
                controller);
            return new PreviewResponse(problems, frame);
        }
        catch (Exception ex)
        {
            return new PreviewResponse([ex.Message], null);
        }
        finally
        {
            controller.Dispose();
        }
    }

    public static AutoCalculateResponse AutoCalculate(LabParameters parameters)
    {
        ArgumentNullException.ThrowIfNull(parameters);
        var problems = parameters.Problems();
        if (problems.Count > 0)
            return new AutoCalculateResponse(problems, parameters, null);

        var (plant, _, _, _) = LabEngine.BuildComponents(parameters);
        var plantDict = new Dictionary<string, double>(StringComparer.Ordinal);
        foreach (var d in plant.GetParameterDescriptors())
            plantDict[d.Key] = plant.GetParameter(d.Key);
        var controllerPlantDict = LabEngine.BuildControllerPlantDictionary(parameters, plantDict);

        switch (parameters.Controller)
        {
            case ControllerKind.Lqr:
            {
                using var lqr = new LqrController { SampleTime = parameters.SampleTime };
                foreach (var d in lqr.GetParameterDescriptors())
                {
                    if (parameters.LqrParameters.TryGetValue(d.Key, out double v))
                        lqr.SetParameter(d.Key, v);
                }
                lqr.AutoCalculateOptimalParameters(controllerPlantDict);
                foreach (var d in lqr.GetParameterDescriptors())
                    parameters.LqrParameters[d.Key] = lqr.GetParameter(d.Key);
                break;
            }
            case ControllerKind.CascadePid:
            {
                using var pid = new CascadePidController { SampleTime = parameters.SampleTime };
                foreach (var d in pid.GetParameterDescriptors())
                {
                    if (parameters.CascadePidParameters.TryGetValue(d.Key, out double v))
                        pid.SetParameter(d.Key, v);
                }
                pid.AutoCalculateOptimalParameters(controllerPlantDict);
                foreach (var d in pid.GetParameterDescriptors())
                    parameters.CascadePidParameters[d.Key] = pid.GetParameter(d.Key);
                break;
            }
            case ControllerKind.SwingUpSupervisor:
            {
                using var sup = new SwingUpSupervisorController { SampleTime = parameters.SampleTime };
                foreach (var d in sup.GetParameterDescriptors())
                {
                    if (parameters.SwingUpParameters.TryGetValue(d.Key, out double v))
                        sup.SetParameter(d.Key, v);
                }
                sup.AutoCalculateOptimalParameters(controllerPlantDict);
                foreach (var d in sup.GetParameterDescriptors())
                    parameters.SwingUpParameters[d.Key] = sup.GetParameter(d.Key);
                break;
            }
        }

        var preview = Preview(parameters);
        return new AutoCalculateResponse(preview.Problems, parameters, preview.Frame);
    }
}
