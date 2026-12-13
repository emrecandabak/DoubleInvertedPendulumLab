namespace DipLabSim.Simulation;

/// <summary>
/// One instant of a run, as the page receives it, in SI units. Carries every physical
/// state, force, world-coordinate rig position and supervisor indicator so that the
/// browser computes zero physics, zero kinematics and zero control laws (WEB.S.5).
/// </summary>
public sealed record Frame(
    double Time,                         // s
    double X,                            // m (cart position)
    double Theta1,                       // rad (lower link angle from upright)
    double Theta2,                       // rad (upper link angle from upright)
    double Dx,                           // m/s
    double DTheta1,                      // rad/s
    double DTheta2,                      // rad/s
    double? Reference,                   // m (cart position reference; null in open loop)
    double Control,                      // N (total clamped cart force u applied to plant)
    double ControllerForce,              // N (feedback controller force before manual input)
    double ManualCartForce,              // N (active continuous + pulse cart force)
    double DisturbanceForce,             // N (active link-tip push force; 0 when inactive)
    DisturbanceTarget DisturbanceTarget, // LowerLinkTip (0) or UpperLinkTip (1)
    double L1,                           // m (lower link length)
    double L2,                           // m (upper link length)
    double Joint1X,                      // m (world X of joint 1)
    double Joint1Y,                      // m (world Y of joint 1)
    double Tip2X,                        // m (world X of upper tip)
    double Tip2Y,                        // m (world Y of upper tip)
    SupervisorMode? SupervisorMode,      // null unless Swing-Up Supervisor is active
    string? SupervisorStatus,            // null unless Swing-Up Supervisor is active
    double? LyapunovRatio,               // V / c_sat (null if non-finite or not supervisor)
    double? PreGateAlpha,                // pre-gate factor alpha (null if not supervisor)
    bool HasPredictedWindow,             // true when lookahead rollout predicts upcoming window
    double? PredictedWindowTime,         // s until window opens, or null when none predicted
    string GainsSummary,                 // live controller gains summary string
    SimulationRunState RunState = SimulationRunState.Ready, // DLS.F.31 / F.32 run state
    string OpenLoopPolesSummary = "");   // linearized upright open-loop poles (DLS.F.10, DM.5)
