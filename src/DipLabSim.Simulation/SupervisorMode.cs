namespace DipLabSim.Simulation;

/// <summary>Operating mode of <see cref="SwingUpSupervisorController"/>.</summary>
public enum SupervisorMode
{
    /// <summary>The nonlinear swing-up law acts.</summary>
    SwingUp,
    /// <summary>The Lyapunov pre-gate passed or a lookahead switch window is predicted;
    /// predictive capture checks run while the swing-up law acts.</summary>
    Capture,
    /// <summary>The inner LQR regulates around the upright reference.</summary>
    Balance
}
