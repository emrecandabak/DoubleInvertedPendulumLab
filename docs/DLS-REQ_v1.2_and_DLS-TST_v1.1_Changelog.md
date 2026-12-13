# DLS-REQ v1.2 & DLS-TST v1.1 Change Record

**Date:** 13 December 2026  
**Authors:** Team DipLab  
**Baseline Documents:** `DLS-REQ` v1.1 (14 November 2026), `DLS-TST` v1.0 (8 November 2026)  
**Verified Build:** branch `claude/project-test-failures-c227e2` (`.NET 10.0.13`, `Release`, **0 FAIL** in `tools/TestHarness`, **74/74** `DipLabSim.Numerics.Tests`, **20/20** `DipLabSim.Tests`, **11/11** `DipLabSim.WebVerification.Tests`)

Per `DLS-REQ §1.4`, permanent requirement codes (`DLS.c.n`) are never deleted or renumbered. Items removed from the current delivery scope are marked **DESCOPED (future release)** while retaining their original identifiers.

---

## 1. DLS-REQ v1.1 → v1.2 Changes

### 1.1 Actuator & Track Parameters (`Table 2`, `DLS.F.6`, `DLS.F.7`, `DLS.F.8`)
- **`u_max` raised from `30 N` to `80 N` (editable `1–100 N`):** The actuator force limit is a physical property of the rig rather than a controller-specific constant. A single reference value of `u_max = 80 N` aligns the reference LQR, Cascade PID, and the 300-state Monte Carlo–validated Swing-Up Supervisor.
- **`x_lim` (`1.8 m`, editable `0.5–5.0 m`) and `u_max` (`80 N`, editable `1–100 N`)** are exposed as plant/rig parameters in both the desktop and web `Plant` tabs and included in versioned JSON configuration files (`formatVersion = 1`).
- Total cart force `u_ctrl + u_manual + u_pulse` is clipped to `±u_max`; manual cart force slider range scales to `u_max`.

### 1.2 Simulation Speed & Live Run Duration (`DLS.F.16`, `DLS.P.9`)
- **`DLS.F.16` (Simulation speeds):** Following instructor review (5 December 2026), the web laboratory runs live sessions strictly at `1×` real time (the `0.25×–2×` live speed selector is not offered in the web UI, while desktop retains the selector for inspection). As-fast-as-possible batch execution remains available via `POST /api/simulation/run` and `LabEngine.Run()`.
- **`DLS.P.9` (Unbounded live run, bounded memory):** Live runs have no upper time limit (empty / `0` `T_final` runs until the user presses `Reset` or `Stop`). Memory remains bounded via fixed-capacity uniform-decimation `RunLog` (default cap `500,000` samples, ≤ `1,000,000`), verified by a 30-minute run (`1800 s`, `180,001` frames, `18.8 MB` retained ≤ `42 MB`). Only the synchronous HTTP batch endpoint `POST /api/simulation/run` caps single-response payload size (`200,000` frames).

### 1.3 Descoped External Controller Requirements (Team Decision, 13 December 2026)
Controllers are shipped built-in (`None / Open-Loop`, `LQR`, `Cascade PID`, `Swing-Up Supervisor`). External runtime plug-ins (`.dll`) and gRPC/Python adapters are moved to **future release (DESCOPED)**:

| Requirement Code | Former Scope | v1.2 Status | Notes |
|---|---|---|---|
| `DLS.F.21–DLS.F.24` | Runtime `.dll` controller plug-in folder & collectible loader | **DESCOPED** | Replaced by built-in `IController` implementations; codes retained per §1.4. |
| `DLS.F.25` | External Python controller via gRPC | **DESCOPED** | Deferred to future release; code retained. |
| `DLS.F.27` | Lockstep (Mode A) vs. Asynchronous ZOH (Mode B) | **DESCOPED** | Mode B applies only to slow external controllers; built-in controllers always execute deterministically in lockstep (Mode A), preserving `DLS.F.17`. |
| `DLS.I.12` | External plug-in `IController` ABI packaging | **DESCOPED** | `IController` / `ISampledController` / `IRunSupervisedController` contracts remain intact in `DipLabSim.Core`. |
| `DLS.I.13` | `controller.proto` gRPC schema | **DESCOPED** | Deferred to future release; code retained. |

### 1.4 Wording Cleanups for Consistency with Section 1.3
The following references to removed external-controller concepts are updated in `DLS-REQ v1.2`:
- **`REQ §1.2` (Scope paragraph):** Remove *"controllers are not built in"*; state that LQR, Cascade PID, Swing-Up Supervisor, and Open-Loop are built in.
- **`DLS.F.17`, `DLS.P.1–DLS.P.4`:** Remove *"in Mode A"* qualifier (built-in execution is always deterministic lockstep).
- **`DLS.F.28` (Controller faults):** Retain exception and `NaN`/`Infinity` fault detection (`SimulationRunState.StoppedOnFault`, naming controller, time, and cause); remove the `100 ms` gRPC timeout clause.
- **`DLS.F.30` (Reference LQR):** Remove *"supplied as a plug-in"* clause; reference LQR is built in with user-editable `Q`, `R`, `T_s`, separate controller-side plant parameters (`DLS.F.11`), and live gain display `K`.
- **`DLS.F.34` (Configuration file):** Remove *"mode (A/B)"* field from the schema description; add `formatVersion = 1`, `sampleTime`, `useSeparateControllerPlant`, `controllerPlantParameters`, and `scenario`.
- **`DLS.Q.1`, `DLS.Q.2`:** Remove references to `DipLabSim.Extensibility` and the plug-in loader; dependency rules apply to `DipLabSim.Core`, `DipLabSim.Physics`, `DipLabSim.Engine`, `DipLabSim.UI`, and `DipLabSim.Simulation`.
- **Plot & UI refinements (5–13 Dec. 2026):** Note PNG plot export, Y-axis / dual-axis zoom, `BALANCED` indicator, CSV export (`DLS.F.36`, `DLS.I.11`), JSON scenario playback (`DLS.F.37`), open-loop pole display (`DLS.F.10`), desktop single-step (`DLS.F.15`), desktop live `x_ref` (`DLS.F.29`), and per-field validation (`DLS.I.6`).

### 1.5 Scope Extensions Beyond `DLS-REQ v1.1`
Two major delivered capabilities exceed `DLS-REQ v1.1` and are recorded as additions in `v1.2`:
- **`SwingUpSupervisorController`:** Three-mode hybrid controller (`SwingUp → Capture → Balance`) with Lyapunov pre-gate, nonlinear predictive capture rollout, look-ahead scanner, and hysteretic fallback.
- **Client–Server Web Laboratory (`DipLabSim.Simulation`, `DipLabSim.Api`, `DipLabSim.Web`):** Browser front end backed by ASP.NET Core REST + SignalR, matching the desktop engine to all 17 IEEE-754 significant digits.

---

## 2. DLS-TST v1.0 → v1.1 Changes

| Test Case | Change in `DLS-TST v1.1` | Rationale |
|---|---|---|
| `IT.9`, `AT.2` | Saturation check expects `±100 N` request clipped to `±80 N` (`u_max = 80 N`), plus custom `u_max = 30 N` and `x_lim = 1.0 m` checks. | Reflects `u_max = 80 N` rig limit decision. |
| `IT.11`, `IT.14`, `IT.15`, `AT.10`, `AT.11`, `AT.19`, `IN.4`, `IN.5` | Marked **DESCOPED** (output as `DESCOPED` in `tools/TestHarness` rather than `FAIL`). | External `.dll` / gRPC controllers descoped; `F.28` exception/`NaN` fault handling remains verified by `IT.16`. |
| `IT.12`, `IT.13` | Remove *"Mode A"* and *"plug-in"* wording; `IT.13` verifies discrete LQR at `Ts = 5 ms` ZOH (`0.00%` deviation from reference `K`) and separate controller-side `m2`. | Aligns with `DLS-REQ v1.2`. |
| `AT.8` / `IT.17` (`S6`) | Upper-tip disturbance increased from `2 N` to `3 N` (`0.1 s`) at `u_max = 80 N` so links genuinely exceed `30°` (`t = 1.187 s`), latch `LinksLost`, and zero `u = 0.0 N` for all subsequent samples. | With `u_max = 80 N`, the reference LQR rejects `2 N` cleanly; `3 N` triggers the supervision path. |
| `AT.12` (`P.5`) | Live pacing test checks drift over all windows `≥ 10 s` after resume (`≤ 1%`, per `DLS.P.5`) rather than an absolute `0.1 s` offset sensitive to initial connection latency. | Matches exact wording of `DLS.P.5`. |
| **Table 26 (Coverage Summary)** | Out of **68** permanent requirements: **60 active** (all verified `Pass` or `Impl.`, **0 `Fail`**, **0 `Not impl.`**) and **8 descoped** (`F.21–F.25`, `F.27`, `I.12`, `I.13`). Replaces the former *"61 of 68"* count. | Complete traceability closure. |
