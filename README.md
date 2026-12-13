# DipLabSim — Double Inverted Pendulum Virtual Laboratory (Web & Desktop)

Modular Double Inverted Pendulum on a Cart (DIPC) laboratory built on **.NET 10** (`DipLabSim.Simulation` + `DipLabSim.Api`) and **React 19 + TypeScript + Vite + Tailwind CSS 4 + Plotly.js + SignalR** (`DipLabSim.Web`), alongside the original desktop **WPF** simulator (`DipLabSim.UI`).

---

## Build and Start (Web Laboratory — 4 Commands)

Requires **.NET 10 SDK** and **64-bit Node.js (v20.19+ / v22+ / v24+)**. From a fresh clone at the repository root:

```powershell
dotnet build DipLabSim.slnx
cd src/DipLabSim.Web && npm install
```

Then start the API server (`http://localhost:5063`) in Terminal 1 and the Vite page (`http://localhost:5173`) in Terminal 2:

```powershell
dotnet run --project src/DipLabSim.Api
```

```powershell
npm --prefix src/DipLabSim.Web run dev
```

Open **`http://localhost:5173`** in your browser.

> **Students:** the illustrated lab guide [`docs/lab-guide/DLS-LAB_lab_guide.pdf`](docs/lab-guide/DLS-LAB_lab_guide.pdf) walks through installation, the screen and four experiments, with expected results.

> **Note on Node.js architecture (Windows):** Tailwind CSS 4 uses native `win32-x64` binaries (`lightningcss` / `@tailwindcss/oxide`). Make sure `node -p "process.arch"` prints `x64` (for example, Visual Studio 2026's bundled x64 Node at `C:\Program Files\Microsoft Visual Studio\18\Community\MSBuild\Microsoft\VisualStudio\NodeJs` or official 64-bit Node LTS).

---

## Repository Structure (`WEB.S.1`–`WEB.S.9`)

```text
DoubleInvertedPendulumLab/
  DipLabSim.slnx                        # Web solution: DipLabSim.Simulation + DipLabSim.Api
  README.md
  src/
    DipLabSim.Simulation/               # Pure net10.0 library (zero project/package references)
    DipLabSim.Api/                      # ASP.NET Core Web API + SignalR hub (port 5063)
    DipLabSim.Web/                      # React 19 + TypeScript + Vite + Tailwind CSS 4 (port 5173)
      vite.config.ts
      src/
        types/lab.ts                    # camelCase SI mirror of C# records
        api/labApi.ts                   # HTTP calls under /api/simulation/
        hooks/useSimulation.ts          # SignalR connection + bounded useRef frame buffer + rAF loop
        components/params/              # 4-tab sidebar (Plant, Controller, Initial State, Forces) + '?' help
        components/animation/           # SVG rig + Telemetry HUD + Swing-Up Switch HUD
        components/charts/              # 3-panel synchronized Plotly scope
        App.tsx
  tests/
    DipLabSim.WebVerification.Tests/    # Automated parity, HTTP, failure-path & 30 s SignalR pace tests
  docs/
    lab-guide/                          # Student lab guide DLS-LAB (PDF + LaTeX + screenshots)
    test-results/                       # Recorded DLS-TRP harness output (results.json)
  tools/
    TestHarness/                        # DLS-TRP integration / acceptance test driver
    LabGuideCheck/                      # Computes the expected values printed in the lab guide
  DipLabSim.Core/                       # Original desktop core contracts
  DipLabSim.Physics/                    # Original desktop physics & controllers
  DipLabSim.Engine/                     # Original desktop background channel loop
  DipLabSim.UI/                         # Original desktop WPF UI (dotnet run --project DipLabSim.UI)
```

---

## Web API & SignalR Contract

### HTTP Endpoints (`/api/simulation/...`)

| Method | Path | Input | Result |
| :--- | :--- | :--- | :--- |
| `GET` | `/api/simulation/defaults` | — | Default `LabParameters` (`finalTime = 120` s, `stepSize = 0.001` s, `sampleTime = 0.005` s, `outputInterval = 0.01` s, `xLim = 1.8` m, `uMax = 80` N, `formatVersion = 1`) |
| `GET` | `/api/simulation/metadata` | — | Plant/solver/controller options, `ParameterDescriptor` bounds/units, open-loop poles, and `?` help texts |
| `POST` | `/api/simulation/preview` | `LabParameters` | Server-validated `t = 0` `Frame` with live open-loop poles (or `HTTP 400` with `Problems()` list) |
| `POST` | `/api/simulation/auto-calculate` | `LabParameters` | Re-tuned controller parameters + `t = 0` `Frame` (or `HTTP 400`) |
| `POST` | `/api/simulation/run` | `LabParameters` | Full `Frame[]` run at once (capped at 200,000 frames; or `HTTP 400` with `Problems()` list) |
| `POST` | `/api/simulation/export-csv` | `LabParameters` | Invariant-culture SI-unit CSV log of the run (preserving 1 ms pulse peaks) |

### SignalR Hub (`/hubs/simulation`)

| Direction | Message & Arguments | Effect |
| :--- | :--- | :--- |
| Page → Server | `StartSimulation(parameters)` | Validates `Problems()` (including `formatVersion`, `sampleTime` multiple of `stepSize`, and optional JSON `scenario`), cancels any prior run, starts 1.0x real-time `Task.Run` |
| Page → Server | `PauseSimulation()`, `ResumeSimulation()` | Pauses/resumes `RunLoop`; pause time is excluded from wall-clock due-time pacing |
| Page → Server | `StopSimulation()` | Cancels the active `RunSession` immediately |
| Page → Server | `SetReference(value)` | Queues live cart position reference `x_ref ∈ [-x_lim, x_lim]` m |
| Page → Server | `SetManualCartForce(force)` | Queues continuous manual cart force `∈ [-u_max, u_max]` N (`0` stops force) |
| Page → Server | `PulseCart(force, duration)` | Queues momentary rectangular cart force pulse |
| Page → Server | `PushLink(target, force, duration)` | Queues horizontal force pulse at `LowerLinkTip` or `UpperLinkTip` |
| Page → Server | `ExportCsv()` | Returns the bounded uniform-spacing `RunLog` of the active/last live run as SI CSV |
| Server → Page | `FrameBatch(Frame[])` | ~66 ms batch (`7` frames at `10 ms` output interval, ~14.3 batches/s, preserving 1 ms pulse peaks) |
| Server → Page | `SimulationComplete()` | Run reached `FinalTime` |
| Server → Page | `SimulationError(message)` | Parameter/input validation refusal, controller fault (`StoppedOnFault`), or numerical solver exception |

---

## Verification & Deliverable Measurements (`WEB.D.4`)

Reproduce all parity, validation, failure-path, and 30 s live pacing measurements with:

```powershell
dotnet test tests/DipLabSim.WebVerification.Tests -c Release --logger "console;verbosity=detailed"
```

### 1. Desktop (WPF) vs. Web (`LabEngine`) Final-State Parity (`10.0 s`, `dt = 0.001 s`, `Ts = 0.005 s` ZOH, RK4)

Both engines execute identical C# physics/solver/controller code and match to all 17 IEEE-754 digits (also verified for model mismatch, `LinksLost`, and JSON scenario `S7`):

| Scenario | Engine | `x` [m] | `θ₁` [rad] | `θ₂` [rad] | `ẋ` [m/s] | `θ̇₁` [rad/s] | `θ̇₂` [rad/s] |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **LQR** (`x₀=0.25, θ₁=0.05, θ₂=-0.03`) | **Desktop WPF** | `0.00015898216864862307` | `1.1516281515028341E-05` | `1.1225350717851101E-05` | `-0.00016837987219869168` | `-1.264259395245357E-06` | `-7.2946183679951356E-07` |
| **LQR** (`x₀=0.25, θ₁=0.05, θ₂=-0.03`) | **Web `LabEngine`** | `0.00015898216864862307` | `1.1516281515028341E-05` | `1.1225350717851101E-05` | `-0.00016837987219869168` | `-1.264259395245357E-06` | `-7.2946183679951356E-07` |
| **Swing-Up Supervisor** (`θ₁=π, θ₂=π`) | **Desktop WPF** | `0.20500364219946965` | `-10.605870696763093` | `-21.062193235629621` | `-0.10880713256382347` | `-9.8730835697555577` | `-10.105013701933961` |
| **Swing-Up Supervisor** (`θ₁=π, θ₂=π`) | **Web `LabEngine`** | `0.20500364219946965` | `-10.605870696763093` | `-21.062193235629621` | `-0.10880713256382347` | `-9.8730835697555577` | `-10.105013701933961` |

### 2. Live 30 s SignalR Run + 1 s Pause Measurements (`OutputInterval = 10 ms`, Release)

Measured by `WebPortVerificationTests.Step4_Step6_Step7_Live30sSignalRRunPacePauseLiveInputsStopAndFailurePaths`:

| Check | Measured Result | Expected |
| :--- | :--- | :--- |
| **Frames** | `3,001` frames for `30.0 s` at `10 ms`, across `429` batches (`7` frames/batch) | Every frame (`3,001`) |
| **Message rate** | `14.29` batches/s while running | ~14–15 batches/s |
| **Pre-pause latency** | `wall - t_sim` in `[0.0261 s, 0.0477 s]`, mean `0.0337 s` | `< 1 s` start-up latency |
| **P.5 drift after resume** | Worst `0.304%` across all windows `≥ 10 s` | `≤ 1%` (`DLS.P.5`) |
| **Pause (`~1.083 s` total hold)** | `0` batches arrived during pause; post-pause mean offset `1.1188 s` | `0` batches; shifts by pause length |
| **Whole run duration** | `31.138 s` wall time for `30.0 s` simulated + `~1.083 s` paused | `~31.08 s` |
| **Live inputs** | Both `PushLink` and `SetReference` appeared in the next batch | Next batch |
| **Stop & Disconnect** | `0` batches after `StopSimulation`; `ActiveSessionCount == 0` on disconnect | Clean stop |

### 3. Complete Automated Test Summary (13 December 2026, Release)

| Suite / Driver | Result | Scope |
| :--- | :--- | :--- |
| `DipLabSim.Numerics.Tests` | **74 / 74 passed** | Models, solvers, zero allocation, ZOH `Ts`, LQR, Cascade PID, Swing-Up, RunLog/CSV, scenarios, faults |
| `DipLabSim.Tests` (WPF STA) | **20 / 20 passed** | Desktop UI, `tr-TR` culture invariance (`I.8`), `1366×768` layout (`I.9`), 60-pass redraw (`AT.13`), per-field validation (`AT.14`), live `x_ref`, JSON Save/Load |
| `DipLabSim.WebVerification.Tests` | **11 / 11 passed** | 17-digit parity (LQR, Swing-Up, mismatch, `LinksLost`, S7), REST/CSV, unbounded live run, 30 s SignalR pace |
| `tools/TestHarness` (`DLS-TRP`) | **0 FAIL** (30 PASS/PASS*, 3 DESCOPED) | Full `DLS-TST v1.1` campaign (`docs/test-results/results.json`) |

---

## Desktop WPF Version

The original WPF application and test suites remain available in the repository:

```powershell
dotnet run --project DipLabSim.UI/DipLabSim.UI.csproj
dotnet test DipLabSim.Numerics.Tests
dotnet test DipLabSim.Tests
```
