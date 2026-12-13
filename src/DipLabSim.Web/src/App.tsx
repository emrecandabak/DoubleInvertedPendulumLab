import { useCallback, useEffect, useRef, useState } from 'react';
import type { MouseEvent as ReactMouseEvent } from 'react';
import {
  fetchDefaults,
  fetchMetadata,
  fetchPreview,
  requestAutoCalculate,
} from './api/labApi';
import { useSimulation } from './hooks/useSimulation';
import type {
  ControllerKind,
  DisturbanceTarget,
  Frame,
  LabMetadata,
  LabParameters,
  PlantModelKind,
  SimulationScenario,
  SolverKind,
} from './types/lab';
import { HelpBadge } from './components/params/HelpBadge';
import { DecimalInput } from './components/params/DecimalInput';
import { SidebarPanel } from './components/params/SidebarPanel';
import { PendulumCanvas } from './components/animation/PendulumCanvas';
import { TelemetryScope } from './components/charts/TelemetryScope';

function formatSigned(v: number, digits: number): string {
  if (!Number.isFinite(v)) return 'NaN';
  const sign = v > 0 ? '+' : v < 0 ? '-' : ' ';
  return `${sign}${Math.abs(v).toFixed(digits)}`;
}

/** Track half length x_lim [m] of a configuration (plant parameter "xlim", DLS.F.6). */
const trackHalfLength = (p: LabParameters): number => p.plantParameters['xlim'] ?? 1.8;

/** T_final as shown in its field: empty for 0, which means "run until Stop". */
const finalTimeText = (value: number): string => (value === 0 ? '' : String(value));

export default function App() {
  const [serverDefaults, setServerDefaults] = useState<LabParameters | null>(null);
  const [metadata, setMetadata] = useState<LabMetadata | null>(null);
  const [parameters, setParameters] = useState<LabParameters | null>(null);
  const [previewFrame, setPreviewFrame] = useState<Frame | null>(null);
  const [uiError, setUiError] = useState<string | null>(null);
  const [statusNote, setStatusNote] = useState<string>('Connecting to DipLabSim API...');
  const [finalTimeDraft, setFinalTimeDraft] = useState<string>('120');
  const [sidebarWidth, setSidebarWidth] = useState<number>(380);
  const [visualizerRatio, setVisualizerRatio] = useState<number>(0.64);

  const fileInputRef = useRef<HTMLInputElement | null>(null);
  const mainRef = useRef<HTMLElement | null>(null);
  const rightPaneRef = useRef<HTMLElement | null>(null);

  // Single-flight coalescing preview queue so rapid slider drags never flood HTTP connections
  const previewInFlight = useRef(false);
  const pendingPreview = useRef<{ params: LabParameters; note?: string } | null>(null);

  const sim = useSimulation();
  const { setManualCartForce, pulseCart, pushLink, setReference } = sim;

  const drainPreviewQueue = useCallback(async () => {
    if (previewInFlight.current) return;
    previewInFlight.current = true;
    try {
      while (pendingPreview.current !== null) {
        const nextJob = pendingPreview.current;
        pendingPreview.current = null;
        try {
          const frame = await fetchPreview(nextJob.params);
          setPreviewFrame(frame);
          setUiError(null);
          if (nextJob.note) setStatusNote(nextJob.note);
        } catch (e: unknown) {
          setUiError(e instanceof Error ? e.message : String(e));
        }
      }
    } finally {
      previewInFlight.current = false;
    }
  }, []);

  const schedulePreview = useCallback(
    (nextParams: LabParameters, note?: string) => {
      pendingPreview.current = { params: nextParams, note };
      void drainPreviewQueue();
    },
    [drainPreviewQueue],
  );

  const loadFromServer = useCallback(async () => {
    try {
      setUiError(null);
      const [defs, meta] = await Promise.all([fetchDefaults(), fetchMetadata()]);
      setServerDefaults(structuredClone(defs));
      setMetadata(meta);
      setParameters(defs);
      setFinalTimeDraft(finalTimeText(defs.finalTime));
      const frame = await fetchPreview(defs);
      setPreviewFrame(frame);
      setStatusNote('Ready — 1.0x real-time server engine connected');
    } catch (e: unknown) {
      const msg = e instanceof Error ? e.message : String(e);
      setUiError(msg);
      setStatusNote('Cannot reach server');
    }
  }, []);

  useEffect(() => {
    void loadFromServer();
  }, [loadFromServer]);

  const applyEditedParameters = useCallback(
    (updater: (prev: LabParameters) => LabParameters, note?: string, needsServerPreview = true) => {
      setParameters((prev) => {
        if (!prev) return prev;
        const next = updater(prev);
        if (needsServerPreview) {
          schedulePreview(next, note);
        } else if (note) {
          setStatusNote(note);
        }
        return next;
      });
    },
    [schedulePreview],
  );

  const handlePlantChange = useCallback(
    (model: PlantModelKind) => {
      applyEditedParameters((p) => ({ ...p, plantModel: model }), 'Updated plant model');
    },
    [applyEditedParameters],
  );

  const handleSolverChange = useCallback(
    (solver: SolverKind) => {
      applyEditedParameters((p) => ({ ...p, solver }), 'Updated ODE solver', false);
    },
    [applyEditedParameters],
  );

  const handleControllerChange = useCallback(
    (controller: ControllerKind) => {
      applyEditedParameters((p) => ({ ...p, controller }), 'Updated active controller');
    },
    [applyEditedParameters],
  );

  const handleStepChange = useCallback(
    (stepSize: number) => {
      applyEditedParameters(
        (p) => {
          const minInterval = Math.max(0.01, stepSize);
          const multiples = Math.max(1, Math.round(minInterval / stepSize));
          const outputInterval = Number((multiples * stepSize).toFixed(6));
          const tsTarget = Math.min(0.05, Math.max(0.001, Math.max(p.sampleTime, stepSize)));
          const tsMultiples = Math.max(1, Math.round(tsTarget / stepSize));
          const sampleTime = Number(Math.min(0.05, tsMultiples * stepSize).toFixed(6));
          return { ...p, stepSize, sampleTime, outputInterval };
        },
        `Updated physics step dt = ${stepSize} s`,
      );
    },
    [applyEditedParameters],
  );

  const handleSampleTimeChange = useCallback(
    (sampleTime: number) => {
      applyEditedParameters(
        (p) => ({ ...p, sampleTime }),
        `Updated controller sample time Ts = ${sampleTime} s`,
      );
    },
    [applyEditedParameters],
  );

  const handleToggleSeparateControllerPlant = useCallback(
    (enabled: boolean) => {
      applyEditedParameters(
        (p) => ({
          ...p,
          controllerPlantParameters: enabled ? { ...p.plantParameters } : null,
        }),
        enabled
          ? 'Enabled separate controller plant model (model mismatch)'
          : 'Controller now uses simulated plant parameters',
      );
    },
    [applyEditedParameters],
  );

  const handleUpdateControllerPlantParam = useCallback(
    (key: string, value: number) => {
      applyEditedParameters((p) => {
        const base = p.controllerPlantParameters ?? { ...p.plantParameters };
        const nextPlant = { ...base, [key]: value };
        if (key === 'L1' && nextPlant['l1'] > value) nextPlant['l1'] = value;
        if (key === 'L2' && nextPlant['l2'] > value) nextPlant['l2'] = value;
        if (key === 'l1' && value > nextPlant['L1']) nextPlant['l1'] = nextPlant['L1'];
        if (key === 'l2' && value > nextPlant['L2']) nextPlant['l2'] = nextPlant['L2'];
        return { ...p, controllerPlantParameters: nextPlant };
      });
    },
    [applyEditedParameters],
  );

  const handleCopyPlantToControllerModel = useCallback(() => {
    applyEditedParameters(
      (p) => ({ ...p, controllerPlantParameters: { ...p.plantParameters } }),
      'Copied simulated plant parameters into controller model',
    );
  }, [applyEditedParameters]);

  // An empty T_final (or 0) means a live run that goes on until Stop (DLS.P.9).
  const commitFinalTime = (raw: string) => {
    setFinalTimeDraft(raw);
    const parsed = raw.trim() === '' ? 0 : Number(raw.replace(',', '.'));
    if (Number.isFinite(parsed)) {
      applyEditedParameters((p) => ({ ...p, finalTime: parsed }));
    }
  };

  const handleUpdatePlantParam = useCallback(
    (key: string, value: number) => {
      applyEditedParameters((p) => {
        const nextPlant = { ...p.plantParameters, [key]: value };
        if (key === 'L1' && nextPlant['l1'] > value) nextPlant['l1'] = value;
        if (key === 'L2' && nextPlant['l2'] > value) nextPlant['l2'] = value;
        if (key === 'l1' && value > nextPlant['L1']) nextPlant['l1'] = nextPlant['L1'];
        if (key === 'l2' && value > nextPlant['L2']) nextPlant['l2'] = nextPlant['L2'];
        if (key === 'xlim') {
          // A shorter track pulls the initial cart position and the set point inside it.
          const clampX = (x: number) => Math.max(-value, Math.min(value, x));
          return { ...p, plantParameters: nextPlant, initialX: clampX(p.initialX), reference: clampX(p.reference) };
        }
        return { ...p, plantParameters: nextPlant };
      });
    },
    [applyEditedParameters],
  );

  const handleResetPlantDefaults = useCallback(() => {
    if (!serverDefaults) return;
    applyEditedParameters(
      (p) => ({ ...p, plantParameters: { ...serverDefaults.plantParameters } }),
      'Restored default plant parameters',
    );
  }, [applyEditedParameters, serverDefaults]);

  const handleUpdateControllerParam = useCallback(
    (key: string, value: number) => {
      applyEditedParameters((p) => {
        if (p.controller === 0) {
          return { ...p, lqrParameters: { ...p.lqrParameters, [key]: value } };
        }
        if (p.controller === 1) {
          return { ...p, cascadePidParameters: { ...p.cascadePidParameters, [key]: value } };
        }
        if (p.controller === 2) {
          return { ...p, swingUpParameters: { ...p.swingUpParameters, [key]: value } };
        }
        return p;
      });
    },
    [applyEditedParameters],
  );

  const handleAutoCalculateController = useCallback(async () => {
    if (!parameters) return;
    try {
      const res = await requestAutoCalculate(parameters);
      setParameters(res.parameters);
      if (res.frame) setPreviewFrame(res.frame);
      setUiError(null);
      setStatusNote('Auto-calculated optimal controller parameters on server');
    } catch (e: unknown) {
      setUiError(e instanceof Error ? e.message : String(e));
    }
  }, [parameters]);

  const handleResetControllerDefaults = useCallback(() => {
    if (!serverDefaults) return;
    applyEditedParameters((p) => {
      if (p.controller === 0) return { ...p, lqrParameters: { ...serverDefaults.lqrParameters } };
      if (p.controller === 1)
        return { ...p, cascadePidParameters: { ...serverDefaults.cascadePidParameters } };
      if (p.controller === 2)
        return { ...p, swingUpParameters: { ...serverDefaults.swingUpParameters } };
      return p;
    }, 'Restored controller parameters to defaults');
  }, [applyEditedParameters, serverDefaults]);

  const handleUpdateInitialState = useCallback(
    (initialX: number, initialTheta1: number, initialTheta2: number) => {
      // SVG rig renders initialX/initialTheta1/initialTheta2 immediately at 0 ms lag;
      // server preview is only needed if Swing-Up Supervisor is active (to refresh initial V/c_sat).
      setParameters((prev) => {
        if (!prev) return prev;
        const next: LabParameters = {
          ...prev,
          initialX: Math.max(-trackHalfLength(prev), Math.min(trackHalfLength(prev), initialX)),
          initialTheta1,
          initialTheta2,
        };
        if (next.controller === 2) {
          schedulePreview(next);
        }
        return next;
      });
    },
    [schedulePreview],
  );

  const handleUpdateReference = useCallback(
    (xRef: number) => {
      const xlim = parameters ? trackHalfLength(parameters) : 1.8;
      const clamped = Math.max(-xlim, Math.min(xlim, xRef));
      setParameters((prev) => {
        if (!prev) return prev;
        const next = { ...prev, reference: clamped };
        if (sim.status !== 'running' && sim.status !== 'paused' && next.controller === 2) {
          schedulePreview(next);
        }
        return next;
      });
      if (sim.status === 'running' || sim.status === 'paused') {
        void setReference(clamped);
        setStatusNote(`Live cart reference updated: x_ref = ${clamped.toFixed(2)} m`);
      }
    },
    [parameters, schedulePreview, setReference, sim.status],
  );

  const handleSetManualCartForce = useCallback(
    (f: number) => {
      void setManualCartForce(f);
      setStatusNote(
        f === 0
          ? 'Cleared continuous manual cart force'
          : `Continuous cart force queued: ${f.toFixed(2)} N`,
      );
    },
    [setManualCartForce],
  );

  const handlePulseCart = useCallback(
    (f: number, d: number) => {
      void pulseCart(f, d);
      setStatusNote(`Momentary cart pulse queued: ${f.toFixed(2)} N, ${d.toFixed(3)} s`);
    },
    [pulseCart],
  );

  const handlePushLink = useCallback(
    (target: DisturbanceTarget, f: number, d: number) => {
      void pushLink(target, f, d);
      const tName = target === 0 ? 'LowerLinkTip' : 'UpperLinkTip';
      setStatusNote(`Link push queued: ${tName}, ${f.toFixed(2)} N, ${d.toFixed(3)} s`);
    },
    [pushLink],
  );

  const startResizeSidebar = useCallback((e: ReactMouseEvent<HTMLDivElement>) => {
    e.preventDefault();
    const onMove = (ev: MouseEvent) => {
      const mainEl = mainRef.current;
      const leftOffset = mainEl ? mainEl.getBoundingClientRect().left : 0;
      const maxSidebar = mainEl ? Math.min(680, mainEl.clientWidth - 360) : 620;
      const next = Math.max(240, Math.min(maxSidebar, ev.clientX - leftOffset));
      setSidebarWidth(next);
    };
    const onUp = () => {
      window.removeEventListener('mousemove', onMove);
      window.removeEventListener('mouseup', onUp);
      document.body.style.cursor = '';
    };
    document.body.style.cursor = 'col-resize';
    window.addEventListener('mousemove', onMove);
    window.addEventListener('mouseup', onUp);
  }, []);

  const startResizeRightSplit = useCallback((e: ReactMouseEvent<HTMLDivElement>) => {
    e.preventDefault();
    const onMove = (ev: MouseEvent) => {
      const pane = rightPaneRef.current;
      if (!pane) return;
      const rect = pane.getBoundingClientRect();
      const minPx = 140;
      const clampedY = Math.max(minPx, Math.min(rect.height - minPx, ev.clientY - rect.top));
      setVisualizerRatio(clampedY / rect.height);
    };
    const onUp = () => {
      window.removeEventListener('mousemove', onMove);
      window.removeEventListener('mouseup', onUp);
      document.body.style.cursor = '';
    };
    document.body.style.cursor = 'row-resize';
    window.addEventListener('mousemove', onMove);
    window.addEventListener('mouseup', onUp);
  }, []);

  // Transport controls
  const handlePlayPauseResume = async () => {
    if (!parameters) return;
    if (sim.status === 'running') {
      await sim.pause();
      setStatusNote('Paused — wall-clock pause timer active');
    } else if (sim.status === 'paused') {
      await sim.resume();
      setStatusNote('Resumed live 1.0x simulation');
    } else {
      setUiError(null);
      setStatusNote('Running 1.0x real-time simulation on C# server...');
      await sim.start(parameters);
    }
  };

  const handleReset = async () => {
    await sim.stop();
    if (parameters) {
      schedulePreview(parameters, 'Reset to initial state (zero velocities); Play to simulate');
    }
  };

  const handleSaveJson = () => {
    if (!parameters) return;
    const blob = new Blob([JSON.stringify(parameters, null, 2)], { type: 'application/json' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = 'diplabsim-parameters.json';
    a.click();
    URL.revokeObjectURL(url);
    setStatusNote('Saved parameters to diplabsim-parameters.json');
  };

  const handleExportCsv = async () => {
    try {
      const csv = await sim.exportCsv();
      const blob = new Blob([csv], { type: 'text/csv;charset=utf-8' });
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url;
      a.download = 'diplabsim-run.csv';
      a.click();
      URL.revokeObjectURL(url);
      setStatusNote('Exported logged signals to diplabsim-run.csv');
    } catch (e: unknown) {
      setUiError(e instanceof Error ? e.message : 'Failed to export CSV.');
    }
  };

  const handleLoadScenarioFile = async (file: File) => {
    if (!parameters) return;
    try {
      const text = await file.text();
      const loaded = JSON.parse(text) as SimulationScenario;
      const next: LabParameters = { ...parameters, scenario: loaded };
      const frame = await fetchPreview(next);
      setParameters(next);
      setPreviewFrame(frame);
      setUiError(null);
      setStatusNote(`Loaded scenario: ${loaded.name ?? file.name} (${loaded.events?.length ?? 0} events)`);
    } catch (e: unknown) {
      const msg = e instanceof Error ? e.message : 'Invalid scenario JSON file.';
      setUiError(`Scenario file refused: ${msg}`);
      setStatusNote('Scenario file refused by server validation');
    }
  };

  const handleLoadSampleS7Scenario = useCallback(() => {
    const s7: SimulationScenario = {
      formatVersion: 1,
      name: 'S7 — Reference Determinism & Pulse Scenario',
      description: 't=3 s: ref +0.5 m; t=7 s: upper +1 N (0.1 s); t=9 s: upper +1 N (1 ms); t=10 s: ref 0 m.',
      events: [
        { time: 3.0, kind: 'setReference', value: 0.5 },
        { time: 7.0, kind: 'pushLink', value: 1.0, duration: 0.1, target: 1 },
        { time: 9.0, kind: 'pushLink', value: 1.0, duration: 0.001, target: 1 },
        { time: 10.0, kind: 'setReference', value: 0.0 },
      ],
    };
    applyEditedParameters((p) => ({ ...p, scenario: s7 }), `Loaded scenario: ${s7.name}`);
  }, [applyEditedParameters]);

  const handleClearScenario = useCallback(() => {
    applyEditedParameters((p) => ({ ...p, scenario: null }), 'Cleared loaded scenario');
  }, [applyEditedParameters]);

  const handleLoadJsonFile = async (file: File) => {
    try {
      const text = await file.text();
      const loaded = JSON.parse(text) as LabParameters;
      await sim.stop();
      const frame = await fetchPreview(loaded);
      setParameters(loaded);
      setFinalTimeDraft(finalTimeText(loaded.finalTime));
      setPreviewFrame(frame);
      setUiError(null);
      setStatusNote(`Loaded and server-verified ${file.name}`);
    } catch (e: unknown) {
      const msg = e instanceof Error ? e.message : 'Invalid parameter JSON file.';
      setUiError(`Parameter file refused: ${msg}`);
      setStatusNote('Parameter file refused by server validation');
    }
  };

  if (!parameters || !metadata) {
    return (
      <div className="h-screen w-screen flex flex-col items-center justify-center bg-[#0D0E15] text-[#F1F5F9] p-6">
        <div className="max-w-lg w-full bg-[#161824] border border-[#2A2F45] rounded-lg p-6 shadow-2xl">
          <div className="text-lg font-bold text-[#00D2FF] mb-1">DipLabSim — Web Laboratory</div>
          <div className="text-xs text-[#94A3B8] mb-4">
            KON 445E Double Inverted Pendulum on a Cart Simulator
          </div>
          {uiError || sim.error ? (
            <div className="p-3 mb-4 rounded border border-[#EF4444] bg-[#2B1218] text-xs text-[#FCA5A5] leading-relaxed">
              {uiError ?? sim.error}
            </div>
          ) : (
            <div className="text-xs text-[#94A3B8] mb-4">
              Fetching defaults and model descriptors from http://localhost:5063...
            </div>
          )}
          <button
            type="button"
            onClick={() => void loadFromServer()}
            className="px-4 py-2 text-xs font-semibold rounded border border-[#00D2FF] bg-[#0A3C55] text-[#00D2FF] hover:bg-[#115070] cursor-pointer"
          >
            ↻ Retry Connection to Server
          </button>
        </div>
      </div>
    );
  }

  const isRunning = sim.status === 'running';
  const isPaused = sim.status === 'paused';
  const isConfigLocked = isRunning || isPaused;
  const isIdlePreview = sim.status === 'idle' && sim.frameCount === 0;

  const displayFrame: Frame | null = isIdlePreview ? previewFrame : (sim.latest ?? previewFrame);

  const shownTime = isIdlePreview ? 0 : (displayFrame?.time ?? 0);
  const shownX = isIdlePreview ? parameters.initialX : (displayFrame?.x ?? parameters.initialX);
  const shownTheta1 = isIdlePreview
    ? parameters.initialTheta1
    : (displayFrame?.theta1 ?? parameters.initialTheta1);
  const shownTheta2 = isIdlePreview
    ? parameters.initialTheta2
    : (displayFrame?.theta2 ?? parameters.initialTheta2);
  const shownControl = isIdlePreview ? 0 : (displayFrame?.control ?? 0);

  const selectedControllerOption =
    metadata.controllers.find((c) => c.value === parameters.controller) ?? metadata.controllers[0];

  const activeError = uiError ?? sim.error;
  const isLinksLost = !isIdlePreview && displayFrame?.runState === 5;

  const badgeConfig = activeError
    ? { bg: '#3B1219', fg: '#EF4444', text: '⚠ FAULT' }
    : isLinksLost
      ? { bg: '#3B1219', fg: '#EF4444', text: '⚠ LINKS LOST' }
      : isRunning
        ? { bg: '#0A3C2A', fg: '#10B981', text: '▶ RUNNING' }
        : isPaused
          ? { bg: '#382800', fg: '#FF9E00', text: '⏸ PAUSED' }
          : sim.status === 'finished'
            ? { bg: '#0A3C55', fg: '#00D2FF', text: '✓ COMPLETE' }
            : { bg: '#382800', fg: '#FF9E00', text: '⏹ READY' };

  const bottomStatusText = activeError
    ? activeError
    : isLinksLost
      ? 'Links lost (|θ| > 30°) — cart force switched off (u = 0 N). Press Reset to restart.'
      : sim.status === 'finished'
        ? `Simulation completed at t = ${shownTime.toFixed(2)} s`
        : statusNote;

  return (
    <div className="h-screen w-screen flex flex-col bg-[#0D0E15] text-[#F1F5F9] overflow-hidden">
      {/* 1. TOP TRANSPORT & SELECTION BAR */}
      <header className="bg-[#161824] border-b border-[#2A2F45] px-3 py-2 flex flex-wrap items-center justify-between gap-y-2 shrink-0">
        <div className="flex flex-wrap items-center gap-x-3 gap-y-1.5">
          <div className="flex items-center mr-2">
            <span
              className="w-2.5 h-2.5 rounded-full mr-2 shrink-0"
              style={{
                backgroundColor:
                  sim.connectionState !== 'connected'
                    ? '#EF4444'
                    : isRunning
                      ? '#10B981'
                      : '#FF9E00',
              }}
            />
            <div className="flex flex-col leading-tight">
              <span className="font-bold text-[15px] text-[#00D2FF]">DipLabSim</span>
              <span className="text-[9px] font-semibold text-[#64748B]">DIPC LAB SIMULATOR</span>
            </div>
          </div>

          <div className="flex items-center">
            <span className="text-xs text-[#94A3B8] mr-1.5">Plant:</span>
            <select
              disabled={isConfigLocked}
              value={parameters.plantModel}
              onChange={(e) => handlePlantChange(Number(e.target.value) as PlantModelKind)}
              className="w-[180px] px-2.5 py-1.5 text-xs bg-[#202438] text-[#F1F5F9] border border-[#2A2F45] rounded focus:outline-none focus:border-[#00D2FF] disabled:opacity-50"
            >
              {metadata.plants.map((p) => (
                <option key={p.value} value={p.value} className="bg-[#181B2B]">
                  {p.name}
                </option>
              ))}
            </select>
            <HelpBadge text={metadata.help.plantOverview} />
          </div>

          <div className="flex items-center">
            <span className="text-xs text-[#94A3B8] mr-1.5">Controller:</span>
            <select
              disabled={isConfigLocked}
              value={parameters.controller}
              onChange={(e) => handleControllerChange(Number(e.target.value) as ControllerKind)}
              className="w-[240px] px-2.5 py-1.5 text-xs bg-[#202438] text-[#F1F5F9] border border-[#2A2F45] rounded focus:outline-none focus:border-[#00D2FF] disabled:opacity-50"
            >
              {metadata.controllers.map((c) => (
                <option key={c.value} value={c.value} className="bg-[#181B2B]">
                  {c.name}
                </option>
              ))}
            </select>
            <HelpBadge text={metadata.help.controllerOverview} />
          </div>

          <div className="flex items-center">
            <span className="text-xs text-[#94A3B8] mr-1.5">Solver:</span>
            <select
              disabled={isConfigLocked}
              value={parameters.solver}
              onChange={(e) => handleSolverChange(Number(e.target.value) as SolverKind)}
              className="w-[185px] px-2.5 py-1.5 text-xs bg-[#202438] text-[#F1F5F9] border border-[#2A2F45] rounded focus:outline-none focus:border-[#00D2FF] disabled:opacity-50"
            >
              {metadata.solvers.map((s) => (
                <option key={s.value} value={s.value} className="bg-[#181B2B]">
                  {s.name}
                </option>
              ))}
            </select>
            <HelpBadge text={metadata.help.solver} />
          </div>

          <div className="flex items-center">
            <span className="text-xs text-[#94A3B8] mr-1.5">dt [s]:</span>
            <select
              disabled={isConfigLocked}
              value={parameters.stepSize}
              onChange={(e) => handleStepChange(Number(e.target.value))}
              className="w-[78px] px-2 py-1.5 text-xs font-mono bg-[#202438] text-[#F1F5F9] border border-[#2A2F45] rounded focus:outline-none focus:border-[#00D2FF] disabled:opacity-50"
            >
              {metadata.availableSteps.map((dt) => (
                <option key={dt} value={dt} className="bg-[#181B2B]">
                  {dt}
                </option>
              ))}
            </select>
            <HelpBadge text={metadata.help.timeStep} />
          </div>

          <div className="flex items-center">
            <span className="text-xs text-[#94A3B8] mr-1.5">Ts [s]:</span>
            <DecimalInput
              disabled={isConfigLocked}
              value={parameters.sampleTime}
              onChange={handleSampleTimeChange}
              className="w-[68px] px-2 py-1 text-right text-xs font-mono bg-[#202438] text-[#F1F5F9] border border-[#2A2F45] rounded focus:outline-none focus:border-[#00D2FF] disabled:opacity-50"
            />
            <HelpBadge text={metadata.help.sampleTime} />
          </div>

          <div className="flex items-center">
            <span className="text-xs text-[#94A3B8] mr-1.5">T_final [s]:</span>
            <input
              type="text"
              inputMode="decimal"
              disabled={isConfigLocked}
              placeholder="∞"
              title="Empty or 0: run until Stop"
              value={finalTimeDraft}
              onChange={(e) => commitFinalTime(e.target.value)}
              onBlur={() => setFinalTimeDraft(finalTimeText(parameters.finalTime))}
              className="w-[68px] px-2 py-1 text-right text-xs font-mono bg-[#202438] text-[#F1F5F9] border border-[#2A2F45] rounded focus:outline-none focus:border-[#00D2FF] disabled:opacity-50"
            />
            <HelpBadge text={metadata.help.finalTime} />
          </div>

          <div className="flex items-center gap-1.5 ml-1">
            <button
              type="button"
              onClick={() => void handlePlayPauseResume()}
              className={`min-w-[88px] px-3 py-1.5 text-xs font-semibold rounded border transition-colors cursor-pointer ${
                isRunning
                  ? 'bg-[#382800] border-[#FF9E00] text-[#FF9E00] hover:bg-[#4A3500]'
                  : 'bg-[#0A3C55] border-[#00D2FF] text-[#00D2FF] hover:bg-[#115070]'
              }`}
            >
              {isRunning ? '⏸ Pause' : isPaused ? '▶ Resume' : '▶ Play'}
            </button>
            <button
              type="button"
              onClick={() => void handleReset()}
              title="Stop active run and reset to initial state with zero velocities"
              className="min-w-[76px] px-3 py-1.5 text-xs font-semibold rounded border border-[#2A2F45] bg-[#22273D] text-[#F1F5F9] hover:bg-[#2F3654] hover:border-[#00D2FF] cursor-pointer"
            >
              ⏮ Reset
            </button>
            <HelpBadge text={metadata.help.playReset} />
          </div>
        </div>

        <div className="flex items-center gap-1.5">
          <span className="px-2 py-1 text-[11px] font-mono font-semibold rounded border border-[#2A2F45] bg-[#1C1F30] text-[#94A3B8]">
            1.0x Real-Time
          </span>
          <button
            type="button"
            onClick={handleSaveJson}
            className="px-2.5 py-1.5 text-xs font-semibold rounded border border-[#2A2F45] bg-[#22273D] text-[#F1F5F9] hover:bg-[#2F3654] hover:border-[#00D2FF] cursor-pointer"
          >
            💾 Save
          </button>
          <button
            type="button"
            disabled={isConfigLocked}
            onClick={() => fileInputRef.current?.click()}
            className="px-2.5 py-1.5 text-xs font-semibold rounded border border-[#2A2F45] bg-[#22273D] text-[#F1F5F9] hover:bg-[#2F3654] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer"
          >
            📂 Load
          </button>
          <button
            type="button"
            disabled={isRunning || sim.frameCount === 0}
            onClick={() => void handleExportCsv()}
            title="Export logged run signals as SI-unit CSV (pause or complete run first)"
            className="px-2.5 py-1.5 text-xs font-semibold rounded border border-[#2A2F45] bg-[#22273D] text-[#F1F5F9] hover:bg-[#2F3654] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer"
          >
            📊 CSV
          </button>
          <input
            ref={fileInputRef}
            type="file"
            accept=".json,application/json"
            className="hidden"
            onChange={(e) => {
              const file = e.target.files?.[0];
              if (file) void handleLoadJsonFile(file);
              e.target.value = '';
            }}
          />
          <HelpBadge text={metadata.help.saveLoad} />
        </div>
      </header>

      {activeError && (
        <div className="bg-[#2B1218] border-b border-[#EF4444] px-3 py-1.5 flex items-center justify-between text-xs text-[#FCA5A5] shrink-0">
          <span>
            <strong className="text-[#EF4444] mr-1.5">Server Alert:</strong>
            {activeError}
          </span>
          <button
            type="button"
            onClick={() => {
              setUiError(null);
              sim.clearError();
            }}
            className="ml-4 px-2 py-0.5 rounded border border-[#EF4444] text-[#FCA5A5] hover:bg-[#3B1820] cursor-pointer"
          >
            Dismiss
          </button>
        </div>
      )}

      {/* 2. MAIN WORKSPACE */}
      <main ref={mainRef} className="flex-1 flex min-h-0 overflow-hidden">
        <aside style={{ width: `${sidebarWidth}px` }} className="h-full shrink-0">
          <SidebarPanel
            parameters={parameters}
            metadata={metadata}
            appliedManualForce={isIdlePreview ? 0 : (displayFrame?.manualCartForce ?? 0)}
            appliedDisturbance={isIdlePreview ? 0 : (displayFrame?.disturbanceForce ?? 0)}
            gainsSummary={displayFrame?.gainsSummary ?? 'Ready'}
            openLoopPolesSummary={displayFrame?.openLoopPolesSummary ?? ''}
            status={sim.status}
            onUpdatePlantParam={handleUpdatePlantParam}
            onResetPlantDefaults={handleResetPlantDefaults}
            onUpdateControllerParam={handleUpdateControllerParam}
            onAutoCalculateController={handleAutoCalculateController}
            onResetControllerDefaults={handleResetControllerDefaults}
            onToggleSeparateControllerPlant={handleToggleSeparateControllerPlant}
            onUpdateControllerPlantParam={handleUpdateControllerPlantParam}
            onCopyPlantToControllerModel={handleCopyPlantToControllerModel}
            onUpdateInitialState={handleUpdateInitialState}
            onUpdateReference={handleUpdateReference}
            onSetManualCartForce={handleSetManualCartForce}
            onPulseCart={handlePulseCart}
            onPushLink={handlePushLink}
            onLoadScenarioFile={handleLoadScenarioFile}
            onLoadSampleS7Scenario={handleLoadSampleS7Scenario}
            onClearScenario={handleClearScenario}
          />
        </aside>

        {/* Draggable Vertical Splitter (Configure Sidebar <-> Right Workspace) */}
        <div
          title="Drag to resize Configure panel (double-click to reset)"
          onMouseDown={startResizeSidebar}
          onDoubleClick={() => setSidebarWidth(380)}
          className="w-1.5 bg-[#1C1F30] hover:bg-[#00D2FF] active:bg-[#00D2FF] cursor-col-resize shrink-0 transition-colors flex items-center justify-center group"
        >
          <div className="w-[2px] h-8 rounded bg-[#3E4668] group-hover:bg-[#0D0E15]" />
        </div>

        <section
          ref={rightPaneRef}
          className="flex-1 flex flex-col min-w-[340px] min-h-0 overflow-hidden"
        >
          <div
            style={{ height: `${(visualizerRatio * 100).toFixed(2)}%` }}
            className="min-h-[140px] overflow-hidden shrink-0"
          >
            <PendulumCanvas
              frame={displayFrame}
              isIdlePreview={isIdlePreview}
              previewX={parameters.initialX}
              previewTheta1={parameters.initialTheta1}
              previewTheta2={parameters.initialTheta2}
              previewL1={parameters.plantParameters['L1'] ?? 0.5}
              previewL2={parameters.plantParameters['L2'] ?? 0.75}
              trackHalfLength={parameters.plantParameters['xlim'] ?? 1.8}
              previewReference={parameters.controller === 3 ? null : parameters.reference}
              controllerName={selectedControllerOption?.name ?? 'DIPC TELEMETRY'}
              isSwingUpSupervisor={parameters.controller === 2}
            />
          </div>

          {/* Draggable Horizontal Splitter (Pendulum Visualizer <-> Graphs) */}
          <div
            title="Drag to resize Pendulum Visualizer and Graphs (double-click to reset)"
            onMouseDown={startResizeRightSplit}
            onDoubleClick={() => setVisualizerRatio(0.64)}
            className="h-1.5 bg-[#1C1F30] hover:bg-[#00D2FF] active:bg-[#00D2FF] cursor-row-resize shrink-0 transition-colors flex items-center justify-center group"
          >
            <div className="h-[2px] w-8 rounded bg-[#3E4668] group-hover:bg-[#0D0E15]" />
          </div>

          <div className="flex-1 min-h-[140px] overflow-hidden">
            <TelemetryScope
              framesRef={sim.frames}
              frameCount={sim.frameCount}
              finalTime={parameters.finalTime}
              status={sim.status}
            />
          </div>
        </section>
      </main>

      {/* 3. BOTTOM STATUS BAR */}
      <footer className="h-[30px] bg-[#1C1F30] border-t border-[#2A2F45] px-3 flex items-center justify-between text-[11px] shrink-0">
        <div className="flex items-center min-w-0 mr-4">
          <span
            style={{ backgroundColor: badgeConfig.bg, color: badgeConfig.fg }}
            className="px-1.5 py-0.5 rounded text-[10px] font-bold mr-2.5 shrink-0"
          >
            {badgeConfig.text}
          </span>
          <span className="text-[#94A3B8] truncate">{bottomStatusText}</span>
        </div>

        <div className="flex items-center gap-3.5 font-mono text-[11px] shrink-0">
          <span className="text-[#F1F5F9]">t = {shownTime.toFixed(2)} s</span>
          <span className="text-[#F1F5F9]">x = {formatSigned(shownX, 2)} m</span>
          <span className="text-[#00D2FF]">θ₁ = {formatSigned(shownTheta1, 2)} rad</span>
          <span className="text-[#FF9E00]">θ₂ = {formatSigned(shownTheta2, 2)} rad</span>
          <span className="text-[#94A3B8]">u = {formatSigned(shownControl, 2)} N</span>
        </div>
      </footer>
    </div>
  );
}
