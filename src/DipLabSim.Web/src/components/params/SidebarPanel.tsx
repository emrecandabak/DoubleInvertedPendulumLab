import { memo, useEffect, useRef, useState } from 'react';
import type {
  DisturbanceTarget,
  LabMetadata,
  LabParameters,
  ParameterDescriptor,
} from '../../types/lab';
import type { RunStatus } from '../../hooks/useSimulation';
import { HelpBadge } from './HelpBadge';
import { DecimalInput } from './DecimalInput';
import { ParameterRow } from './ParameterRow';

type TabKey = 'plant' | 'controller' | 'initial' | 'forces';

interface SidebarPanelProps {
  parameters: LabParameters;
  metadata: LabMetadata;
  appliedManualForce: number;
  appliedDisturbance: number;
  gainsSummary: string;
  openLoopPolesSummary: string;
  status: RunStatus;
  onUpdatePlantParam: (key: string, value: number) => void;
  onResetPlantDefaults: () => void;
  onUpdateControllerParam: (key: string, value: number) => void;
  onAutoCalculateController: () => void;
  onResetControllerDefaults: () => void;
  onToggleSeparateControllerPlant: (enabled: boolean) => void;
  onUpdateControllerPlantParam: (key: string, value: number) => void;
  onCopyPlantToControllerModel: () => void;
  onUpdateInitialState: (x: number, theta1: number, theta2: number) => void;
  onUpdateReference: (xRef: number) => void;
  onSetManualCartForce: (force: number) => void;
  onPulseCart: (force: number, duration: number) => void;
  onPushLink: (target: DisturbanceTarget, force: number, duration: number) => void;
  onLoadScenarioFile: (file: File) => void;
  onLoadSampleS7Scenario: () => void;
  onClearScenario: () => void;
}

function groupByCategory(descriptors: ParameterDescriptor[]): Array<[string, ParameterDescriptor[]]> {
  const map = new Map<string, ParameterDescriptor[]>();
  for (const d of descriptors) {
    const bucket = map.get(d.category);
    if (bucket) bucket.push(d);
    else map.set(d.category, [d]);
  }
  return Array.from(map.entries());
}

function formatSigned(v: number, digits: number): string {
  if (!Number.isFinite(v)) return 'NaN';
  const sign = v > 0 ? '+' : v < 0 ? '-' : ' ';
  return `${sign}${Math.abs(v).toFixed(digits)}`;
}

export const SidebarPanel = memo(function SidebarPanel({
  parameters,
  metadata,
  appliedManualForce,
  appliedDisturbance,
  gainsSummary,
  openLoopPolesSummary,
  status,
  onUpdatePlantParam,
  onResetPlantDefaults,
  onUpdateControllerParam,
  onAutoCalculateController,
  onResetControllerDefaults,
  onToggleSeparateControllerPlant,
  onUpdateControllerPlantParam,
  onCopyPlantToControllerModel,
  onUpdateInitialState,
  onUpdateReference,
  onSetManualCartForce,
  onPulseCart,
  onPushLink,
  onLoadScenarioFile,
  onLoadSampleS7Scenario,
  onClearScenario,
}: SidebarPanelProps) {
  const [activeTab, setActiveTab] = useState<TabKey>('plant');
  const scenarioInputRef = useRef<HTMLInputElement | null>(null);

  const [cartForceMag, setCartForceMag] = useState<number>(5.0);
  const [cartPulseDuration, setCartPulseDuration] = useState<number>(0.1);
  const [disturbanceTarget, setDisturbanceTarget] = useState<DisturbanceTarget>(1);
  const [pushMagnitude, setPushMagnitude] = useState<number>(2.0);
  const [pushDuration, setPushDuration] = useState<number>(0.1);

  const isRunning = status === 'running';
  const isConfigLocked = status === 'running' || status === 'paused';

  const currentPlantOption =
    metadata.plants.find((p) => p.value === parameters.plantModel) ?? metadata.plants[0];
  const currentControllerOption =
    metadata.controllers.find((c) => c.value === parameters.controller) ?? metadata.controllers[0];

  const activeControllerDescriptors: ParameterDescriptor[] =
    parameters.controller === 0
      ? metadata.lqrDescriptors
      : parameters.controller === 1
        ? metadata.cascadePidDescriptors
        : parameters.controller === 2
          ? metadata.swingUpDescriptors
          : [];

  const activeControllerValues: Record<string, number> =
    parameters.controller === 0
      ? parameters.lqrParameters
      : parameters.controller === 1
        ? parameters.cascadePidParameters
        : parameters.controller === 2
          ? parameters.swingUpParameters
          : {};

  const hasControllerParams = activeControllerDescriptors.length > 0;
  const plantGroups = groupByCategory(metadata.plantDescriptors);
  const controllerGroups = groupByCategory(activeControllerDescriptors);

  // Display unit conversion only (radians -> degrees)
  // Rig limits (plant parameters, DLS-REQ Table 2): track half length and actuator force limit.
  const xlim = parameters.plantParameters['xlim'] ?? 1.8;
  const umax = parameters.plantParameters['umax'] ?? 80;
  // A lower actuator limit also lowers the cart force the buttons will ask for (DLS.F.8).
  useEffect(() => {
    setCartForceMag((f) => Math.min(f, umax));
  }, [umax]);
  const theta1Deg = (parameters.initialTheta1 * 180.0) / Math.PI;
  const theta2Deg = (parameters.initialTheta2 * 180.0) / Math.PI;

  const tabButton = (key: TabKey, label: string) => {
    const selected = activeTab === key;
    return (
      <button
        key={key}
        type="button"
        onClick={() => setActiveTab(key)}
        className={`px-3.5 py-2 text-xs font-semibold border-b-2 transition-colors cursor-pointer ${
          selected
            ? 'bg-[#22283D] border-[#00D2FF] text-[#00D2FF]'
            : 'bg-[#161824] border-[#252A3D] text-[#94A3B8] hover:bg-[#1E2235] hover:text-[#F1F5F9]'
        }`}
      >
        {label}
      </button>
    );
  };

  return (
    <div className="h-full flex flex-col bg-[#161824] border-r border-[#2A2F45] overflow-hidden">
      {/* Tab Strip */}
      <div className="flex border-b border-[#2A2F45] bg-[#161824] shrink-0">
        {tabButton('plant', 'Plant')}
        {tabButton('controller', 'Controller')}
        {tabButton('initial', 'Initial State')}
        {tabButton('forces', 'Forces')}
      </div>

      {/* TAB 1: PLANT */}
      {activeTab === 'plant' && (
        <div className="flex-1 flex flex-col overflow-hidden">
          <div className="bg-[#11131E] px-3 py-2.5 border-b border-[#2A2F45] shrink-0">
            <div className="flex items-center">
              <span className="text-[13px] font-bold text-[#00D2FF]">{currentPlantOption?.name}</span>
              <HelpBadge text={metadata.help.plantParameters} />
            </div>
            <p className="text-[11px] text-[#94A3B8] mt-1 mb-1.5 leading-snug">
              {currentPlantOption?.description}
            </p>
            {openLoopPolesSummary && (
              <div className="mb-2 bg-[#161928] border border-[#232942] rounded px-2 py-1.5 font-mono text-[10.5px] text-[#00D2FF] break-words">
                {openLoopPolesSummary}
              </div>
            )}
            <div className="flex items-center">
              <button
                type="button"
                disabled={isConfigLocked}
                onClick={onResetPlantDefaults}
                className="px-2.5 py-1 text-[11px] font-semibold rounded border border-[#2A2F45] bg-[#22273D] text-[#F1F5F9] hover:bg-[#2F3654] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer disabled:cursor-not-allowed"
              >
                ↺ Reset Parameters to Default
              </button>
              <HelpBadge text={metadata.help.resetPlantParameters} />
            </div>
          </div>

          <div className="flex-1 overflow-y-auto px-2 py-1.5">
            {plantGroups.map(([category, items]) => (
              <div key={category} className="mb-1">
                <div className="bg-[#1C2032] px-2 py-1 mt-2 mb-1 rounded border border-[#2A2F45]">
                  <span className="text-[11px] font-bold text-[#00D2FF]">{category}</span>
                </div>
                {items.map((desc) => {
                  const maxOverride =
                    desc.key === 'l1'
                      ? parameters.plantParameters['L1']
                      : desc.key === 'l2'
                        ? parameters.plantParameters['L2']
                        : undefined;
                  return (
                    <ParameterRow
                      key={desc.key}
                      descriptor={desc}
                      value={parameters.plantParameters[desc.key] ?? desc.defaultValue}
                      maxOverride={maxOverride}
                      disabled={isConfigLocked}
                      onChange={onUpdatePlantParam}
                    />
                  );
                })}
              </div>
            ))}
          </div>
        </div>
      )}

      {/* TAB 2: CONTROLLER */}
      {activeTab === 'controller' && (
        <div className="flex-1 flex flex-col overflow-hidden">
          <div className="bg-[#11131E] px-3 py-2.5 border-b border-[#2A2F45] shrink-0">
            <div className="flex items-center">
              <span className="text-[13px] font-bold text-[#00D2FF]">
                {currentControllerOption?.name}
              </span>
              <HelpBadge text={metadata.help.controllerOverview} />
            </div>
            <p className="text-[11px] text-[#94A3B8] mt-1 mb-1.5 leading-snug">
              {currentControllerOption?.description}
            </p>
            <div className="flex items-start gap-1 mb-2">
              <div className="flex-1 bg-[#161928] border border-[#232942] rounded px-2 py-1.5 font-mono text-[10.5px] text-[#FF9E00] break-words">
                {gainsSummary}
              </div>
              <div className="mt-1">
                <HelpBadge text={metadata.help.gainsSummary} />
              </div>
            </div>
            <div className="flex flex-wrap items-center gap-y-1">
              <button
                type="button"
                disabled={isConfigLocked || !hasControllerParams}
                onClick={onAutoCalculateController}
                className="px-2.5 py-1 text-[11px] font-semibold rounded border border-[#00D2FF] bg-[#0A3C55] text-[#00D2FF] hover:bg-[#115070] disabled:opacity-45 cursor-pointer disabled:cursor-not-allowed"
              >
                ⚡ Auto-Calculate for Model
              </button>
              <span className="mr-2.5">
                <HelpBadge text={metadata.help.autoCalculate} />
              </span>
              <button
                type="button"
                disabled={isConfigLocked || !hasControllerParams}
                onClick={onResetControllerDefaults}
                className="px-2.5 py-1 text-[11px] font-semibold rounded border border-[#2A2F45] bg-[#22273D] text-[#F1F5F9] hover:bg-[#2F3654] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer disabled:cursor-not-allowed"
              >
                ↺ Reset Defaults
              </button>
              <HelpBadge text={metadata.help.resetControllerDefaults} />
            </div>
          </div>

          <div className="flex-1 overflow-y-auto px-2 py-1.5">
            {!hasControllerParams && (
              <div className="p-3 mt-2 rounded border border-[#2A2F45] bg-[#141724] text-xs text-[#94A3B8]">
                Open-loop mode has no tunable feedback parameters (u = 0 N).
              </div>
            )}
            {controllerGroups.map(([category, items]) => (
              <div key={category} className="mb-1">
                <div className="bg-[#1C2032] px-2 py-1 mt-2 mb-1 rounded border border-[#2A2F45]">
                  <span className="text-[11px] font-bold text-[#FF9E00]">{category}</span>
                </div>
                {items.map((desc) => (
                  <ParameterRow
                    key={desc.key}
                    descriptor={desc}
                    value={activeControllerValues[desc.key] ?? desc.defaultValue}
                    disabled={isConfigLocked}
                    onChange={onUpdateControllerParam}
                  />
                ))}
              </div>
            ))}

            {/* Separate Controller-Side Plant Model (DLS.F.11, AT.9) */}
            <div className="mt-3 mb-2 p-2 rounded border border-[#2A2F45] bg-[#11131E]">
              <label className="flex items-center gap-2 text-[11px] font-semibold text-[#F1F5F9] cursor-pointer">
                <input
                  type="checkbox"
                  disabled={isConfigLocked}
                  checked={parameters.controllerPlantParameters !== null}
                  onChange={(e) => onToggleSeparateControllerPlant(e.target.checked)}
                />
                <span>Separate controller plant model (mismatch)</span>
              </label>
              {parameters.controllerPlantParameters !== null && (
                <button
                  type="button"
                  disabled={isConfigLocked}
                  onClick={onCopyPlantToControllerModel}
                  className="mt-2 px-2 py-1 text-[11px] font-semibold rounded border border-[#2A2F45] bg-[#22273D] text-[#F1F5F9] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer"
                >
                  Copy from Simulated Plant
                </button>
              )}
            </div>

            {parameters.controllerPlantParameters !== null &&
              plantGroups.map(([category, items]) => (
                <div key={`ctrl-plant-${category}`} className="mb-1">
                  <div className="bg-[#1C2032] px-2 py-1 mt-2 mb-1 rounded border border-[#2A2F45]">
                    <span className="text-[11px] font-bold text-[#00D2FF]">
                      Controller Model — {category}
                    </span>
                  </div>
                  {items.map((desc) => {
                    const cp = parameters.controllerPlantParameters!;
                    const maxOverride =
                      desc.key === 'l1'
                        ? cp['L1']
                        : desc.key === 'l2'
                          ? cp['L2']
                          : undefined;
                    return (
                      <ParameterRow
                        key={`ctrl-plant-${desc.key}`}
                        descriptor={desc}
                        value={cp[desc.key] ?? desc.defaultValue}
                        maxOverride={maxOverride}
                        disabled={isConfigLocked}
                        onChange={onUpdateControllerPlantParam}
                      />
                    );
                  })}
                </div>
              ))}
          </div>
        </div>
      )}

      {/* TAB 3: INITIAL STATE */}
      {activeTab === 'initial' && (
        <div className="flex-1 overflow-y-auto p-3">
          <div className="bg-[#11131E] p-2.5 rounded border border-[#2A2F45] mb-3">
            <div className="flex items-center mb-1">
              <span className="text-[11px] font-bold text-[#FF9E00]">
                INITIAL STATE CONFIGURATION
              </span>
              <HelpBadge text={metadata.help.initialState} />
            </div>
            <p className="text-[11px] text-[#94A3B8] leading-snug">
              Edit while idle/stopped. Reset restores these positions and zero velocities. Use
              Upright or Perturbed presets to test LQR and Cascade PID stabilization, and Hanging
              with the Swing-Up Supervisor.
            </p>
          </div>

          <div className="flex items-center mb-1.5">
            <span className="text-[11px] font-semibold text-[#94A3B8]">Quick Angle Presets:</span>
            <HelpBadge text={metadata.help.presets} />
          </div>
          <div className="flex flex-wrap gap-1.5 mb-4">
            <button
              type="button"
              disabled={isConfigLocked}
              onClick={() => onUpdateInitialState(0, 0, 0)}
              className="px-2.5 py-1 text-[11px] font-semibold rounded border border-[#2A2F45] bg-[#22273D] text-[#F1F5F9] hover:bg-[#2F3654] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer"
            >
              Upright (0, 0)
            </button>
            <button
              type="button"
              disabled={isConfigLocked}
              onClick={() => onUpdateInitialState(0, Math.PI, Math.PI)}
              className="px-2.5 py-1 text-[11px] font-semibold rounded border border-[#2A2F45] bg-[#22273D] text-[#F1F5F9] hover:bg-[#2F3654] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer"
            >
              Hanging (π, π)
            </button>
            <button
              type="button"
              disabled={isConfigLocked}
              onClick={() => onUpdateInitialState(0, 0.05, -0.03)}
              className="px-2.5 py-1 text-[11px] font-semibold rounded border border-[#2A2F45] bg-[#22273D] text-[#F1F5F9] hover:bg-[#2F3654] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer"
            >
              Perturbed
            </button>
            <button
              type="button"
              disabled={isConfigLocked}
              onClick={() => onUpdateInitialState(0, 0, 0)}
              className="px-2.5 py-1 text-[11px] font-semibold rounded border border-[#2A2F45] bg-[#22273D] text-[#F1F5F9] hover:bg-[#2F3654] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer"
            >
              Zero All
            </button>
          </div>

          {/* Slider 1: Cart Position x */}
          <div className="bg-[#141724] p-2.5 rounded border border-[#1F2436] mb-2.5">
            <div className="flex items-center justify-between">
              <div className="flex items-center">
                <span className="text-[11px] font-semibold text-[#F1F5F9]">Cart Position (x):</span>
                <HelpBadge text={metadata.help.cartPosition} />
              </div>
              <span className="font-mono font-bold text-xs text-[#00D2FF]">
                {formatSigned(parameters.initialX, 3)} m
              </span>
            </div>
            <input
              type="range"
              disabled={isConfigLocked}
              min={-xlim}
              max={xlim}
              step={0.01}
              value={parameters.initialX}
              onChange={(e) =>
                onUpdateInitialState(
                  Number(e.target.value),
                  parameters.initialTheta1,
                  parameters.initialTheta2,
                )
              }
              className="lab-slider mt-2"
            />
            <div className="flex justify-between text-[9px] text-[#64748B] mt-0.5">
              <span>-{xlim} m</span>
              <span>+{xlim} m</span>
            </div>
          </div>

          {/* Slider 2: Link 1 Angle Theta1 */}
          <div className="bg-[#141724] p-2.5 rounded border border-[#1F2436] mb-2.5">
            <div className="flex items-center justify-between">
              <div className="flex items-center">
                <span className="text-[11px] font-semibold text-[#F1F5F9]">Link 1 Angle (θ₁):</span>
                <HelpBadge text={metadata.help.theta1} />
              </div>
              <div className="font-mono text-xs">
                <span className="font-bold text-[#00D2FF] mr-1">
                  {formatSigned(parameters.initialTheta1, 2)} rad
                </span>
                <span className="text-[11px] text-[#94A3B8]">
                  ({formatSigned(theta1Deg, 1)}°)
                </span>
              </div>
            </div>
            <input
              type="range"
              disabled={isConfigLocked}
              min={-3.14159}
              max={3.14159}
              step={0.01}
              value={parameters.initialTheta1}
              onChange={(e) =>
                onUpdateInitialState(
                  parameters.initialX,
                  Number(e.target.value),
                  parameters.initialTheta2,
                )
              }
              className="lab-slider mt-2"
            />
            <div className="flex justify-between text-[9px] text-[#64748B] mt-0.5">
              <span>-π (-180°)</span>
              <span>+π (+180°)</span>
            </div>
          </div>

          {/* Slider 3: Link 2 Angle Theta2 */}
          <div className="bg-[#141724] p-2.5 rounded border border-[#1F2436] mb-2.5">
            <div className="flex items-center justify-between">
              <div className="flex items-center">
                <span className="text-[11px] font-semibold text-[#F1F5F9]">Link 2 Angle (θ₂):</span>
                <HelpBadge text={metadata.help.theta2} />
              </div>
              <div className="font-mono text-xs">
                <span className="font-bold text-[#FF9E00] mr-1">
                  {formatSigned(parameters.initialTheta2, 2)} rad
                </span>
                <span className="text-[11px] text-[#94A3B8]">
                  ({formatSigned(theta2Deg, 1)}°)
                </span>
              </div>
            </div>
            <input
              type="range"
              disabled={isConfigLocked}
              min={-3.14159}
              max={3.14159}
              step={0.01}
              value={parameters.initialTheta2}
              onChange={(e) =>
                onUpdateInitialState(
                  parameters.initialX,
                  parameters.initialTheta1,
                  Number(e.target.value),
                )
              }
              className="lab-slider mt-2"
            />
            <div className="flex justify-between text-[9px] text-[#64748B] mt-0.5">
              <span>-π (-180°)</span>
              <span>+π (+180°)</span>
            </div>
          </div>
        </div>
      )}

      {/* TAB 4: FORCES & LIVE INPUTS */}
      {activeTab === 'forces' && (
        <div className="flex-1 overflow-y-auto p-3 text-xs">
          {/* Live Cart Reference x_ref */}
          <div className="bg-[#141724] p-2.5 rounded border border-[#1F2436] mb-3">
            <div className="flex items-center justify-between mb-1">
              <div className="flex items-center">
                <span className="text-[11px] font-bold text-[#10B981]">
                  LIVE CART REFERENCE (x_ref)
                </span>
                <HelpBadge text={metadata.help.reference} />
              </div>
              <span className="font-mono font-bold text-[#10B981]">
                {formatSigned(parameters.reference, 2)} m
              </span>
            </div>
            <input
              type="range"
              min={-Math.min(1.2, xlim)}
              max={Math.min(1.2, xlim)}
              step={0.05}
              value={parameters.reference}
              onChange={(e) => onUpdateReference(Number(e.target.value))}
              className="lab-slider mt-1"
            />
            <div className="flex gap-1.5 mt-2">
              <button
                type="button"
                onClick={() => onUpdateReference(-0.5)}
                className="px-2 py-1 text-[11px] font-semibold rounded border border-[#2A2F45] bg-[#22273D] hover:border-[#00D2FF] cursor-pointer"
              >
                -0.5 m
              </button>
              <button
                type="button"
                onClick={() => onUpdateReference(0.0)}
                className="px-2 py-1 text-[11px] font-semibold rounded border border-[#2A2F45] bg-[#22273D] hover:border-[#00D2FF] cursor-pointer"
              >
                0.0 m
              </button>
              <button
                type="button"
                onClick={() => onUpdateReference(0.5)}
                className="px-2 py-1 text-[11px] font-semibold rounded border border-[#2A2F45] bg-[#22273D] hover:border-[#00D2FF] cursor-pointer"
              >
                +0.5 m
              </button>
            </div>
          </div>

          <div className="text-xs font-bold text-[#00D2FF] mb-2">
            CART DISTURBANCE / MANUAL FORCE
          </div>

          <div className="flex items-center justify-between mb-1">
            <div className="flex items-center">
              <span className="text-[11px] font-semibold text-[#F1F5F9]">Cart force [N]:</span>
              <HelpBadge text={metadata.help.cartForce} />
            </div>
            <span className="font-mono font-bold text-[11px] text-[#00D2FF]">
              {cartForceMag.toFixed(1)} N
            </span>
          </div>
          <DecimalInput
            value={cartForceMag}
            normalize={(v) => Math.min(umax, Math.max(0, Math.abs(v)))}
            onChange={(v) => setCartForceMag(v)}
            className="w-full px-2 py-1 font-mono text-xs bg-[#202438] border border-[#2A2F45] rounded focus:outline-none focus:border-[#00D2FF]"
          />
          <input
            type="range"
            min={0}
            max={umax}
            step={0.5}
            value={cartForceMag}
            onChange={(e) => setCartForceMag(Number(e.target.value))}
            className="lab-slider mt-1.5 mb-2.5"
          />

          <div className="flex items-center mb-1.5">
            <span className="text-[11px] text-[#94A3B8]">
              Continuous cart force (held until Stop force / Reset)
            </span>
            <HelpBadge text={metadata.help.continuousForce} />
          </div>
          <div className="flex flex-wrap gap-1.5 mb-2">
            <button
              type="button"
              disabled={!isRunning}
              onClick={() => onSetManualCartForce(-cartForceMag)}
              className="px-3 py-1.5 text-xs font-semibold rounded border border-[#2A2F45] bg-[#22273D] hover:bg-[#2F3654] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer"
            >
              Cart ←
            </button>
            <button
              type="button"
              disabled={!isRunning}
              onClick={() => onSetManualCartForce(0)}
              className="px-3 py-1.5 text-xs font-semibold rounded border border-[#2A2F45] bg-[#22273D] hover:bg-[#2F3654] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer"
            >
              Stop force
            </button>
            <button
              type="button"
              disabled={!isRunning}
              onClick={() => onSetManualCartForce(cartForceMag)}
              className="px-3 py-1.5 text-xs font-semibold rounded border border-[#2A2F45] bg-[#22273D] hover:bg-[#2F3654] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer"
            >
              Cart →
            </button>
          </div>
          <div className="text-[11px] text-[#64748B] mb-3 font-mono">
            Applied continuous/pulse cart force: {appliedManualForce.toFixed(2)} N
          </div>

          <div className="flex items-center mb-1">
            <span className="text-[11px] text-[#94A3B8]">Momentary cart pulse</span>
            <HelpBadge text={metadata.help.cartPulse} />
          </div>
          <div className="flex items-center mb-1">
            <span className="text-[11px] text-[#64748B]">Pulse duration [s] (0.001–5)</span>
            <HelpBadge text={metadata.help.pulseDuration} />
          </div>
          <DecimalInput
            value={cartPulseDuration}
            onChange={(v) => setCartPulseDuration(v)}
            className="w-full px-2 py-1 mb-2 font-mono text-xs bg-[#202438] border border-[#2A2F45] rounded focus:outline-none focus:border-[#00D2FF]"
          />
          <div className="flex flex-wrap gap-1.5 mb-4">
            <button
              type="button"
              disabled={!isRunning}
              onClick={() => onPulseCart(-cartForceMag, cartPulseDuration)}
              className="px-3 py-1.5 text-xs font-semibold rounded border border-[#2A2F45] bg-[#22273D] hover:bg-[#2F3654] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer"
            >
              Pulse Cart ←
            </button>
            <button
              type="button"
              disabled={!isRunning}
              onClick={() => onPulseCart(cartForceMag, cartPulseDuration)}
              className="px-3 py-1.5 text-xs font-semibold rounded border border-[#2A2F45] bg-[#22273D] hover:bg-[#2F3654] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer"
            >
              Pulse Cart →
            </button>
          </div>

          <div className="text-xs font-bold text-[#FF9E00] mb-2">LINK DISTURBANCE</div>
          <div className="flex items-center mb-1">
            <span className="text-[11px] text-[#F1F5F9]">
              Target (horizontal force at link tip)
            </span>
            <HelpBadge text={metadata.help.disturbanceTarget} />
          </div>
          <select
            value={disturbanceTarget}
            onChange={(e) => setDisturbanceTarget(Number(e.target.value) as DisturbanceTarget)}
            className="w-full px-2.5 py-1.5 mb-2.5 text-xs bg-[#202438] text-[#F1F5F9] border border-[#2A2F45] rounded focus:outline-none focus:border-[#00D2FF]"
          >
            {metadata.disturbanceTargets.map((t) => (
              <option key={t.value} value={t.value} className="bg-[#181B2B]">
                {t.name}
              </option>
            ))}
          </select>

          <div className="flex items-center mb-1">
            <span className="text-[11px] text-[#F1F5F9]">Link force magnitude [N] (0–30)</span>
            <HelpBadge text={metadata.help.pushMagnitude} />
          </div>
          <DecimalInput
            value={pushMagnitude}
            onChange={(v) => setPushMagnitude(v)}
            className="w-full px-2 py-1 mb-2.5 font-mono text-xs bg-[#202438] border border-[#2A2F45] rounded focus:outline-none focus:border-[#00D2FF]"
          />

          <div className="flex items-center mb-1">
            <span className="text-[11px] text-[#F1F5F9]">Link push duration [s] (0.001–5)</span>
            <HelpBadge text={metadata.help.pushDuration} />
          </div>
          <DecimalInput
            value={pushDuration}
            onChange={(v) => setPushDuration(v)}
            className="w-full px-2 py-1 mb-2.5 font-mono text-xs bg-[#202438] border border-[#2A2F45] rounded focus:outline-none focus:border-[#00D2FF]"
          />

          <div className="flex gap-2 mb-3">
            <button
              type="button"
              disabled={!isRunning}
              onClick={() => onPushLink(disturbanceTarget, -Math.abs(pushMagnitude), pushDuration)}
              className="px-3 py-1.5 text-xs font-semibold rounded border border-[#2A2F45] bg-[#22273D] hover:bg-[#2F3654] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer"
            >
              Push ←
            </button>
            <button
              type="button"
              disabled={!isRunning}
              onClick={() => onPushLink(disturbanceTarget, Math.abs(pushMagnitude), pushDuration)}
              className="px-3 py-1.5 text-xs font-semibold rounded border border-[#2A2F45] bg-[#22273D] hover:bg-[#2F3654] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer"
            >
              Push →
            </button>
          </div>

          <p className="text-[11px] text-[#94A3B8] mb-2 leading-snug">
            Cart buttons use the Cart force slider above. Link push buttons use the Link magnitude
            below. Live inputs are validated and queued on the C# server between frames.
          </p>
          <div className="font-mono text-xs text-[#F1F5F9]">
            Applied disturbance: {appliedDisturbance.toFixed(2)} N
          </div>
          <div className="mt-2 font-semibold text-[#00D2FF]">
            Controller: {currentControllerOption?.name}
          </div>

          {/* Deterministic JSON Scenario Playback (DLS.F.37, F.9, AT.17) */}
          <div className="mt-3 p-2.5 rounded border border-[#2A2F45] bg-[#11131E]">
            <div className="text-[11px] font-bold text-[#00D2FF] mb-1">
              SCENARIO PLAYBACK (JSON)
            </div>
            <div className="text-[11px] text-[#94A3B8] mb-2 break-words">
              Active:{' '}
              {parameters.scenario
                ? `${parameters.scenario.name} (${parameters.scenario.events.length} events)`
                : 'None'}
            </div>
            <div className="flex flex-wrap gap-1.5">
              <button
                type="button"
                disabled={isConfigLocked}
                onClick={() => scenarioInputRef.current?.click()}
                className="px-2.5 py-1 text-[11px] font-semibold rounded border border-[#2A2F45] bg-[#22273D] text-[#F1F5F9] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer"
              >
                📂 Load JSON
              </button>
              <button
                type="button"
                disabled={isConfigLocked}
                onClick={onLoadSampleS7Scenario}
                className="px-2.5 py-1 text-[11px] font-semibold rounded border border-[#2A2F45] bg-[#22273D] text-[#F1F5F9] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer"
              >
                S7 Preset
              </button>
              <button
                type="button"
                disabled={isConfigLocked || !parameters.scenario}
                onClick={onClearScenario}
                className="px-2.5 py-1 text-[11px] font-semibold rounded border border-[#2A2F45] bg-[#22273D] text-[#F1F5F9] hover:border-[#00D2FF] disabled:opacity-45 cursor-pointer"
              >
                Clear
              </button>
              <input
                ref={scenarioInputRef}
                type="file"
                accept=".json,application/json"
                className="hidden"
                onChange={(e) => {
                  const f = e.target.files?.[0];
                  if (f) onLoadScenarioFile(f);
                  e.target.value = '';
                }}
              />
            </div>
          </div>
        </div>
      )}
    </div>
  );
});
