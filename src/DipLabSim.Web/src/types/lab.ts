// Mirror of the server's C# records and classes in DipLabSim.Simulation.
// Property names match the exact camelCase JSON written by ASP.NET Core,
// C# enums are union types of numbers (compatible with erasableSyntaxOnly),
// and every physical quantity on the wire is in SI units (WEB.S.7).

export type PlantModelKind = 0 | 1;
export type SolverKind = 0 | 1 | 2 | 3;
export type ControllerKind = 0 | 1 | 2 | 3;
export type DisturbanceTarget = 0 | 1;
export type SupervisorMode = 0 | 1 | 2;
export type SimulationRunState = 0 | 1 | 2 | 3 | 4 | 5 | 6;
export type ScenarioEventKind =
  | 0
  | 1
  | 2
  | 3
  | 'setReference'
  | 'pushLink'
  | 'pulseCart'
  | 'setManualCartForce';

export interface ScenarioEvent {
  time: number;
  kind: ScenarioEventKind;
  value: number;
  duration?: number;
  target?: DisturbanceTarget | 'lowerLinkTip' | 'upperLinkTip';
}

export interface SimulationScenario {
  formatVersion: number;
  name: string;
  description?: string | null;
  events: ScenarioEvent[];
}

export interface ParameterDescriptor {
  key: string;
  displayName: string;
  symbol: string;
  unit: string;
  category: string;
  defaultValue: number;
  minValue: number;
  maxValue: number;
  step: number;
  help: string | null;
}

export interface SelectOption {
  value: number;
  name: string;
  description: string;
}

export interface LabHelpCatalog {
  plantOverview: string;
  controllerOverview: string;
  solver: string;
  timeStep: string;
  sampleTime: string;
  finalTime: string;
  outputInterval: string;
  playReset: string;
  saveLoad: string;
  resetPlantParameters: string;
  plantParameters: string;
  autoCalculate: string;
  resetControllerDefaults: string;
  gainsSummary: string;
  initialState: string;
  presets: string;
  cartPosition: string;
  theta1: string;
  theta2: string;
  reference: string;
  cartForce: string;
  continuousForce: string;
  cartPulse: string;
  pulseDuration: string;
  disturbanceTarget: string;
  pushMagnitude: string;
  pushDuration: string;
}

export interface LabMetadata {
  plants: SelectOption[];
  solvers: SelectOption[];
  controllers: SelectOption[];
  disturbanceTargets: SelectOption[];
  availableSteps: number[];
  availableSampleTimes: number[];
  plantDescriptors: ParameterDescriptor[];
  lqrDescriptors: ParameterDescriptor[];
  cascadePidDescriptors: ParameterDescriptor[];
  swingUpDescriptors: ParameterDescriptor[];
  help: LabHelpCatalog;
}

export interface LabParameters {
  formatVersion: number;
  stepSize: number;
  sampleTime: number;
  finalTime: number;
  outputInterval: number;
  reference: number;
  plantModel: PlantModelKind;
  solver: SolverKind;
  controller: ControllerKind;
  initialX: number;
  initialTheta1: number;
  initialTheta2: number;
  plantParameters: Record<string, number>;
  controllerPlantParameters: Record<string, number> | null;
  lqrParameters: Record<string, number>;
  cascadePidParameters: Record<string, number>;
  swingUpParameters: Record<string, number>;
  scenario: SimulationScenario | null;
}

export interface Frame {
  time: number;
  x: number;
  theta1: number;
  theta2: number;
  dx: number;
  dTheta1: number;
  dTheta2: number;
  reference: number | null;
  control: number;
  controllerForce: number;
  manualCartForce: number;
  disturbanceForce: number;
  disturbanceTarget: DisturbanceTarget;
  l1: number;
  l2: number;
  joint1X: number;
  joint1Y: number;
  tip2X: number;
  tip2Y: number;
  supervisorMode: SupervisorMode | null;
  supervisorStatus: string | null;
  lyapunovRatio: number | null;
  preGateAlpha: number | null;
  hasPredictedWindow: boolean;
  predictedWindowTime: number | null;
  gainsSummary: string;
  runState: SimulationRunState;
  openLoopPolesSummary: string;
}

export interface AutoCalculateResponse {
  problems: string[];
  parameters: LabParameters;
  frame: Frame | null;
}
