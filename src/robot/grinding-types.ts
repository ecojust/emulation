import type { GenericChain } from './generic-motion-types';
import type { CollisionZone } from './collision-geometry';
import type { JointAngles, MotionSample, Pose, Quaternion, RobConf, RobotId, Vec3 } from './types';

/** Bounds enclose the actual visual geometry, in a chain-step frame, in mm. */
export interface GrindingBody {
  /** Number of chain steps already applied. 0 is the robot base. */
  stepIndex: number;
  centerMm: Vec3;
  halfSizeMm: Vec3;
}
export type GrindingRobot = { kind: 'abb'; modelId: RobotId }
  | { kind: 'generic'; chain: GenericChain; bodies: GrindingBody[] };
export type GrindingAutoStrategy = 'global' | 'backtracking';
export interface GrindingInput {
  /** Preserve every input target position and orientation, in world coordinates. */
  targets: Pose[];
  /** Replan target orientations about local Z, starting at the selected first target. */
  autoAdjust?: boolean;
  /** Scheme 1 searches complete combinations; scheme 2 certifies each DFS edge before advancing. */
  autoStrategy?: GrindingAutoStrategy;
  clearanceMm: number;
  speedMmPerSecond: number;
}
export interface GrindingRequest extends GrindingInput {
  /** Legacy constraint only: must agree with all targets; never replaces their poses. */
  orientation?: Quaternion | null;
  allowDetours?: boolean;
  /** The request boundary converts each target into world coordinates. */
  robot: GrindingRobot;
  basePose: Pose;
  /** Transform from the flange to the active tool TCP. */
  toolPose: Pose;
  toolRadiusMm: number;
  startJoints: JointAngles;
  zones: CollisionZone[];
  /** Imported mesh robot checks default on; exclusion zones always include robot and tool. */
  checkRobot?: boolean;
  /** Opt in to tool-envelope checks against imported models (processing contact may be intentional). */
  checkTool?: boolean;
  collisionMeshes?: { id: string; positions: number[] }[];
}
export interface GrindingWaypoint {
  pose: Pose;
  joints: JointAngles;
  configuration: RobConf | null;
  targetIndex: number | null;
  kind: 'process' | 'transfer';
}
export interface GrindingCollisionDiagnostic {
  kind: 'zone' | 'model';
  objectId: string;
  /** Zero-based index in the complete robot/tool envelope list. */
  bodyIndex: number;
  bodyKind: 'robot' | 'tool';
  reason: 'hit' | 'uncertain';
  paddingMm: number;
}
export interface GrindingDiagnosticCandidate {
  targetIndex: number;
  /** Index in this point's IK enumeration for the specified RZ angle. */
  candidateIndex: number;
  rollDeg: number;
  /** World TCP pose; diagnostic robtargets are displayed relative to diagnostics.basePose. */
  pose: Pose;
  joints: JointAngles;
  configuration: RobConf;
}
export interface GrindingDiagnosticEvent {
  stage: 'start' | 'ik' | 'candidate' | 'connection' | 'search' | 'result';
  outcome: 'passed' | 'rejected' | 'info';
  code: string;
  message: string;
  targetIndex?: number;
  fromTargetIndex?: number;
  rollDeg?: number;
  candidateIndex?: number;
  joints?: JointAngles;
  configuration?: RobConf | null;
  collision?: GrindingCollisionDiagnostic;
  sampleT?: number;
  fromCandidate?: GrindingDiagnosticCandidate;
  toCandidate?: GrindingDiagnosticCandidate;
}
export interface GrindingTargetDiagnostic {
  targetIndex: number;
  position: Vec3;
  attempts: number;
  ikSolutions: number;
  accepted: number;
  rejected: number;
  selected?: { joints: JointAngles; configuration: RobConf | null; rollDeg: number };
}
/** Recorded decisions, not a second safety certificate. Detail is bounded;
 * target counters remain complete when individual events are omitted.
 * Client progress callbacks receive deeply immutable snapshots: event entries
 * may be shared between snapshots, while each event-list array is independent.
 * Clone a progress snapshot explicitly if a consumer needs to edit it. */
export interface GrindingDiagnostics {
  version: 1;
  mode: 'auto' | 'fixed';
  autoStrategy?: GrindingAutoStrategy;
  basePose?: Pose;
  clearanceMm: number;
  checkedIntervals: number;
  ikCalls: number;
  droppedEvents: number;
  targets: GrindingTargetDiagnostic[];
  events: GrindingDiagnosticEvent[];
}
/** Incremental trace transport. events contains only the new chunk; counters and
 * target summaries describe the entire computation at that moment. */
export interface GrindingProgress {
  eventOffset: number;
  diagnostics: GrindingDiagnostics;
}
export interface GrindingSuccess {
  status: 'success';
  diagnostics?: GrindingDiagnostics;
  /** All poses use world TCP coordinates; joints remain robot actuator coordinates. */
  path: MotionSample[];
  waypoints: GrindingWaypoint[];
  durationSeconds: number;
  lengthMm: number;
  orientation: Quaternion | null;
  warnings: string[];
  checkedIntervals: number;
}
export interface GrindingFailure {
  status: 'failure';
  diagnostics?: GrindingDiagnostics;
  code: string;
  message: string;
  failedTarget?: number;
}
export type GrindingResult = GrindingSuccess | GrindingFailure;
