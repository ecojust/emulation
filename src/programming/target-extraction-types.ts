import type { JointAngles, Pose, RobConf } from '../robot/types';
import type { ProgramBrand } from '../workspace/program-templates';

/** Literal frame/tool transforms or a name that must be mapped explicitly in the import dialog. */
export type SourceTransform = { readonly name: string; readonly pose: Pose | null };
export interface ExtractedSourceTarget {
  readonly name: string;
  readonly from: number;
  readonly to: number;
  readonly pose: Pose | null;
  readonly joints: JointAngles | null;
  readonly configuration: RobConf | null;
  readonly speedMmPerSecond: number;
  /** Robot base -> target frame. null pose requires explicit user mapping. */
  readonly reference: SourceTransform;
  /** Robot flange -> source TCP. null pose requires explicit user mapping. */
  readonly tool: SourceTransform;
}
export interface SourceTargetExtraction {
  readonly brand: ProgramBrand;
  readonly targets: readonly ExtractedSourceTarget[];
  readonly notices: readonly string[];
  /** External controller joint values cannot be assumed to match the URDF joint convention. */
  readonly requiresJointMapping: boolean;
}
export interface SourceTargetSelection { readonly source: string; readonly from: number; readonly to: number; readonly defaultSpeedMmPerSecond: number }
export const SOURCE_TARGET_LIMIT = 256;
