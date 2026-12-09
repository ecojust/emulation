import type { Pose } from '../robot/types';
import type { SurfaceAnchor, SurfaceMesh } from './types';
import type { SurfaceFailure, SurfaceGeneratedPoint } from './generation-types';

/** Pitch is measured on the rectangle, before projection (not surface arc length). */
export interface SurfaceProjectionSettings {
  widthMm: number;
  heightMm: number;
  uSpacingMm: number;
  vSpacingMm: number;
  offsetMm: number;
  reverseNormal: boolean;
}
export interface SurfaceProjectionRequest {
  mesh: SurfaceMesh;
  anchor: SurfaceAnchor;
  settings: SurfaceProjectionSettings;
  maxNormalStepDeg: number;
  maxPoints: number;
}
export interface SurfaceProjectionSuccess {
  status: 'success';
  points: SurfaceGeneratedPoint[];
  rowOffsets: number[];
  planePose: Pose;
  widthMm: number;
  heightMm: number;
  maxOrientationStepDeg: number;
  warnings: string[];
}
export type SurfaceProjectionResult = SurfaceProjectionSuccess | SurfaceFailure;
