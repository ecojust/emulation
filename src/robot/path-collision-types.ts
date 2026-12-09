import { validateCollisionRequest } from './collision-geometry';
import { genericCollisionParts, validateGenericCollisionRequest } from './generic-collision-geometry';
import type { JointAngles, Pose, RobotId } from './types';

export interface PathCollisionSurface { id: string; positions: number[]; pose: Pose }
export interface PathCollisionRequest { modelId: string; basePose: Pose; surfaces: PathCollisionSurface[]; samples: JointAngles[] }
export interface PathCollisionResult {
  status: 'clear' | 'collision' | 'uncertain';
  /** Index of the first incomplete/colliding sample, relative to this request. */
  sampleIndex: number | null;
  surfaceId: string | null;
  linkIndex: number | null;
  /** Fully checked samples preceding a reported collision/uncertainty. */
  checkedSamples: number;
  message?: string;
}
export const PATH_COLLISION_MAX_SAMPLES = 256;
export const isAbbCollisionModel = (id: string): id is RobotId => id === 'irb1100-4-0.475' || id === 'irb1100-4-0.58';
const record = (value: unknown): value is Record<string, unknown> => value !== null && typeof value === 'object' && !Array.isArray(value);
const tuple = (value: unknown, count: number, bound = Infinity): value is number[] => Array.isArray(value) && value.length === count && Array.from(value).every(n => typeof n === 'number' && Number.isFinite(n) && Math.abs(n) <= bound);
function validatePose(pose: unknown): void {
  if (!record(pose) || !tuple(pose.position, 3, 1e6) || !tuple(pose.orientation, 4) || Math.abs(Math.hypot(...pose.orientation) - 1) > 1e-6) throw new Error('模型碰撞检测位姿无效。');
}
export function validatePathCollisionRequest(request: PathCollisionRequest): void {
  if (!request || !Array.isArray(request.samples) || request.samples.length < 1 || request.samples.length > PATH_COLLISION_MAX_SAMPLES || !Array.isArray(request.surfaces)) throw new Error('模型碰撞检测每批需要1至256个姿态。');
  validatePose(request.basePose);
  const solutions = request.samples.map((joints, index) => ({ id: String(index), joints }));
  if (isAbbCollisionModel(request.modelId)) validateCollisionRequest({ modelId: request.modelId, basePose: request.basePose, solutions, zones: [] });
  else validateGenericCollisionRequest({ modelId: request.modelId, basePose: request.basePose, solutions, zones: [] });
  const ids = new Set<string>();
  for (const surface of request.surfaces) {
    if (!surface || typeof surface.id !== 'string' || !surface.id.trim() || surface.id.length > 128 || ids.has(surface.id)) throw new Error('碰撞模型标识须非空且唯一。');
    ids.add(surface.id); validatePose(surface.pose);
    if (!Array.isArray(surface.positions) || !surface.positions.length || surface.positions.length % 9 !== 0) throw new Error('碰撞模型需包含有效的毫米三角网格。');
    for (const n of surface.positions) if (typeof n !== 'number' || !Number.isFinite(n) || Math.abs(n) > 1e6) throw new Error('碰撞模型需包含有效的毫米三角网格。');
    for (let i = 0; i < surface.positions.length; i += 9) {
      const p = surface.positions, ux = p[i + 3] - p[i], uy = p[i + 4] - p[i + 1], uz = p[i + 5] - p[i + 2];
      const vx = p[i + 6] - p[i], vy = p[i + 7] - p[i + 1], vz = p[i + 8] - p[i + 2];
      if (Math.hypot(uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx) <= 1e-10) throw new Error('碰撞模型包含退化三角形。');
    }
  }
}
export function validatePathCollisionResult(value: unknown, request: PathCollisionRequest): PathCollisionResult {
  if (!record(value) || !['clear', 'collision', 'uncertain'].includes(value.status as string)
    || !Number.isSafeInteger(value.checkedSamples) || Number(value.checkedSamples) < 0 || Number(value.checkedSamples) > request.samples.length
    || value.message !== undefined && (typeof value.message !== 'string' || value.message.length > 4096)) throw new Error('模型碰撞检测结果无效。');
  const links = isAbbCollisionModel(request.modelId) ? 7 : genericCollisionParts(request.modelId).length;
  const validSample = Number.isSafeInteger(value.sampleIndex) && Number(value.sampleIndex) >= 0 && Number(value.sampleIndex) < request.samples.length;
  if (value.sampleIndex !== null && !validSample || value.surfaceId !== null && !request.surfaces.some(surface => surface.id === value.surfaceId)
    || value.linkIndex !== null && (!Number.isSafeInteger(value.linkIndex) || Number(value.linkIndex) < 0 || Number(value.linkIndex) >= links)) throw new Error('模型碰撞检测返回了无效的姿态、模型或连杆标识。');
  if (value.status === 'clear') {
    if (value.checkedSamples !== request.samples.length || value.sampleIndex !== null || value.surfaceId !== null || value.linkIndex !== null) throw new Error('模型碰撞检测未完整检查全部姿态。');
  } else {
    if (validSample && value.checkedSamples !== value.sampleIndex || value.status === 'collision' && (!validSample || value.surfaceId === null || value.linkIndex === null)
      || value.checkedSamples === request.samples.length) throw new Error('模型碰撞检测进度与结果不一致。');
  }
  return value as unknown as PathCollisionResult;
}
