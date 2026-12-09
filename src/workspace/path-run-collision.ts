import { checkPathCollisions, type PathCollisionRequest, type PathCollisionResult } from '../robot/path-collision';
import type { JointAngles, Pose } from '../robot/types';
import type { SceneSurface } from '../surface/types';
import { getPathCollisionSettings } from './path-collision-settings';
import type { ProgramPath } from './program';
import { ProgramRunError, type ProgramRunPlan } from './program-runner';

const SAMPLE_LIMIT = 200_000, BATCH_SIZE = 256;
interface CollisionSample { joints: JointAngles; pointId: string; lineNumber: number; closing: boolean }
const abort = (signal: AbortSignal) => { if (signal.aborted) throw new DOMException('路径碰撞检查已取消', 'AbortError'); };

export function pathCollisionSelectionReason(path: ProgramPath, surfaces: readonly SceneSurface[]): string | null {
  const selection = getPathCollisionSettings(path);
  return (selection.robot || selection.tool === true) && selection.surfaceIds.some(id => !surfaces.some(surface => surface.id === id))
    ? '所选碰撞模型已删除，请取消勾选后再运行。' : null;
}

/** Sample exactly the joint-linear interpolation used by playback, including
 * the approach and loop closure. Shared repeated cycle legs need no recheck. */
export function pathCollisionSamples(plan: ProgramRunPlan): CollisionSample[] {
  const result: CollisionSample[] = [];
  const legs = [...plan.initial.legs.map(leg => ({ leg, closing: false })), ...(plan.cycle ? [{ leg: plan.cycle.legs[0], closing: true }] : [])];
  for (const { leg, closing } of legs) {
    if (!leg?.path.length) throw new Error('缺少完整运动采样，无法进行碰撞检查。');
    const add = (joints: JointAngles) => {
      if (result.length >= SAMPLE_LIMIT) throw new Error('碰撞检查采样过多，请拆分路径后运行。');
      if (joints.length !== 6 || !joints.every(Number.isFinite)) throw new Error('运动采样关节无效。');
      result.push({ joints: [...joints], pointId: leg.pointId, lineNumber: leg.lineNumber, closing });
    };
    add(leg.path[0].joints);
    for (let index = 1; index < leg.path.length; index++) {
      const a = leg.path[index - 1].joints, b = leg.path[index].joints;
      const steps = Math.max(1, Math.ceil(Math.max(...b.map((value, axis) => Math.abs(value - a[axis])))));
      if (!Number.isFinite(steps) || result.length + steps > SAMPLE_LIMIT) throw new Error('碰撞检查采样过多，请拆分路径后运行。');
      for (let step = 1; step <= steps; step++) add(b.map((value, axis) => a[axis] + (value - a[axis]) * step / steps) as JointAngles);
    }
  }
  return result;
}

/** No animation is allowed until every selected object and sample is checked. */
export async function verifyPathRunCollisions(options: {
  path: ProgramPath; plan: ProgramRunPlan; surfaces: readonly SceneSurface[]; modelId: string; basePose: Pose; signal: AbortSignal;
  onProgress?: (checked: number, total: number) => void;
  check?: (request: PathCollisionRequest, signal: AbortSignal) => Promise<PathCollisionResult>;
}): Promise<void> {
  const { path, plan, signal } = options;
  abort(signal);
  const selection = getPathCollisionSettings(path);
  if (!selection.robot || !selection.surfaceIds.length) return;
  const reason = pathCollisionSelectionReason(path, options.surfaces); if (reason) throw new Error(reason);
  const selected = selection.surfaceIds.map(id => options.surfaces.find(surface => surface.id === id)!);
  const surfaces = selected.map(surface => ({ id: surface.id, positions: [...surface.mesh.positions], pose: structuredClone(surface.pose) }));
  const samples = pathCollisionSamples(plan), check = options.check ?? checkPathCollisions;
  if (!samples.length) throw new Error('缺少完整运动采样，无法进行碰撞检查。');
  options.onProgress?.(0, samples.length);
  for (let offset = 0; offset < samples.length; offset += BATCH_SIZE) {
    abort(signal);
    const batch = samples.slice(offset, offset + BATCH_SIZE);
    const result = await check({ modelId: options.modelId, basePose: options.basePose, surfaces, samples: batch.map(sample => sample.joints) }, signal);
    abort(signal);
    if (result.status !== 'clear') {
      const local = result.sampleIndex;
      if (local === null && result.status === 'uncertain') throw new Error('无法确认所选对象是否碰撞，未启动运行。' + (result.message ?? ''));
      if (local === null || !Number.isInteger(local) || local < 0 || local >= batch.length) throw new Error('碰撞检查返回无效采样，未启动运行。');
      const sample = batch[local], name = selected.find(surface => surface.id === result.surfaceId)?.name ?? '所选模型';
      const detail = result.status === 'collision' ? `机器人与“${name}”发生碰撞，未启动运行。` : `无法确认机器人与“${name}”是否碰撞，未启动运行。`;
      throw new ProgramRunError(sample.pointId, sample.lineNumber, detail + (result.message ? ' ' + result.message : ''), sample.closing);
    }
    if (result.checkedSamples !== batch.length) throw new Error('碰撞检查未覆盖完整运动，未启动运行。');
    options.onProgress?.(offset + batch.length, samples.length);
  }
}
