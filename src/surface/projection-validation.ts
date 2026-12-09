import { quaternionDistanceDeg, quaternionToMatrix } from '../robot/kinematics';
import type { Pose, Quaternion, Vec3 } from '../robot/types';
import { surfaceAnchorValue } from './generation-validation';
import { validateSurfaceMesh } from './validation';
import type { SurfaceProjectionRequest, SurfaceProjectionResult, SurfaceProjectionSettings } from './projection-types';
import { dot, framePose, norm, projectionPlanePose, projectionSteps, sub, tangentFrame } from './projection-math';

const record = (v: unknown): v is Record<string, any> => !!v && typeof v === 'object' && !Array.isArray(v);
function requireValue(v: unknown, message: string): asserts v { if (!v) throw new Error('矩形投影数据无效：' + message); }
const tuple = (v: unknown, length: number): v is number[] => Array.isArray(v) && v.length === length && v.every(n => typeof n === 'number' && Number.isFinite(n));
export function validateProjectionSettings(raw: unknown): SurfaceProjectionSettings {
  requireValue(record(raw), '缺少平面设置。');
  for (const field of ['widthMm', 'heightMm', 'uSpacingMm', 'vSpacingMm']) requireValue(Number.isFinite(raw[field]) && raw[field] > 0 && raw[field] <= 1e6, '尺寸和间距须为正的毫米数值。');
  requireValue(Number.isFinite(raw.offsetMm) && raw.offsetMm >= 0 && raw.offsetMm <= 1e6, '投影距离须在0至1000000 mm内。');
  requireValue(typeof raw.reverseNormal === 'boolean', '法向方向。');
  return { widthMm: raw.widthMm, heightMm: raw.heightMm, uSpacingMm: raw.uSpacingMm, vSpacingMm: raw.vSpacingMm, offsetMm: raw.offsetMm, reverseNormal: raw.reverseNormal };
}
export function validateSurfaceProjectionRequest(raw: unknown): SurfaceProjectionRequest {
  requireValue(record(raw), '缺少请求。');
  const settings = validateProjectionSettings(raw.settings);
  requireValue(Number.isInteger(raw.maxPoints) && raw.maxPoints >= 4 && raw.maxPoints <= 256, '点数上限。');
  requireValue(Number.isFinite(raw.maxNormalStepDeg) && raw.maxNormalStepDeg > 0 && raw.maxNormalStepDeg <= 45, '法向角度上限。');
  const us = projectionSteps(settings.widthMm, settings.uSpacingMm), vs = projectionSteps(settings.heightMm, settings.vSpacingMm);
  requireValue(us.length * vs.length <= raw.maxPoints, `网格需要${us.length * vs.length}点，超过${raw.maxPoints}点上限。`);
  const mesh = validateSurfaceMesh(raw.mesh);
  requireValue(record(raw.anchor), '点击锚点。');
  surfaceAnchorValue(mesh, raw.anchor as any);
  return { mesh, anchor: { triangleIndex: raw.anchor.triangleIndex, barycentric: [...raw.anchor.barycentric] as Vec3 }, settings, maxPoints: raw.maxPoints, maxNormalStepDeg: raw.maxNormalStepDeg };
}
const samePose = (a: Pose, b: Pose) => norm(sub(a.position, b.position)) <= 1e-5 && quaternionDistanceDeg(a.orientation, b.orientation) <= 1e-4;
export function validateSurfaceProjectionResult(raw: unknown, request: SurfaceProjectionRequest): SurfaceProjectionResult {
  requireValue(record(raw), '返回结果。');
  if (raw.status === 'failure') {
    requireValue(typeof raw.code === 'string' && raw.code.length > 0 && raw.code.length <= 100 && typeof raw.message === 'string' && raw.message.length > 0 && raw.message.length <= 2000 && raw.points === undefined, '失败原因或部分结果。');
    return { status: 'failure', code: raw.code, message: raw.message };
  }
  const s = request.settings, center = surfaceAnchorValue(request.mesh, request.anchor), frame = tangentFrame(center.normal);
  const us = projectionSteps(s.widthMm, s.uSpacingMm), vs = projectionSteps(s.heightMm, s.vSpacingMm);
  requireValue(raw.status === 'success' && Array.isArray(raw.points) && raw.points.length === us.length * vs.length, '网格缺少点或超出范围。');
  requireValue(Array.isArray(raw.rowOffsets) && raw.rowOffsets.length === vs.length && raw.rowOffsets.every((v: number, i: number) => v === i * us.length), '行引用。');
  requireValue(record(raw.planePose) && tuple(raw.planePose.position, 3) && tuple(raw.planePose.orientation, 4) && Math.abs(Math.hypot(...raw.planePose.orientation) - 1) < 1e-6 && samePose(raw.planePose as Pose, projectionPlanePose(center.position, center.normal, s.offsetMm)), '平面方向或位置。');
  requireValue(raw.widthMm === s.widthMm && raw.heightMm === s.heightMm, '平面尺寸。');
  requireValue(Array.isArray(raw.warnings) && raw.warnings.length <= 32 && raw.warnings.every((v: unknown) => typeof v === 'string' && v.length <= 2000), '结果说明。');
  let maxStep = 0;
  const points = raw.points.map((p: any, index: number) => {
    requireValue(record(p) && record(p.pose) && tuple(p.pose.position, 3) && tuple(p.pose.orientation, 4) && Math.abs(Math.hypot(...p.pose.orientation) - 1) < 1e-6 && tuple(p.normal, 3) && tuple(p.uv, 2) && record(p.anchor), '点数据。');
    const value = surfaceAnchorValue(request.mesh, p.anchor as any, s.reverseNormal ? -1 : 1);
    requireValue(norm(sub(p.pose.position as Vec3, value.position)) < 1e-5 && norm(sub(p.normal as Vec3, value.normal)) < 1e-5, '锚点位置或法向。');
    const row = Math.floor(index / us.length), column = row % 2 ? us.length - 1 - index % us.length : index % us.length;
    const u = us[column], v = vs[row], delta = sub(value.position, center.position);
    requireValue(p.row === row && Math.abs(p.uv[0] - u/s.widthMm) < 1e-7 && Math.abs(p.uv[1] - v/s.heightMm) < 1e-7, '蛇形网格顺序。');
    requireValue(Math.abs(dot(delta, frame.x) - (u-s.widthMm/2)) < 1e-5 && Math.abs(dot(delta, frame.y) - (v-s.heightMm/2)) < 1e-5 && dot(delta, frame.z) <= s.offsetMm + 1e-6, '点没有沿平面法向投影到网格。');
    const orientation = p.pose.orientation as Quaternion, matrix = quaternionToMatrix(orientation);
    requireValue(norm(sub([matrix[2], matrix[6], matrix[10]], value.normal)) < 1e-5 && samePose(p.pose as Pose, framePose(value.position, value.normal, frame.x)), '工具坐标轴。');
    if (index > 0) { const previous = raw.points[index - 1].pose.orientation as Quaternion; const step = quaternionDistanceDeg(previous, orientation); maxStep = Math.max(maxStep, step); requireValue(step <= request.maxNormalStepDeg + 1e-5 && previous.reduce((sum, n, i) => sum + n*orientation[i], 0) >= -1e-8, '姿态突变。'); }
    return { pose: { position: [...p.pose.position] as Vec3, orientation: [...orientation] as Quaternion }, normal: [...value.normal] as Vec3, anchor: { triangleIndex: p.anchor.triangleIndex, barycentric: [...p.anchor.barycentric] as Vec3 }, row, uv: [...p.uv] as [number, number] };
  });
  requireValue(Number.isFinite(raw.maxOrientationStepDeg) && Math.abs(raw.maxOrientationStepDeg - maxStep) < 1e-4, '姿态角证据。');
  return { status: 'success', points, rowOffsets: [...raw.rowOffsets], planePose: structuredClone(raw.planePose as Pose), widthMm: s.widthMm, heightMm: s.heightMm, maxOrientationStepDeg: maxStep, warnings: [...raw.warnings] };
}
