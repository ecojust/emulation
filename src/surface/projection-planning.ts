import { getConfiguration } from '../robot/configuration';
import { inspectEndpoint } from '../robot/endpoint-inspection';
import { inspectGenericEndpoint } from '../robot/generic-endpoint';
import { planGrindingPath } from '../robot/grinding';
import { GRINDING_LIMITS, validateGrindingRequest, validateGrindingResult } from '../robot/grinding-validation';
import type { GrindingRequest, GrindingSuccess } from '../robot/grinding-types';
import { forwardKinematics, quaternionToMatrix } from '../robot/kinematics';
import { getRobotModel } from '../robot/model';
import type { JointAngles, Pose, RobConf } from '../robot/types';
import { composePose, inversePose, relativePose } from '../workspace/frame-graph';
import type { SurfaceGeneratedPoint } from './generation-types';

export interface ProjectionPathPlanInput {
  /** World TCP targets. Their zero-roll orientation comes from the projection frame. */
  points: SurfaceGeneratedPoint[];
  request: Omit<GrindingRequest, 'targets' | 'orientation' | 'allowDetours'>;
  rollStepDeg?: number;
}
export interface ProjectionPathPlan {
  points: SurfaceGeneratedPoint[];
  motion: GrindingSuccess;
  rollAnglesDeg: number[];
  attempts: number;
  warnings: string[];
}
export const PROJECTION_PLANNING_LIMITS = { attempts: 1024, timeoutMs: 120_000 } as const;

/** First point starts at zero. Later points try the previous roll before nearby alternatives. */
export function projectionRollCandidates(previous: number | null, stepDeg = 15): number[] {
  if (!Number.isFinite(stepDeg) || stepDeg < 5 || stepDeg > 90 || Math.abs(360 / stepDeg - Math.round(360 / stepDeg)) > 1e-8) throw new Error('Z 轴搜索步长须为 5° 至 90° 且能整除 360°。');
  const count = Math.round(360 / stepDeg), wrap = (value: number) => ((value % 360) + 360) % 360;
  if (previous === null) return Array.from({ length: count }, (_, index) => index * stepDeg);
  if (!Number.isFinite(previous)) throw new Error('Z 轴参考角度无效。');
  const result: number[] = [wrap(previous)];
  for (let index = 1; result.length < count; index++) for (const sign of [1, -1]) {
    const value = wrap(previous + sign * index * stepDeg);
    if (!result.some(angle => Math.abs(angle - value) < 1e-8)) result.push(value);
  }
  return result;
}

export function rollProjectionPose(pose: Pose, degrees: number): Pose {
  const halfAngle = degrees * Math.PI / 360;
  return composePose(pose, { position: [0, 0, 0], orientation: [Math.cos(halfAngle), 0, 0, Math.sin(halfAngle)] });
}

function configuration(request: ProjectionPathPlanInput['request'], joints: JointAngles): RobConf | null {
  if (request.robot.kind !== 'abb') return null;
  const model = getRobotModel(request.robot.modelId), result = getConfiguration(model, joints, forwardKinematics(model, joints));
  if (result.singular || !result.configuration) throw new Error('机器人起始姿态处于奇异区域，请先调整关节姿态。');
  return result.configuration;
}

/** All actual IK/motion work goes through the existing native or browser worker clients. */
export async function planProjectionPath(input: ProjectionPathPlanInput, signal?: AbortSignal): Promise<ProjectionPathPlan> {
  if (signal?.aborted) throw new DOMException('投影路径求解已取消。', 'AbortError');
  const snapshot = structuredClone(input), step = snapshot.rollStepDeg ?? 15;
  projectionRollCandidates(null, step);
  if (!Array.isArray(snapshot.points) || !snapshot.points.length || snapshot.points.length > GRINDING_LIMITS.targets) throw new Error('投影路径需有 1 至 256 个表面目标。');
  const originalRequest = validateGrindingRequest({ ...snapshot.request, targets: snapshot.points.map(point => point.pose), orientation: null, allowDetours: false });
  for (const point of snapshot.points) {
    const matrix = quaternionToMatrix(point.pose.orientation), z = [matrix[2], matrix[6], matrix[10]];
    if (!point.normal || point.normal.length !== 3 || point.normal.some(value => !Number.isFinite(value)) || Math.abs(Math.hypot(...point.normal) - 1) > 1e-6 || Math.hypot(...z.map((value, axis) => value - point.normal[axis])) > 1e-5) throw new Error('投影目标的 Z 轴必须与单位表面法向一致。');
  }
  const controller = new AbortController();
  let timedOut = false;
  const abort = () => controller.abort();
  signal?.addEventListener('abort', abort, { once: true });
  const timer = setTimeout(() => { timedOut = true; controller.abort(); }, PROJECTION_PLANNING_LIMITS.timeoutMs);
  const check = () => {
    if (timedOut) throw new Error('投影路径求解超时，请缩小矩形或降低点密度后重试。');
    if (signal?.aborted || controller.signal.aborted) throw new DOMException('投影路径求解已取消。', 'AbortError');
  };
  const points: SurfaceGeneratedPoint[] = [], rolls: number[] = [], segments: GrindingSuccess[] = [];
  let seed = originalRequest.startJoints, priorConfig: RobConf | null = null, attempts = 0;
  let duration = 0, length = 0, sampleCount = 1, checkedIntervals = 0, quadrantChanges = 0;
  try {
    priorConfig = configuration(originalRequest, seed);
    for (const [index, point] of snapshot.points.entries()) {
      check(); let accepted = false, failure = '未找到保持配置连续的可达姿态。';
      for (const roll of projectionRollCandidates(rolls.at(-1) ?? null, step)) {
        check();
        if (++attempts > PROJECTION_PLANNING_LIMITS.attempts) throw new Error('Z 轴姿态搜索达到计算预算，请缩小区域或调整机器人起始姿态。');
        const pose = rollProjectionPose(point.pose, roll);
        // Convert world TCP -> base flange exactly once, including both attachment transforms.
        const flange = composePose(relativePose(originalRequest.basePose, pose), inversePose(originalRequest.toolPose));
        const robot = originalRequest.robot;
        const candidates = robot.kind === 'abb'
          ? await inspectEndpoint({ modelId: robot.modelId, pose: flange, seedJoints: seed }, controller.signal)
          : await inspectGenericEndpoint({ chain: robot.chain, pose: flange, seedJoints: seed }, controller.signal);
        check();
        const reachable = robot.kind === 'abb'
          ? candidates.some(candidate => 'configuration' in candidate && (candidate.configuration as RobConf)[3] === priorConfig?.[3])
          : candidates.length > 0;
        if (!reachable) continue;
        // Reusing the last roll has priority. The continuous planner ranks IK
        // candidates by weighted joint travel from this exact seed and keeps
        // cfX fixed. cf1/cf4/cf6 count quadrants: forcing equality at their
        // boundaries would discard a smooth path (e.g. axis 1 crossing 0°).
        const request: GrindingRequest = { ...originalRequest, startJoints: seed, targets: [pose] };
        const segment = validateGrindingResult(await planGrindingPath(request, controller.signal), request);
        check();
        if (segment.status !== 'success') {
          if (segment.code === 'cancelled') throw new DOMException('投影路径求解已取消。', 'AbortError');
          if (['invalid_input', 'joint_limit', 'resource_limit'].includes(segment.code)) throw new Error(segment.message);
          failure = segment.message; continue;
        }
        if (segment.waypoints.length !== 1 || segment.waypoints[0].targetIndex !== 0) throw new Error('投影路径求解返回了额外转移点，未创建路径。');
        const endpoint = segment.waypoints[0];
        if (index > 0 && endpoint.joints.some((value, axis) => Math.abs(value - seed[axis]) > 30 + 1e-6)) { failure = '相邻路径点的关节变化超过 30°，请增加点密度。'; continue; }
        if (priorConfig && endpoint.configuration && priorConfig.some((value, axis) => value !== endpoint.configuration![axis])) quadrantChanges++;
        points.push({ ...point, pose }); rolls.push(roll); segments.push(segment);
        seed = endpoint.joints; priorConfig = endpoint.configuration;
        duration += segment.durationSeconds; length += segment.lengthMm; sampleCount += segment.path.length - 1; checkedIntervals += segment.checkedIntervals;
        if (sampleCount > GRINDING_LIMITS.samples || checkedIntervals > GRINDING_LIMITS.intervalChecks) throw new Error('整条投影路径超过轨迹检查预算，请缩小区域或降低点密度。');
        accepted = true; break;
      }
      if (!accepted) throw new Error(`第 ${index + 1} 个投影点在 ${step}° Z 轴搜索步长下没有连续可达姿态：${failure}`);
    }
    check();
    let elapsed = 0;
    const path: GrindingSuccess['path'] = [];
    segments.forEach((segment, index) => {
      segment.path.slice(index === 0 ? 0 : 1).forEach(sample => path.push({ ...sample, t: (elapsed + sample.t * segment.durationSeconds) / duration }));
      elapsed += segment.durationSeconds;
    });
    const warnings = [
      `首点从 0° 开始按 ${step}° 搜索；后续点优先沿用上一点绕局部 Z 轴的旋转。此为有界离散搜索，不保证找到全部可达姿态。`,
      originalRequest.robot.kind === 'abb' ? `已保持 ABB cfX 分支连续；有 ${quadrantChanges} 段发生连续的 robconf 象限变化。` : '已检查 URDF 关节连续性；此型号不生成 ABB robconf。',
      '已逐段验证直线运动及当前禁入区；曲面点间的 MoveL 弦线可能离面，未认证工件接触、自碰撞或控制器执行。',
    ];
    const motion = validateGrindingResult({ status: 'success', path, waypoints: segments.map((segment, index) => ({ ...segment.waypoints[0], targetIndex: index, kind: index === 0 ? 'transfer' : 'process' })), durationSeconds: duration, lengthMm: length, orientation: null, warnings, checkedIntervals }, { ...originalRequest, targets: points.map(point => point.pose) });
    if (motion.status !== 'success') throw new Error('整条投影路径验证失败。');
    check(); return { points, motion, rollAnglesDeg: rolls, attempts, warnings };
  } catch (cause) {
    check(); throw cause;
  } finally { clearTimeout(timer); signal?.removeEventListener('abort', abort); }
}
