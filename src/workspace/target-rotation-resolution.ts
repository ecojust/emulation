import { getConfiguration } from '../robot/configuration';
import { inspectEndpoint } from '../robot/endpoint-inspection';
import { inspectGenericEndpoint } from '../robot/generic-endpoint';
import { forwardGenericKinematics, genericJointsWithinLimits } from '../robot/generic-kinematics';
import { validateGenericMotionRequest } from '../robot/generic-motion-validation';
import { forwardKinematics, IK_TOLERANCES, jointDistance, jointsWithinLimits, quaternionDistanceDeg } from '../robot/kinematics';
import { getRobotModel } from '../robot/model';
import type { GenericChain } from '../robot/generic-motion-types';
import type { JointAngles, Pose, RobConf, RobotId } from '../robot/types';
import { composePose, inversePose, normalizePose, relativePose } from './frame-graph';
import type { ProgramPoint, ProgramSnapshot } from './program';
import { getProgramProfile } from './program-templates';
import { constrainTargetLocalZRotation } from './target-rotation';

export interface TargetLocalZRotationInput {
  readonly point: ProgramPoint;
  /** Requested TCP pose in the Path frame. */
  readonly pose: Pose;
  /** World <- Path. */
  readonly pathPose: Pose;
  /** World <- robot base. */
  readonly basePose: Pose;
  /** Flange <- TCP, including the installed tool offset. */
  readonly toolPose: Pose;
  readonly modelId: string;
  readonly genericChain?: GenericChain;
}

/** A target roll never silently commands an equivalent full axis revolution. */
export const MAX_TARGET_ROTATION_JOINT_DELTA_DEG = 180;

function abortIfNeeded(signal?: AbortSignal): void {
  if (signal?.aborted) throw new DOMException('目标点旋转已取消。', 'AbortError');
}
function finiteTuple(value: unknown, count: number): value is number[] {
  return Array.isArray(value) && value.length === count && Array.from(value).every(item => typeof item === 'number' && Number.isFinite(item));
}
function checkedPose(pose: Pose): Pose {
  if (!pose || !finiteTuple(pose.position, 3) || pose.position.some(value => Math.abs(value) > 1_000_000)
    || !finiteTuple(pose.orientation, 4) || Math.abs(Math.hypot(...pose.orientation) - 1) > 1e-6) throw new Error('目标点及坐标系需要有效的毫米位置和单位四元数。');
  return normalizePose(pose);
}

/**
 * Re-solve an explicit target roll using the current native-aware endpoint API.
 * The result is an endpoint snapshot only: it does not certify connecting motion
 * or collisions. Callers bind it to their point/model/frame revisions before save.
 */
export async function resolveTargetLocalZRotation(input: TargetLocalZRotationInput, signal?: AbortSignal): Promise<ProgramSnapshot> {
  abortIfNeeded(signal);
  const profile = getProgramProfile(input.modelId), abb = profile.brand === 'ABB';
  const point = input.point;
  if (!point || !finiteTuple(point.joints, 6) || !Number.isFinite(point.speedMmPerSecond)
    || point.speedMmPerSecond < 1 || point.speedMmPerSecond > 2000
    || point.motionRole !== undefined && !['process', 'transfer'].includes(point.motionRole)) throw new Error('目标点缺少有效的关节、速度或运动用途。');
  const seed = [...point.joints] as JointAngles;
  const configuration = point.configuration === null ? null : finiteTuple(point.configuration, 4) ? [...point.configuration] as RobConf : null;
  if (abb ? configuration === null || !configuration.every(Number.isSafeInteger) || configuration[3] < 0 || configuration[3] > 7 : point.configuration !== null) throw new Error('目标点的品牌轴配置无效。');
  const model = abb ? getRobotModel(input.modelId as RobotId) : null;
  let chain: GenericChain | null = null;
  if (!abb) {
    if (!input.genericChain || input.genericChain.modelId !== input.modelId) throw new Error('当前型号缺少匹配的运动学链，无法旋转目标点。');
    chain = validateGenericMotionRequest({ chain: input.genericChain, startJoints: seed, targetJoints: seed, speedMmPerSecond: point.speedMmPerSecond }).chain;
  }
  const withinLimits = (joints: JointAngles): boolean => finiteTuple(joints, 6)
    && (model ? jointsWithinLimits(model, joints) : genericJointsWithinLimits(chain!, joints));
  if (!withinLimits(seed)) throw new Error('原目标关节超出当前机器人的六轴限位。');
  if (model) {
    const actual = getConfiguration(model, seed, forwardKinematics(model, seed));
    if (actual.singular || actual.configuration?.[3] !== configuration![3]) throw new Error('原目标点的关节分支已失效，请先重新求解。');
  }
  // Copy every input before the asynchronous request; later edits cannot alter
  // the returned target, branch, tool transform or motion metadata.
  checkedPose(point.pose); checkedPose(input.pose);
  const pose = constrainTargetLocalZRotation(point.pose, input.pose);
  const basePose = checkedPose(input.basePose), toolPose = checkedPose(input.toolPose);
  const target = checkedPose(composePose(checkedPose(input.pathPose), pose));
  const flange = composePose(relativePose(basePose, target), inversePose(toolPose));
  const speedMmPerSecond = point.speedMmPerSecond, motionRole = point.motionRole;
  const candidates = model
    ? await inspectEndpoint({ modelId: model.id, pose: flange, seedJoints: seed }, signal)
    : await inspectGenericEndpoint({ chain: chain!, pose: flange, seedJoints: seed }, signal);
  abortIfNeeded(signal);
  const eligible: { joints: JointAngles; configuration: RobConf | null; score: number }[] = [];
  let excessiveJointChange = false;
  for (const candidate of candidates) {
    if (!withinLimits(candidate.joints)) throw new Error('旋转逆解返回了超出六轴限位的关节。');
    const joints = [...candidate.joints] as JointAngles;
    const actual = model ? forwardKinematics(model, joints) : forwardGenericKinematics(chain!, joints);
    const actualWorld = composePose(composePose(basePose, actual.pose), toolPose);
    const positionError = Math.hypot(...actualWorld.position.map((value, index) => value - target.position[index]));
    const orientationError = quaternionDistanceDeg(actualWorld.orientation, target.orientation);
    if (positionError > (abb ? IK_TOLERANCES.positionMm : 0.001001)
      || orientationError > (abb ? IK_TOLERANCES.orientationDeg : 0.00058)) throw new Error('旋转逆解未通过当前基座和工具的正运动学复核。');
    let actualConfiguration: RobConf | null = null;
    if (model) {
      const actualBranch = getConfiguration(model, joints, forwardKinematics(model, joints));
      if (actualBranch.singular || !actualBranch.configuration) throw new Error('旋转后的关节处于奇异区域，无法确定配置。');
      actualConfiguration = actualBranch.configuration;
      if (actualConfiguration[3] !== configuration![3]) continue;
    }
    if (joints.some((value, index) => Math.abs(value - seed[index]) > MAX_TARGET_ROTATION_JOINT_DELTA_DEG + 1e-8)) {
      excessiveJointChange = true; continue;
    }
    // Never reduce modulo 360: a full axis turn is a real robot displacement.
    const score = model ? jointDistance(joints, seed) : Math.hypot(...joints.map((value, index) => value - seed[index]));
    eligible.push({ joints, configuration: actualConfiguration, score });
  }
  eligible.sort((left, right) => left.score - right.score);
  const selected = eligible[0];
  if (!selected) throw new Error(excessiveJointChange
    ? `此旋转需要单轴变化超过 ${MAX_TARGET_ROTATION_JOINT_DELTA_DEG}°，不会自动切换整圈；请减小角度或先调整机器人姿态。`
    : abb ? '此旋转没有保持原 cfx 分支的有效逆解，请减小角度或先调整机器人姿态。' : '当前机器人及工具无法到达旋转后的目标点。');
  abortIfNeeded(signal);
  return { pose, joints: [...selected.joints], configuration: selected.configuration ? [...selected.configuration] : null,
    speedMmPerSecond, ...(motionRole ? { motionRole } : {}) };
}
