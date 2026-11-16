import type { ExtractedSourceTarget, SourceTargetExtraction, SourceTransform } from '../programming/target-extraction-types';
import { SOURCE_TARGET_LIMIT } from '../programming/target-extraction-types';
import { serializeAbbJoints, serializeAbbPose } from '../robot/abb-rapid-values';
import { getConfiguration } from '../robot/configuration';
import { inspectEndpoint } from '../robot/endpoint-inspection';
import { inspectGenericEndpoint } from '../robot/generic-endpoint';
import { forwardGenericKinematics, genericJointsWithinLimits } from '../robot/generic-kinematics';
import { validateGenericMotionRequest } from '../robot/generic-motion-validation';
import { forwardKinematics, IK_TOLERANCES, jointDistance, jointsWithinLimits, quaternionDistanceDeg } from '../robot/kinematics';
import { getRobotModel } from '../robot/model';
import { normalizeOrientation } from '../robot/rapid';
import type { GenericChain } from '../robot/generic-motion-types';
import type { JointAngles, Pose, RobConf, RobotId } from '../robot/types';
import { composePose, inversePose, normalizePose, relativePose } from './frame-graph';
import { getProgramProfile } from './program-templates';
import type { ProgramPoint, ProgramSnapshot } from './program';

export interface TargetResolutionContext {
  readonly robot: { readonly kind: 'abb'; readonly modelId: RobotId } | { readonly kind: 'generic'; readonly chain: GenericChain };
  readonly basePose: Pose;
  readonly toolPose: Pose;
  readonly seedJoints: JointAngles;
}
export interface SourceTargetMappings {
  readonly referenceOverrides: Readonly<Record<string, Pose>>;
  readonly toolOverrides: Readonly<Record<string, Pose>>;
  readonly allowJointMapping: boolean;
}
export interface ResolvedPathJointTarget { readonly pointName: string; readonly joints: JointAngles }
export type TargetResolutionProgress = (done: number, total: number) => void;

function abortIfNeeded(signal?: AbortSignal): void {
  if (signal?.aborted) throw new DOMException('目标点转换已取消。', 'AbortError');
}
function tuple(value: unknown, size: number): value is number[] {
  return Array.isArray(value) && value.length === size && Array.from(value).every(item => typeof item === 'number' && Number.isFinite(item));
}
function checkedPose(value: Pose, label: string): Pose {
  if (!value || !tuple(value.position, 3) || value.position.some(n => Math.abs(n) > 1_000_000) || !tuple(value.orientation, 4)) throw new Error(`${label}需要有界的毫米坐标和有效四元数。`);
  return { position: [...value.position], orientation: normalizeOrientation(value.orientation) };
}
function sameConfiguration(a: RobConf | null, b: RobConf | null): boolean {
  return a === null ? b === null : b !== null && a.every((part, i) => part === b[i]);
}
function checkedConfiguration(value: RobConf | null, abb: boolean): RobConf | null {
  if (value === null) return null;
  if (!abb || !tuple(value, 4) || !value.every(Number.isSafeInteger) || value[3] < 0 || value[3] > 7) throw new Error('目标点的品牌轴配置无效，不能跨品牌使用 robconf。');
  return [...value];
}
function checkedJoints(context: TargetResolutionContext, value: JointAngles): JointAngles {
  if (!tuple(value, 6) || !(context.robot.kind === 'abb' ? jointsWithinLimits(getRobotModel(context.robot.modelId), value) : genericJointsWithinLimits(context.robot.chain, value))) throw new Error('目标关节角无效或超出当前机器人的六轴限位。');
  return [...value];
}
function snapshotContext(context: TargetResolutionContext): TargetResolutionContext {
  if (!context || !context.robot || !['abb', 'generic'].includes(context.robot.kind)) throw new Error('目标点转换缺少当前机器人。');
  let robot: TargetResolutionContext['robot'];
  if (context.robot.kind === 'abb') {
    robot = { kind: 'abb', modelId: getRobotModel(context.robot.modelId).id };
  } else {
    const input = validateGenericMotionRequest({ chain: context.robot.chain, startJoints: context.seedJoints, targetJoints: context.seedJoints, speedMmPerSecond: 100 });
    if (getProgramProfile(input.chain.modelId).brand === 'ABB') throw new Error('ABB 目标点必须使用其独立运动模型。');
    robot = { kind: 'generic', chain: input.chain };
  }
  const result: TargetResolutionContext = { robot, basePose: checkedPose(context.basePose, '机器人基座'), toolPose: checkedPose(context.toolPose, '当前工具'), seedJoints: [...context.seedJoints] };
  checkedJoints(result, result.seedJoints);
  return result;
}
function forward(context: TargetResolutionContext, joints: JointAngles): { pose: Pose; configuration: RobConf | null } {
  const valid = checkedJoints(context, joints);
  if (context.robot.kind === 'generic') return { pose: forwardGenericKinematics(context.robot.chain, valid).pose, configuration: null };
  const model = getRobotModel(context.robot.modelId), fk = forwardKinematics(model, valid);
  const configuration = getConfiguration(model, valid, fk);
  if (configuration.singular || !configuration.configuration) throw new Error('该关节姿态处于奇异区域，不能生成有确定 robconf 的 Path 目标。');
  return { pose: fk.pose, configuration: [...configuration.configuration] };
}
function worldTcp(context: TargetResolutionContext, flange: Pose): Pose {
  return composePose(composePose(context.basePose, flange), context.toolPose);
}
function samePose(a: Pose, b: Pose, positionTolerance: number, orientationTolerance: number): boolean {
  return Math.hypot(...a.position.map((value, i) => value - b.position[i])) <= positionTolerance
    && quaternionDistanceDeg(a.orientation, b.orientation) <= orientationTolerance;
}
function endpointMatches(context: TargetResolutionContext, a: Pose, b: Pose): boolean {
  return context.robot.kind === 'abb' ? samePose(a, b, IK_TOLERANCES.positionMm, IK_TOLERANCES.orientationDeg) : samePose(a, b, 0.001001, 0.00058);
}

/** Stable at sub-microdegree angles, where acos(dot) loses useful precision. */
function precisePoseMatches(a: Pose, b: Pose, positionTolerance: number, orientationTolerance: number): boolean {
  const qa = normalizeOrientation(a.orientation), qb = normalizeOrientation(b.orientation);
  const sign = qa.reduce((sum, value, i) => sum + value * qb[i], 0) < 0 ? -1 : 1;
  const angle = 4 * Math.atan2(Math.hypot(...qa.map((value, i) => value - sign * qb[i])), Math.hypot(...qa.map((value, i) => value + sign * qb[i]))) * 180 / Math.PI;
  return Math.hypot(...a.position.map((value, i) => value - b.position[i])) <= positionTolerance && angle <= orientationTolerance;
}

/**
 * Solve the actual generated RAPID values, not a nearby cached teaching pose.
 * Desktop inspectEndpoint uses Rust; failures must not fall back to reference IK.
 * Exact configuration is required, including the full turns of axes 1/4/6.
 */
async function solveAbbExportTarget(context: TargetResolutionContext, targetInBase: Pose, controllerTool: Pose, seedJoints: JointAngles, configuration: RobConf, signal?: AbortSignal): Promise<JointAngles> {
  if (context.robot.kind !== 'abb') throw new Error('RAPID 精度转换需要 ABB 机器人。');
  abortIfNeeded(signal);
  const flange = composePose(targetInBase, inversePose(controllerTool));
  const candidates = await inspectEndpoint({ modelId: context.robot.modelId, pose: flange, seedJoints }, signal);
  abortIfNeeded(signal);
  const eligible: { joints: JointAngles; distance: number }[] = [];
  let representationFailure = false;
  for (const candidate of candidates) {
    const joints = checkedJoints(context, candidate.joints), actual = forward(context, joints);
    if (!sameConfiguration(actual.configuration, configuration)) continue;
    // Analytic IK must close on the serialized target, without boundary snapping.
    if (!precisePoseMatches(composePose(actual.pose, controllerTool), targetInBase, 1e-6, 1e-6)) throw new Error('RAPID 目标逆解未通过高精度正运动学复核。');
    // Check the numbers that will actually load into RAPID num, not only doubles.
    // The small extra budget accounts for six-decimal text plus float32 joints;
    // it does not relax the solver or permit a different robconf.
    const stored = forward(context, serializeAbbJoints(joints).controllerJoints);
    if (!sameConfiguration(stored.configuration, configuration)
      || !precisePoseMatches(composePose(stored.pose, controllerTool), targetInBase, 0.001, 0.0001)) {
      representationFailure = true; continue;
    }
    eligible.push({ joints, distance: jointDistance(joints, seedJoints) });
  }
  eligible.sort((a, b) => a.distance - b.distance);
  if (!eligible.length) throw new Error(representationFailure
    ? 'Joint Target 数值舍入后无法保持 robconf 或目标精度，请调整点位后重新导出。'
    : 'RAPID 目标数值没有满足原 robconf 的精确逆解，请检查点位、坐标系和工具；不会自动修改配置或轴角。');
  return [...eligible[0].joints];
}
function resolveTransform(transform: SourceTransform, overrides: Readonly<Record<string, Pose>>, label: string): Pose {
  if (!transform || typeof transform.name !== 'string' || !transform.name.trim()) throw new Error(`${label}信息无效。`);
  const value = transform.pose ?? (overrides && Object.hasOwn(overrides, transform.name) ? overrides[transform.name] : undefined);
  if (!value) throw new Error(`请为 ${label} ${transform.name} 明确选择场景映射。`);
  return checkedPose(value, `${label} ${transform.name}`);
}
function checkedSpeed(value: number): number {
  if (!Number.isFinite(value) || value < 1 || value > 2000) throw new Error('目标点速度必须在 1 至 2000 mm/s 内。');
  return value;
}

/**
 * Rounded Cartesian literals can move an existing IK candidate a few ten-thousandths
 * of a degree across a cf1/cf4/cf6 boundary. Restore only that adjacent boundary,
 * retaining the original cfx branch and verifying the resulting real FK below.
 * This never solves an absent candidate or relaxes the global configuration rules.
 */
function matchAbbBoundary(context: TargetResolutionContext, original: JointAngles, actualConfiguration: RobConf | null, requested: RobConf): JointAngles | null {
  if (context.robot.kind !== 'abb' || !actualConfiguration || actualConfiguration[3] !== requested[3]) return null;
  const joints = [...original] as JointAngles;
  const axes = [0, 3, 5] as const;
  for (const [part, axis] of axes.entries()) {
    const current = actualConfiguration[part], desired = requested[part];
    if (current === desired) continue;
    if (Math.abs(current - desired) !== 1) return null;
    const boundary = Math.max(current, desired) * 90;
    if (Math.abs(joints[axis] - boundary) > 0.001) return null;
    // The lower quadrant is half-open. Stay farther inside it than the existing
    // jointQuadrant 1e-10 boundary normalization, without adding a visible angle.
    joints[axis] = desired > current ? boundary : boundary - 1e-8;
  }
  return joints;
}

/** Only endpoint IK: this does not validate the connecting path, collision or a controller program. */
async function solveWorldTarget(context: TargetResolutionContext, target: Pose, seedJoints: JointAngles, configuration: RobConf | null, signal?: AbortSignal): Promise<{ joints: JointAngles; configuration: RobConf | null }> {
  abortIfNeeded(signal);
  const flange = composePose(relativePose(context.basePose, target), inversePose(context.toolPose));
  const candidates = context.robot.kind === 'abb'
    ? await inspectEndpoint({ modelId: context.robot.modelId, pose: flange, seedJoints }, signal)
    : await inspectGenericEndpoint({ chain: context.robot.chain, pose: flange, seedJoints }, signal);
  abortIfNeeded(signal);
  // Recheck actual FK at this integration boundary, in addition to the transport validators.
  const eligible: { joints: JointAngles; configuration: RobConf | null; distance: number }[] = [];
  for (const candidate of candidates) {
    let joints = checkedJoints(context, candidate.joints), actual = forward(context, joints);
    if (!endpointMatches(context, worldTcp(context, actual.pose), target)) throw new Error('目标点逆解未通过当前基座和工具的正运动学复核。');
    if (context.robot.kind === 'abb' && configuration !== null && !sameConfiguration(actual.configuration, configuration)) {
      const corrected = matchAbbBoundary(context, joints, actual.configuration, configuration);
      if (!corrected) continue;
      try { actual = forward(context, corrected); } catch { continue; }
      if (!sameConfiguration(actual.configuration, configuration) || !endpointMatches(context, worldTcp(context, actual.pose), target)) continue;
      joints = corrected;
    }
    eligible.push({ joints, configuration: actual.configuration, distance: jointDistance(joints, seedJoints) });
  }
  eligible.sort((a, b) => a.distance - b.distance);
  const selected = eligible[0];
  if (!selected) throw new Error(context.robot.kind === 'abb' && configuration !== null ? '目标点不可达，或没有满足源 robconf 的有效关节解。' : '当前机器人及工具无法到达此目标点。');
  return { joints: [...selected.joints], configuration: selected.configuration ? [...selected.configuration] : null };
}

interface PreparedSourceTarget {
  name: string;
  worldPose: Pose | null;
  joints: JointAngles | null;
  configuration: RobConf | null;
  speed: number;
}
function prepareSourceTarget(target: ExtractedSourceTarget, mappings: SourceTargetMappings, context: TargetResolutionContext): PreparedSourceTarget {
  if (!target || typeof target.name !== 'string' || !target.name.trim() || (target.pose === null) === (target.joints === null)) throw new Error('提取的目标点必须包含一个明确的笛卡尔或六轴目标。');
  const sourceTool = resolveTransform(target.tool, mappings.toolOverrides, '源工具');
  if (!samePose(sourceTool, context.toolPose, 0.001, 0.0001)) throw new Error(`源工具 ${target.tool.name} 与当前场景工具不一致，请先挂载匹配的工具后重新提取。`);
  const configuration = checkedConfiguration(target.configuration, context.robot.kind === 'abb');
  if (target.pose !== null && context.robot.kind === 'abb' && configuration === null) throw new Error('ABB 笛卡尔目标缺少有效 robconf。');
  return { name: target.name,
    worldPose: target.pose === null ? null : checkedPose(composePose(composePose(context.basePose, resolveTransform(target.reference, mappings.referenceOverrides, '源坐标系')), checkedPose(target.pose, '源目标位姿')), '目标世界位姿'),
    joints: target.joints === null ? null : checkedJoints(context, target.joints),
    configuration, speed: checkedSpeed(target.speedMmPerSecond) };
}

/** Resolve an immutable snapshot; any failed point rejects the whole import, without scene mutation. */
export async function resolveExtractedTargets(extraction: SourceTargetExtraction, mappings: SourceTargetMappings, rawContext: TargetResolutionContext, signal?: AbortSignal, onProgress?: TargetResolutionProgress): Promise<ProgramSnapshot[]> {
  abortIfNeeded(signal);
  const context = snapshotContext(rawContext);
  const modelId = context.robot.kind === 'abb' ? context.robot.modelId : context.robot.chain.modelId;
  if (!extraction || extraction.brand !== getProgramProfile(modelId).brand) throw new Error('源码目标点的品牌与当前机器人不一致。');
  if (!Array.isArray(extraction.targets) || !extraction.targets.length || extraction.targets.length > SOURCE_TARGET_LIMIT) throw new Error(`一次提取需要 1 至 ${SOURCE_TARGET_LIMIT} 个目标点。`);
  if (!mappings || extraction.requiresJointMapping && mappings.allowJointMapping !== true) throw new Error('外部控制器关节值尚未确认与当前仿真轴角的映射。');
  const targets = extraction.targets.map(target => prepareSourceTarget(target, mappings, context));
  const result: ProgramSnapshot[] = [];
  let seed = [...context.seedJoints] as JointAngles;
  onProgress?.(0, targets.length);
  for (const target of targets) {
    abortIfNeeded(signal);
    try {
      let pose: Pose, joints: JointAngles, configuration: RobConf | null;
      if (target.joints) {
        const actual = forward(context, target.joints);
        if (target.configuration !== null && !sameConfiguration(actual.configuration, target.configuration)) throw new Error('关节目标的实际轴配置与源 robconf 不符。');
        pose = checkedPose(worldTcp(context, actual.pose), '目标世界位姿'); joints = [...target.joints]; configuration = actual.configuration;
      } else {
        pose = target.worldPose!;
        const solved = await solveWorldTarget(context, pose, seed, target.configuration, signal);
        joints = solved.joints; configuration = solved.configuration;
      }
      abortIfNeeded(signal);
      result.push({ pose, joints, configuration, speedMmPerSecond: target.speed }); seed = [...joints];
      onProgress?.(result.length, targets.length);
    } catch (error) {
      abortIfNeeded(signal);
      throw new Error(`${target.name}：${error instanceof Error ? error.message : '目标点转换失败。'}`);
    }
  }
  abortIfNeeded(signal);
  return result;
}

/** ABB solves serialized RAPID targets; generic exports retain verified caches. Neither rewrites Path snapshots. */
export async function resolvePathJointTargets(points: readonly ProgramPoint[], pathWorldPose: Pose, rawContext: TargetResolutionContext, signal?: AbortSignal, onProgress?: TargetResolutionProgress): Promise<ResolvedPathJointTarget[]> {
  abortIfNeeded(signal);
  const context = snapshotContext(rawContext), frame = checkedPose(pathWorldPose, 'Path 世界坐标系');
  if (!Array.isArray(points) || !points.length || points.length > 4096) throw new Error('Joint Target 导出需要 1 至 4096 个已求解的路径点。');
  // Match program-templates: SimFrame is relative to the robot base, SimTool
  // is relative to the flange. Quantize each RAPID literal BEFORE composition.
  // Use the same normalization sequence as createPathModule/checkedContext;
  // all copies are made synchronously, before an async solve can observe edits.
  const abbReference = context.robot.kind === 'abb' ? serializeAbbPose(normalizePose(relativePose(rawContext.basePose, pathWorldPose)), 6).controllerPose : null;
  const abbTool = context.robot.kind === 'abb' ? serializeAbbPose(normalizePose(rawContext.toolPose), 6).controllerPose : null;
  const targets = points.map(point => {
    if (!point || typeof point.pointName !== 'string' || !point.pointName.trim()) throw new Error('Path 点名称无效。');
    const configuration = checkedConfiguration(point.configuration, context.robot.kind === 'abb');
    if (context.robot.kind === 'abb' && configuration === null) throw new Error('ABB Path 点缺少有效 robconf。');
    const localPose = checkedPose(point.pose, 'Path 目标位姿');
    return { name: point.pointName, joints: checkedJoints(context, point.joints), configuration,
      pose: checkedPose(composePose(frame, localPose), '目标世界位姿'),
      abbTarget: abbReference ? composePose(abbReference, serializeAbbPose(point.pose, 3).controllerPose) : null };
  });
  const result: ResolvedPathJointTarget[] = [];
  let seed = [...context.seedJoints] as JointAngles;
  onProgress?.(0, targets.length);
  for (const target of targets) {
    abortIfNeeded(signal);
    try {
      let joints: JointAngles;
      if (target.abbTarget && abbTool) {
        joints = await solveAbbExportTarget(context, target.abbTarget, abbTool, result.length ? seed : target.joints, target.configuration!, signal);
      } else {
        const actual = forward(context, target.joints);
        const cached = endpointMatches(context, worldTcp(context, actual.pose), target.pose) && sameConfiguration(actual.configuration, target.configuration);
        joints = cached ? [...target.joints] as JointAngles : (await solveWorldTarget(context, target.pose, seed, target.configuration, signal)).joints;
      }
      abortIfNeeded(signal);
      result.push({ pointName: target.name, joints }); seed = [...joints]; onProgress?.(result.length, targets.length);
    } catch (error) {
      abortIfNeeded(signal);
      throw new Error(`${target.name}：${error instanceof Error ? error.message : '关节目标转换失败。'}`);
    }
  }
  abortIfNeeded(signal);
  return result;
}
