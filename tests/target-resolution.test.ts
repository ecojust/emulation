import { beforeEach, describe, expect, it, vi } from 'vitest';
import chainsJson from './fixtures/catalog/generic-chains.json';
import type { ExtractedSourceTarget, SourceTargetExtraction } from '../src/programming/target-extraction-types';
import { extractSourceTargets } from '../src/programming/target-extraction';
import { inspectEndpoint } from '../src/robot/endpoint-inspection';
import { inspectGenericEndpoint } from '../src/robot/generic-endpoint';
import { getConfiguration } from '../src/robot/configuration';
import { forwardGenericKinematics } from '../src/robot/generic-kinematics';
import { inspectGenericEndpointReference } from '../src/robot/generic-pose-algorithms';
import { forwardKinematics, inverseKinematics, quaternionDistanceDeg } from '../src/robot/kinematics';
import { getRobotModel } from '../src/robot/model';
import { eulerZYXToQuaternion } from '../src/robot/rapid';
import type { GenericChain } from '../src/robot/generic-motion-types';
import type { JointAngles, Pose, RobConf, RobotId } from '../src/robot/types';
import { composePose, identityPose, relativePose } from '../src/workspace/frame-graph';
import type { ProgramPoint } from '../src/workspace/program';
import { createPathModule } from '../src/workspace/path-module';
import { getProgramProfile } from '../src/workspace/program-templates';
import { resolveExtractedTargets, resolvePathJointTargets, type SourceTargetMappings, type TargetResolutionContext } from '../src/workspace/target-resolution';

// Mock the browser/IPC transport only. Candidates and all FK assertions use the
// actual robot algorithms; the transport implementations have separate native tests.
vi.mock('../src/robot/endpoint-inspection', () => ({ inspectEndpoint: vi.fn() }));
vi.mock('../src/robot/generic-endpoint', () => ({ inspectGenericEndpoint: vi.fn() }));

const chains = chainsJson as GenericChain[];
const genericJoints: JointAngles = [20, 15, -25, 25, 35, 10];
const abbJoints: JointAngles = [15, 25, -35, 20, 45, -20];
const base: Pose = { position: [450, -120, 75], orientation: eulerZYXToQuaternion([35, -10, 5]) };
const tool: Pose = { position: [50, -12, 95], orientation: eulerZYXToQuaternion([-15, 10, 25]) };
const reference: Pose = { position: [120, 80, -30], orientation: eulerZYXToQuaternion([30, 10, -15]) };
const mappings = (): SourceTargetMappings => ({ referenceOverrides: {}, toolOverrides: {}, allowJointMapping: false });
function abbContext(modelId: RobotId = 'irb1100-4-0.58'): TargetResolutionContext {
  return { robot: { kind: 'abb', modelId }, basePose: structuredClone(base), toolPose: structuredClone(tool), seedJoints: [...getRobotModel(modelId).readyJoints] };
}
function genericContext(chain = chains[0]): TargetResolutionContext {
  return { robot: { kind: 'generic', chain: structuredClone(chain) }, basePose: structuredClone(base), toolPose: structuredClone(tool), seedJoints: [...genericJoints] };
}
function fk(context: TargetResolutionContext, joints: JointAngles): { pose: Pose; configuration: RobConf | null } {
  if (context.robot.kind === 'generic') return { pose: forwardGenericKinematics(context.robot.chain, joints).pose, configuration: null };
  const model = getRobotModel(context.robot.modelId), actual = forwardKinematics(model, joints);
  return { pose: actual.pose, configuration: getConfiguration(model, joints, actual).configuration };
}
function expectedWorld(context: TargetResolutionContext, joints: JointAngles): Pose { return composePose(composePose(context.basePose, fk(context, joints).pose), context.toolPose); }
function sourceTarget(context: TargetResolutionContext, joints: JointAngles, name = 'P001'): ExtractedSourceTarget {
  const actual = fk(context, joints);
  return { name, from: 0, to: 8, pose: relativePose(reference, composePose(actual.pose, context.toolPose)), joints: null, configuration: actual.configuration,
    reference: { name: 'fixture-frame', pose: structuredClone(reference) }, tool: { name: 'fixture-tool', pose: structuredClone(context.toolPose) }, speedMmPerSecond: 80 };
}
function extraction(context: TargetResolutionContext, targets: readonly ExtractedSourceTarget[]): SourceTargetExtraction {
  return { brand: getProgramProfile(context.robot.kind === 'abb' ? context.robot.modelId : context.robot.chain.modelId).brand, targets, notices: [], requiresJointMapping: false };
}
function pathPoint(context: TargetResolutionContext, joints: JointAngles, pathFrame = identityPose(), name = 'P001'): ProgramPoint {
  return { id: name, pointName: name, pathId: 'path', revision: 0, kind: 'MoveL',
    pose: relativePose(pathFrame, expectedWorld(context, joints)), joints: [...joints], configuration: fk(context, joints).configuration, speedMmPerSecond: 80 };
}
function expectPose(actual: Pose, expected: Pose, mm = 0.01, degrees = 0.001): void {
  expect(Math.hypot(...actual.position.map((value, i) => value - expected.position[i]))).toBeLessThan(mm);
  expect(quaternionDistanceDeg(actual.orientation, expected.orientation)).toBeLessThan(degrees);
}
beforeEach(() => {
  vi.mocked(inspectEndpoint).mockReset().mockImplementation(async request => inverseKinematics(getRobotModel(request.modelId), request.pose, request.seedJoints));
  vi.mocked(inspectGenericEndpoint).mockReset().mockImplementation(async request => inspectGenericEndpointReference(request));
});

describe('selected source targets resolved to independent world Path snapshots', () => {
  for (const modelId of ['irb1100-4-0.58', 'irb1100-4-0.475'] as const) for (const mode of ['definitions', 'motions'] as const) {
    it(`${modelId} round-trips generated ${mode} across rounded zero-degree configuration boundaries`, async () => {
      const context: TargetResolutionContext = { robot: { kind: 'abb', modelId }, basePose: identityPose(), toolPose: identityPose(), seedJoints: [5, 20, -30, 0, 40, 0] };
      const points = [pathPoint(context, [0, 20, -30, 0, 40, 0]), pathPoint(context, [5, 20, -30, 0, 40, 0], identityPose(), 'P002')];
      const generated = createPathModule(modelId, { id: 'path', name: 'Path 1', pointIds: points.map(point => point.id) }, points, 'rapid-rw7', []);
      const source = generated.text, from = source.indexOf(mode === 'definitions' ? 'CONST robtarget P001' : 'MoveL P001');
      const last = source.indexOf(mode === 'definitions' ? 'CONST robtarget P002' : 'MoveL P002'), to = source.indexOf(';', last) + 1;
      const selected = extractSourceTargets({ brand: 'ABB', selection: { source, from, to, defaultSpeedMmPerSecond: 100 } });
      const before = structuredClone(selected);
      const overrides: SourceTargetMappings = { ...mappings(),
        referenceOverrides: Object.fromEntries(selected.targets.filter(point => point.reference.pose === null).map(point => [point.reference.name, identityPose()])),
        toolOverrides: Object.fromEntries(selected.targets.filter(point => point.tool.pose === null).map(point => [point.tool.name, identityPose()])),
      };
      const resolved = await resolveExtractedTargets(selected, overrides, context);
      expect(selected).toEqual(before);
      expect(resolved).toHaveLength(2);
      for (const [index, point] of resolved.entries()) {
        expectPose(point.pose, points[index].pose);
        expect(point.configuration).toEqual([0, 0, 0, 0]);
        expect(fk(context, point.joints).configuration).toEqual(point.configuration);
        expectPose(expectedWorld(context, point.joints), point.pose);
      }
      // Source extraction remains tolerant of the rounded boundary. Precision
      // export must not claim the snapped axes solve that exact RAPID target.
      const imported = resolved.map((point, index) => ({ ...points[index], ...point })), original = structuredClone(imported);
      vi.mocked(inspectEndpoint).mockClear();
      await expect(resolvePathJointTargets(imported, identityPose(), context)).rejects.toThrow('P002：RAPID 目标数值没有满足原 robconf 的精确逆解');
      expect(inspectEndpoint).toHaveBeenCalledTimes(2);
      expect(imported).toEqual(original);
      expect(points.map(point => point.joints)).toEqual([[0, 20, -30, 0, 40, 0], [5, 20, -30, 0, 40, 0]]);
    });
  }

  it.each([0, 3, 5])('allows only an adjacent requested quadrant at the axis %i boundary with verified FK', async axis => {
    const context = abbContext(), joints = [...abbJoints] as JointAngles; joints[axis] = 0.00008;
    const target = sourceTarget(context, joints), requested = [...target.configuration!] as RobConf;
    requested[[0, 3, 5].indexOf(axis)] = -1;
    const desired = { ...target, configuration: requested };
    const candidates = inverseKinematics(getRobotModel('irb1100-4-0.58'), fk(context, joints).pose, joints);
    vi.mocked(inspectEndpoint).mockResolvedValue([candidates[0]]);
    const result = await resolveExtractedTargets(extraction(context, [desired]), mappings(), context);
    expect(result[0].configuration).toEqual(requested);
    expect(fk(context, result[0].joints).configuration).toEqual(requested);
    expect(Math.abs(result[0].joints[axis])).toBeLessThan(0.000001);
    expectPose(expectedWorld(context, result[0].joints), result[0].pose);
    expect(result[0].pose).toEqual(composePose(composePose(context.basePose, reference), target.pose!));
  });

  it('rejects wrong cfx, non-adjacent quadrants and corrections away from a quadrant boundary', async () => {
    const context = abbContext(), joints: JointAngles = [15, 25, -35, 20, 45, -0.01], target = sourceTarget(context, joints);
    const candidate = inverseKinematics(getRobotModel('irb1100-4-0.58'), fk(context, joints).pose, joints)[0];
    vi.mocked(inspectEndpoint).mockResolvedValue([candidate]);
    for (const configuration of [[0, 0, 0, 0], [0, 0, -1, 2], [0, 0, 3, 0]] as RobConf[]) {
      await expect(resolveExtractedTargets(extraction(context, [{ ...target, configuration }]), mappings(), context)).rejects.toThrow('robconf');
    }
    vi.mocked(inspectEndpoint).mockResolvedValue([]);
    await expect(resolveExtractedTargets(extraction(context, [target]), mappings(), context)).rejects.toThrow('robconf');
  });

  it('rejects a small boundary correction when the current TCP offset would exceed FK tolerance', async () => {
    const context: TargetResolutionContext = { ...abbContext(), toolPose: { position: [50000, 0, 0], orientation: [1, 0, 0, 0] } };
    const joints: JointAngles = [15, 25, -35, 20, 45, -0.0005], target = sourceTarget(context, joints);
    const candidate = inverseKinematics(getRobotModel('irb1100-4-0.58'), fk(context, joints).pose, joints)[0];
    vi.mocked(inspectEndpoint).mockResolvedValue([candidate]);
    await expect(resolveExtractedTargets(extraction(context, [{ ...target, configuration: [0, 0, 0, 0] }]), mappings(), context)).rejects.toThrow('robconf');
  });

  it.each(['irb1100-4-0.58', 'irb1100-4-0.475'] as const)('resolves %s with rotated base, reference and nonzero TCP exactly once', async modelId => {
    const context = abbContext(modelId), source = extraction(context, [sourceTarget(context, abbJoints)]), original = structuredClone({ source, context });
    const progress = vi.fn(), result = await resolveExtractedTargets(source, mappings(), context, undefined, progress);
    expect(result).toHaveLength(1);
    expectPose(result[0].pose, expectedWorld(context, abbJoints));
    expect(result[0].configuration).toEqual(source.targets[0].configuration);
    expect(result[0].speedMmPerSecond).toBe(80);
    expectPose(fk(context, result[0].joints).pose, fk(context, abbJoints).pose);
    const request = vi.mocked(inspectEndpoint).mock.calls[0][0];
    expectPose(request.pose, fk(context, abbJoints).pose);
    expect(progress.mock.calls).toEqual([[0, 1], [1, 1]]);
    expect({ source, context }).toEqual(original);
  });

  it('keeps an explicitly requested ABB branch even when another branch is closer to the seed', async () => {
    const context = abbContext(), model = getRobotModel('irb1100-4-0.58'), pose = forwardKinematics(model, abbJoints).pose;
    const choices = inverseKinematics(model, pose, abbJoints), sourceConf = fk(context, abbJoints).configuration;
    const other = choices.find(candidate => candidate.configuration.some((v, i) => v !== sourceConf![i]))!;
    expect(other).toBeTruthy();
    const target = { ...sourceTarget(context, abbJoints), configuration: other.configuration };
    const result = await resolveExtractedTargets(extraction(context, [target]), mappings(), { ...context, seedJoints: [...abbJoints] });
    expect(result[0].configuration).toEqual(other.configuration);
    expect(result[0].configuration).not.toEqual(sourceConf);
    expectPose(expectedWorld(context, result[0].joints), expectedWorld(context, abbJoints));
  });

  it.each(chains)('preserves exact $modelId joint values, repeats and order without re-solving', async chain => {
    const context = genericContext(chain), first = sourceTarget(context, genericJoints);
    const target: ExtractedSourceTarget = { ...first, pose: null, joints: [...genericJoints], reference: { name: 'UF does not affect joint coordinates', pose: null } };
    const source = { ...extraction(context, [target, { ...target, name: 'repeat' }]), requiresJointMapping: true };
    await expect(resolveExtractedTargets(source, mappings(), context)).rejects.toThrow('映射');
    const original = structuredClone(source), result = await resolveExtractedTargets(source, { ...mappings(), allowJointMapping: true }, context);
    expect(result.map(point => point.joints)).toEqual([genericJoints, genericJoints]);
    expect(result.every(point => point.configuration === null)).toBe(true);
    expectPose(result[0].pose, expectedWorld(context, genericJoints));
    expect(inspectGenericEndpoint).not.toHaveBeenCalled();
    expect(inspectEndpoint).not.toHaveBeenCalled();
    result[0].joints[0] = -50;
    expect(source).toEqual(original);
    expect(result[1].joints).toEqual(genericJoints);
  });

  it('resolves generic Cartesian poses through the generic endpoint interface and preserves targets', async () => {
    const context = genericContext(), joints = [...genericJoints] as JointAngles; joints[0] += 2;
    const target = sourceTarget(context, joints), source = extraction(context, [target]);
    const result = await resolveExtractedTargets(source, mappings(), context);
    expect(inspectGenericEndpoint).toHaveBeenCalledTimes(1);
    expect(inspectEndpoint).not.toHaveBeenCalled();
    expect(result[0].configuration).toBeNull();
    expectPose(result[0].pose, expectedWorld(context, joints), 1e-7, 1e-5);
    expectPose(expectedWorld(context, result[0].joints), result[0].pose, 0.001001, 0.00058);
  });

  it('requires unresolved frame/tool mappings and refuses a silently substituted tool', async () => {
    const context = abbContext(), target = sourceTarget(context, abbJoints);
    const unknown = { ...target, reference: { name: 'fixture-frame', pose: null }, tool: { name: 'fixture-tool', pose: null } };
    const source = extraction(context, [unknown]);
    await expect(resolveExtractedTargets(source, mappings(), context)).rejects.toThrow('源工具');
    await expect(resolveExtractedTargets(source, { ...mappings(), toolOverrides: { 'fixture-tool': tool } }, context)).rejects.toThrow('源坐标系');
    await expect(resolveExtractedTargets(source, { ...mappings(), referenceOverrides: { 'fixture-frame': reference }, toolOverrides: { 'fixture-tool': identityPose() } }, context)).rejects.toThrow('与当前场景工具不一致');
    const result = await resolveExtractedTargets(source, { ...mappings(), referenceOverrides: { 'fixture-frame': reference }, toolOverrides: { 'fixture-tool': tool } }, context);
    expectPose(result[0].pose, expectedWorld(context, abbJoints));
    // Literal source transforms cannot be overridden to turn a mismatched tool into a match.
    await expect(resolveExtractedTargets(extraction(context, [{ ...target, tool: { name: 'fixed', pose: identityPose() } }]), { ...mappings(), toolOverrides: { fixed: tool } }, context)).rejects.toThrow('不一致');
  });

  it('refuses unreachable or unmatched configurations without returning a partial Path', async () => {
    const context = abbContext(), valid = sourceTarget(context, abbJoints), bad = { ...valid, name: 'P002', configuration: [999, 0, 0, 0] as RobConf };
    const source = extraction(context, [valid, bad]), original = structuredClone(source), progress = vi.fn();
    await expect(resolveExtractedTargets(source, mappings(), context, undefined, progress)).rejects.toThrow('P002');
    expect(progress.mock.calls).toEqual([[0, 2], [1, 2]]);
    expect(source).toEqual(original);
  });

  it('never silently falls back to a reference solve on native endpoint failure', async () => {
    const context = abbContext(); vi.mocked(inspectEndpoint).mockRejectedValue(new Error('native unavailable'));
    await expect(resolveExtractedTargets(extraction(context, [sourceTarget(context, abbJoints)]), mappings(), context)).rejects.toThrow('native unavailable');
    expect(inspectGenericEndpoint).not.toHaveBeenCalled();
  });

  it('rejects corrupt solver output using actual FK at the integration boundary', async () => {
    const context = abbContext(), target = sourceTarget(context, abbJoints);
    vi.mocked(inspectEndpoint).mockResolvedValue(inverseKinematics(getRobotModel('irb1100-4-0.58'), forwardKinematics(getRobotModel('irb1100-4-0.58'), [20, 20, -30, 10, 40, 10]).pose, context.seedJoints));
    await expect(resolveExtractedTargets(extraction(context, [target]), mappings(), context)).rejects.toThrow('正运动学复核');
  });

  it('copies all inputs before an async solve so in-place edits cannot contaminate later targets', async () => {
    const context = abbContext(), a = sourceTarget(context, abbJoints), b = sourceTarget(context, [16, 25, -35, 20, 45, -20], 'P002');
    const source = extraction(context, [a, b]), originalSecond = expectedWorld(context, [16, 25, -35, 20, 45, -20]);
    vi.mocked(inspectEndpoint).mockImplementationOnce(async request => {
      context.basePose.position[0] += 1000; a.pose!.position[0] += 1000; b.pose!.position[0] += 1000;
      return inverseKinematics(getRobotModel(request.modelId), request.pose, request.seedJoints);
    });
    const result = await resolveExtractedTargets(source, mappings(), context);
    expectPose(result[1].pose, originalSecond);
  });

  it('honors abort before work, after awaited solves, and from progress callbacks', async () => {
    const context = abbContext(), source = extraction(context, [sourceTarget(context, abbJoints)]), aborted = new AbortController(); aborted.abort();
    await expect(resolveExtractedTargets(source, mappings(), context, aborted.signal)).rejects.toMatchObject({ name: 'AbortError' });
    expect(inspectEndpoint).not.toHaveBeenCalled();
    const pending = new AbortController();
    vi.mocked(inspectEndpoint).mockImplementationOnce(async request => { pending.abort(); return inverseKinematics(getRobotModel(request.modelId), request.pose, request.seedJoints); });
    await expect(resolveExtractedTargets(source, mappings(), context, pending.signal)).rejects.toMatchObject({ name: 'AbortError' });
    const atEnd = new AbortController();
    await expect(resolveExtractedTargets(source, mappings(), context, atEnd.signal, done => { if (done) atEnd.abort(); })).rejects.toMatchObject({ name: 'AbortError' });
  });

  it('validates the entire input before solving and rejects invalid ranges and brand metadata', async () => {
    const context = abbContext(), valid = sourceTarget(context, abbJoints);
    for (const bad of [
      { ...valid, joints: [1, 2, 3, 4, 5, 6] as JointAngles },
      { ...valid, pose: { ...valid.pose!, position: [NaN, 0, 0] as Pose['position'] } },
      { ...valid, pose: { ...valid.pose!, orientation: [2, 0, 0, 0] as Pose['orientation'] } },
      { ...valid, speedMmPerSecond: 0 }, { ...valid, configuration: null },
    ]) await expect(resolveExtractedTargets(extraction(context, [valid, bad]), mappings(), context)).rejects.toThrow();
    expect(inspectEndpoint).not.toHaveBeenCalled();
    await expect(resolveExtractedTargets(extraction(context, []), mappings(), context)).rejects.toThrow('1 至 256');
    await expect(resolveExtractedTargets(extraction(context, Array(257).fill(valid)), mappings(), context)).rejects.toThrow('1 至 256');
    await expect(resolveExtractedTargets({ ...extraction(context, [valid]), brand: 'Yaskawa' }, mappings(), context)).rejects.toThrow('品牌');
    const generic = genericContext(), joint = { ...sourceTarget(generic, genericJoints), pose: null, joints: [9999, 0, 0, 0, 0, 0] as JointAngles };
    await expect(resolveExtractedTargets(extraction(generic, [joint]), mappings(), generic)).rejects.toThrow('限位');
  });
});

describe('Path Joint Target export against current frames', () => {
  it('re-solves serialized ABB targets while preserving the branch and full-turn axes', async () => {
    const context = abbContext(), joints: JointAngles = [15, 25, -35, 20, 45, 340], pathFrame = composePose(base, reference), point = pathPoint(context, joints, pathFrame);
    const original = structuredClone(point), result = await resolvePathJointTargets([point], pathFrame, context);
    expect(result[0].pointName).toBe('P001');
    expect(result[0].joints).not.toEqual(joints);
    expect(result[0].joints[5]).toBeCloseTo(340, 3);
    expect(fk(context, result[0].joints).configuration).toEqual(point.configuration);
    expect(inspectEndpoint).toHaveBeenCalledTimes(1);
    expectPose(fk(context, result[0].joints).pose, vi.mocked(inspectEndpoint).mock.calls[0][0].pose, 1e-6, 1e-5);
    result[0].joints[5] = -20;
    expect(point).toEqual(original);
  });

  it.each(chains)('exports $modelId cached axes in Path order without modifying the Path', async chain => {
    const context = genericContext(chain), other = [...genericJoints] as JointAngles; other[0] += 1;
    const frame = composePose(base, reference), points = [pathPoint(context, other, frame, 'P004'), pathPoint(context, genericJoints, frame, 'P001')], original = structuredClone(points);
    const result = await resolvePathJointTargets(points, frame, context);
    expect(result.map(point => point.pointName)).toEqual(['P004', 'P001']);
    expect(result.map(point => point.joints)).toEqual([other, genericJoints]);
    expect(inspectGenericEndpoint).not.toHaveBeenCalled();
    expect(points).toEqual(original);
  });

  it('re-solves stale joints after frame changes while retaining target pose and required ABB configuration', async () => {
    const context = abbContext(), originalJoints: JointAngles = [15, 25, -35, 20, 45, -20], targetJoints: JointAngles = [16, 25, -35, 20, 45, -20];
    const sourceWorld = expectedWorld(context, originalJoints), targetWorld = expectedWorld(context, targetJoints);
    const frame = composePose(targetWorld, relativePose(sourceWorld, identityPose()));
    const point = pathPoint(context, originalJoints), original = structuredClone(point);
    const result = await resolvePathJointTargets([point], frame, context);
    expect(inspectEndpoint).toHaveBeenCalledTimes(1);
    expectPose(expectedWorld(context, result[0].joints), targetWorld);
    expect(fk(context, result[0].joints).configuration).toEqual(point.configuration);
    expect(point).toEqual(original);
    expect(result[0].joints).not.toEqual(point.joints);
  });

  it('re-solves stale generic snapshots using the current tool without changing source coordinates', async () => {
    const context = genericContext(), joints: JointAngles = [21, 15, -25, 25, 35, 10], point = pathPoint(context, joints);
    point.joints = [...genericJoints];
    const original = structuredClone(point), result = await resolvePathJointTargets([point], identityPose(), context);
    expect(inspectGenericEndpoint).toHaveBeenCalledTimes(1);
    expectPose(expectedWorld(context, result[0].joints), point.pose, 0.001001, 0.00058);
    expect(point).toEqual(original);
  });

  it('re-solves the same saved TCP target after the current tool offset changes', async () => {
    const before = abbContext(), point = pathPoint(before, abbJoints), context = structuredClone(before);
    context.toolPose.position[0] += 1;
    const original = structuredClone(point), result = await resolvePathJointTargets([point], identityPose(), context);
    expect(inspectEndpoint).toHaveBeenCalledTimes(1);
    expect(result[0].joints).not.toEqual(point.joints);
    expectPose(expectedWorld(context, result[0].joints), original.pose);
    expect(point).toEqual(original);
  });

  it('does not leak a partial joint export when a later target cannot be resolved', async () => {
    const context = abbContext(), first = pathPoint(context, abbJoints), second = { ...pathPoint(context, abbJoints, identityPose(), 'P002'), pose: { position: [900000, 0, 0], orientation: [1, 0, 0, 0] } as Pose };
    const points = [first, second], original = structuredClone(points), progress = vi.fn();
    await expect(resolvePathJointTargets(points, identityPose(), context, undefined, progress)).rejects.toThrow('P002');
    expect(progress.mock.calls).toEqual([[0, 2], [1, 2]]);
    expect(points).toEqual(original);
  });

  it('does not accept a matching pose with a mismatched cached ABB branch', async () => {
    const context = abbContext(), point = pathPoint(context, abbJoints);
    point.configuration = [999, 0, 0, 0];
    await expect(resolvePathJointTargets([point], identityPose(), context)).rejects.toThrow('robconf');
    expect(inspectEndpoint).toHaveBeenCalledTimes(1);
  });

  it('requires nonempty solved points, valid cached joints and a bounded rigid frame', async () => {
    const context = abbContext(), point = pathPoint(context, abbJoints);
    await expect(resolvePathJointTargets([], identityPose(), context)).rejects.toThrow('1 至 4096');
    await expect(resolvePathJointTargets(Array(4097).fill(point), identityPose(), context)).rejects.toThrow('1 至 4096');
    await expect(resolvePathJointTargets([{ ...point, joints: [NaN, 0, 0, 0, 0, 0] }], identityPose(), context)).rejects.toThrow('限位');
    await expect(resolvePathJointTargets([point], { position: [Infinity, 0, 0], orientation: [1, 0, 0, 0] }, context)).rejects.toThrow('坐标');
    await expect(resolvePathJointTargets([{ ...point, configuration: null }], identityPose(), context)).rejects.toThrow('robconf');
    expect(inspectEndpoint).not.toHaveBeenCalled();
  });

  it('honors cancellation during ABB re-solving and never returns the completed prefix', async () => {
    const context = abbContext(), point = pathPoint(context, abbJoints), controller = new AbortController();
    await expect(resolvePathJointTargets([point, { ...point, pointName: 'P002' }], identityPose(), context, controller.signal, done => { if (done === 1) controller.abort(); })).rejects.toMatchObject({ name: 'AbortError' });
    expect(inspectEndpoint).toHaveBeenCalledTimes(1);
  });
});
