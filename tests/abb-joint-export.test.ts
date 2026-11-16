import { invoke } from '@tauri-apps/api/core';
import { execFileSync } from 'node:child_process';
import { existsSync, readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { beforeEach, describe, expect, it, vi } from 'vitest';
import { getConfiguration } from '../src/robot/configuration';
import type { EndpointInspectionRequest } from '../src/robot/endpoint-inspection';
import { getRobotModel } from '../src/robot/model';
import { eulerZYXToQuaternion } from '../src/robot/rapid';
import type { FKResult, IKSolution, JointAngles, Pose, Quaternion, RobConf } from '../src/robot/types';
import { composePose, identityPose, inversePose, relativePose } from '../src/workspace/frame-graph';
import { formatJointTargets } from '../src/workspace/joint-targets';
import { createPathModule } from '../src/workspace/path-module';
import type { ProgramPoint } from '../src/workspace/program';
import { resolvePathJointTargets, type TargetResolutionContext } from '../src/workspace/target-resolution';

// Only IPC is replaced. The production desktop request/result validators and
// export resolver still run, and every inverse solution comes from real Rust.
vi.mock('@tauri-apps/api/core', () => ({ isTauri: () => true, invoke: vi.fn() }));

const modelId = 'irb1100-4-0.58' as const;
const model = getRobotModel(modelId);
const nativePath = process.env.EMULATION_NATIVE_CORE || resolve(
  process.env.CARGO_TARGET_DIR || 'target', 'debug', process.platform === 'win32' ? 'core-cli.exe' : 'core-cli',
);
function native<T>(command: unknown): T {
  if (!existsSync(nativePath)) throw new Error(`ABB export regression requires the actual Rust executable: ${nativePath}. Build core-cli first.`);
  const output = execFileSync(nativePath, {
    input: JSON.stringify(command) + '\n', encoding: 'utf8', maxBuffer: 4 * 1024 * 1024, timeout: 15_000,
  });
  const response = JSON.parse(output.trim());
  if (response.error) throw new Error(response.error);
  return response.result as T;
}
function fk(joints: JointAngles) { return native<FKResult>({ op: 'fk', modelId, joints }); }
function configuration(joints: JointAngles): RobConf {
  const actual = getConfiguration(model, joints, fk(joints));
  expect(actual.singular).toBe(false);
  expect(actual.configuration).not.toBeNull();
  return actual.configuration!;
}
function context(seedJoints: JointAngles): TargetResolutionContext {
  return { robot: { kind: 'abb', modelId }, basePose: identityPose(), toolPose: identityPose(), seedJoints: [...seedJoints] };
}
function point(joints: JointAngles, pose: Pose, conf: RobConf, pointName = 'P007'): ProgramPoint {
  return { id: pointName, pointName, pathId: 'path', revision: 0, kind: 'MoveL', pose,
    joints: [...joints], configuration: [...conf], speedMmPerSecond: 80 };
}
function moduleText(points: ProgramPoint[], current: TargetResolutionContext, pathFrame = identityPose()) {
  return createPathModule(modelId, { id: 'path', name: 'Path 1', pointIds: points.map(value => value.id) }, points, 'rapid-rw7', [], {
    toolPose: current.toolPose, referencePose: relativePose(current.basePose, pathFrame),
  }).text;
}

// Read the actual emitted literals rather than deriving expected values through
// the serializer under test. Generated declarations use JSON-compatible arrays.
function literal<T>(source: string, type: string, name: string): T {
  const match = new RegExp(`^\\s*(?:CONST|PERS)\\s+${type}\\s+${name}\\s*:=\\s*(.+);\\s*$`, 'm').exec(source);
  if (!match) throw new Error(`Missing generated ${type} ${name}`);
  return JSON.parse(match[1].replace(/\bTRUE\b/g, 'true').replace(/\bFALSE\b/g, 'false')) as T;
}
type PoseLiteral = [Pose['position'], Quaternion];
type RobtargetLiteral = [Pose['position'], Quaternion, RobConf, number[]];
function storedPose(value: PoseLiteral): Pose {
  return { position: value[0].map(Math.fround) as Pose['position'], orientation: value[1].map(Math.fround) as Quaternion };
}
function emittedJoints(source: string, name: string): JointAngles {
  return literal<[JointAngles, number[]]>(source, 'jointtarget', `J_${name}`)[0].map(Math.fround) as JointAngles;
}
function rotationErrorDeg(first: Quaternion, second: Quaternion) {
  const a = first.map(value => value / Math.hypot(...first));
  let b = second.map(value => value / Math.hypot(...second));
  if (a.reduce((sum, value, index) => sum + value * b[index], 0) < 0) b = b.map(value => -value);
  return 4 * Math.atan2(Math.hypot(...a.map((value, index) => value - b[index])),
    Math.hypot(...a.map((value, index) => value + b[index]))) * 180 / Math.PI;
}
function expectPose(actual: Pose, expected: Pose, orientationTolerance = 0.00001) {
  expect(Math.hypot(...actual.position.map((value, index) => value - expected.position[index]))).toBeLessThan(0.0001);
  expect(rotationErrorDeg(actual.orientation, expected.orientation)).toBeLessThan(orientationTolerance);
}

const controllerFields = new Map(readFileSync(new URL('./fixtures/robotstudio-roundtrip-p007.txt', import.meta.url), 'utf8')
  .trim().split(/\r?\n/).map(line => { const at = line.indexOf('='); return [line.slice(0, at), Number(line.slice(at + 1))]; }));
function controllerJoints(prefix: string): JointAngles {
  return Array.from({ length: 6 }, (_, index) => controllerFields.get(`${prefix}.robax.rax_${index + 1}`)!) as JointAngles;
}
function p007(): ProgramPoint {
  return point(controllerJoints('DiagEmuJoints'), { position: [399.047, 104.44, 450.658], orientation: [0.5, 0, 0.866025404, 0] }, [0, -1, 0, 0]);
}
const inspections = () => vi.mocked(invoke).mock.calls.filter(([command]) => command === 'inspect_endpoint');

beforeEach(() => {
  vi.mocked(invoke).mockReset().mockImplementation(async (command, args) => {
    if (command === 'cancel_motion') return undefined;
    if (command !== 'inspect_endpoint') throw new Error(`Unexpected native command: ${command}`);
    const { request } = args as { request: EndpointInspectionRequest };
    return native<IKSolution[]>({ op: 'inspect', request });
  });
});

describe('ABB Joint Target export through the real native endpoint pipeline', () => {
  it('re-solves the emitted P007 robtarget and improves agreement with the reported CalcJointT values', async () => {
    const original = p007(), current = context(original.joints), before = structuredClone({ original, current });
    const target = literal<RobtargetLiteral>(moduleText([original], current), 'robtarget', 'P007');
    const expectedPose = storedPose([target[0], target[1]]);
    for (const [index, axis] of ['x', 'y', 'z'].entries()) {
      expect(expectedPose.position[index]).toBeCloseTo(controllerFields.get(`DiagInput.trans.${axis}`)!, 10);
    }
    const resolved = await resolvePathJointTargets([original], identityPose(), current);
    expect(inspections()).toHaveLength(1);
    expect(resolved[0].joints).not.toEqual(original.joints);
    const emitted = emittedJoints(formatJointTargets(modelId, resolved).text, 'P007');
    const expected = controllerJoints('DiagCalcJoints');
    // Independent actual controller values, not a solver-generated golden.
    expect(Math.max(...emitted.map((value, index) => Math.abs(value - expected[index])))).toBeLessThan(0.00001);
    expect(configuration(emitted)).toEqual(target[2]);
    expectPose(fk(emitted).pose, expectedPose);
    expect({ original, current }).toEqual(before);
  });

  it('resolves all 26 original sample endpoints against their emitted targets without changing source data', async () => {
    const sample = readFileSync(new URL('./fixtures/robotstudio-path-sample.txt', import.meta.url), 'utf8');
    const names = [...sample.matchAll(/^CONST robtarget (P\d{3}) :=/gm)].map(match => match[1]);
    expect(names).toHaveLength(26);
    const points = names.map(name => {
      const target = literal<RobtargetLiteral>(sample, 'robtarget', name);
      const cached = literal<[JointAngles, number[]]>(sample, 'jointtarget', `J_${name}`)[0];
      return point(cached, { position: target[0], orientation: target[1] }, target[2], name);
    });
    const current = context(points[0].joints), before = structuredClone({ points, current });
    const source = moduleText(points, current), progress = vi.fn();
    const resolved = await resolvePathJointTargets(points, identityPose(), current, undefined, progress);
    expect(resolved.map(value => value.pointName)).toEqual(names);
    expect(inspections()).toHaveLength(26);
    expect(progress.mock.calls).toEqual(Array.from({ length: 27 }, (_, index) => [index, 26]));
    const exported = formatJointTargets(modelId, resolved).text;
    for (const [index, name] of names.entries()) {
      const target = literal<RobtargetLiteral>(source, 'robtarget', name);
      const emitted = emittedJoints(exported, name);
      expect(configuration(emitted)).toEqual(target[2]);
      // A4/A6 reach over 128 degrees in this sample, where float32 joint storage
      // has a larger angular step than at P007. Check the emitted representation.
      expectPose(fk(emitted).pose, storedPose([target[0], target[1]]), 0.00003);
      if (index > 0) {
        const request = (inspections()[index][1] as { request: EndpointInspectionRequest }).request;
        expect(request.seedJoints).toEqual(resolved[index - 1].joints);
      }
    }
    expect({ points, current }).toEqual(before);
    // These checks establish endpoint consistency only. They neither plan the
    // connecting MoveL segments nor claim controller or collision acceptance.
  });

  it('uses the emitted tool and reference transforms once and preserves the requested full-turn branch', async () => {
    const joints: JointAngles = [15, 25, -35, 20, 45, 340];
    const current: TargetResolutionContext = { ...context(joints),
      basePose: { position: [450.1234567, -120.7654321, 75.3344556], orientation: eulerZYXToQuaternion([35.1234, -10.2233, 5.7788]) },
      toolPose: { position: [50.8765432, -12.1234567, 95.2233445], orientation: eulerZYXToQuaternion([-15.1234, 10.2233, 25.4455]) },
    };
    const reference: Pose = { position: [120.9988776, 80.1122334, -30.5566778], orientation: eulerZYXToQuaternion([30.9876, 10.4567, -15.2345]) };
    const pathFrame = composePose(current.basePose, reference);
    const worldTarget = composePose(composePose(current.basePose, fk(joints).pose), current.toolPose);
    const original = point(joints, relativePose(pathFrame, worldTarget), configuration(joints), 'P001');
    const before = structuredClone({ original, current, pathFrame });
    const source = moduleText([original], current, pathFrame);
    const target = literal<RobtargetLiteral>(source, 'robtarget', 'P001');
    const tool = literal<[boolean, PoseLiteral, unknown]>(source, 'tooldata', 'SimTool');
    const frame = literal<[boolean, boolean, string, PoseLiteral, PoseLiteral]>(source, 'wobjdata', 'SimFrame');
    const controllerTool = storedPose(tool[1]);
    const controllerFrame = composePose(storedPose(frame[3]), storedPose(frame[4]));
    const expectedTcpInBase = composePose(controllerFrame, storedPose([target[0], target[1]]));
    const resolved = await resolvePathJointTargets([original], pathFrame, current);
    expect(inspections()).toHaveLength(1);
    const request = (inspections()[0][1] as { request: EndpointInspectionRequest }).request;
    expectPose(request.pose, composePose(expectedTcpInBase, inversePose(controllerTool)));
    const emitted = emittedJoints(formatJointTargets(modelId, resolved).text, 'P001');
    expect(emitted[5]).toBeGreaterThan(330);
    expect(configuration(emitted)).toEqual(target[2]);
    expectPose(composePose(fk(emitted).pose, controllerTool), expectedTcpInBase);
    expect({ original, current, pathFrame }).toEqual(before);
  });

  it.each(['tool', 'reference'] as const)('matches emitted %s quaternions at a normalization/rounding tie', async component => {
    const joints: JointAngles = [15, 25, -35, 20, 45, 340];
    const tie: Quaternion = [0.9999999999999999, 1.55e-8, 0, 0];
    const current: TargetResolutionContext = { ...context(joints),
      toolPose: { position: [50, -12, 95], orientation: component === 'tool' ? tie : [1, 0, 0, 0] },
    };
    const pathFrame: Pose = { position: [120, 80, -30], orientation: component === 'reference' ? tie : [1, 0, 0, 0] };
    const worldTarget = composePose(fk(joints).pose, current.toolPose);
    const original = point(joints, relativePose(pathFrame, worldTarget), configuration(joints), 'P001');
    const before = structuredClone({ original, current, pathFrame });
    const source = moduleText([original], current, pathFrame);
    const target = literal<RobtargetLiteral>(source, 'robtarget', 'P001');
    const tool = literal<[boolean, PoseLiteral, unknown]>(source, 'tooldata', 'SimTool');
    const frame = literal<[boolean, boolean, string, PoseLiteral, PoseLiteral]>(source, 'wobjdata', 'SimFrame');
    const controllerTool = storedPose(tool[1]);
    const controllerFrame = composePose(storedPose(frame[3]), storedPose(frame[4]));
    const expected = composePose(composePose(controllerFrame, storedPose([target[0], target[1]])), inversePose(controllerTool));
    await resolvePathJointTargets([original], pathFrame, current);
    expect(inspections()).toHaveLength(1);
    const request = (inspections()[0][1] as { request: EndpointInspectionRequest }).request;
    // One extra normalization can change a q9 token from 0.000000015 to
    // 0.000000016; use a bound that catches that difference before IK.
    expect(rotationErrorDeg(request.pose.orientation, expected.orientation)).toBeLessThan(1e-10);
    expect(Math.hypot(...request.pose.position.map((value, index) => value - expected.position[index]))).toBeLessThan(1e-10);
    expect({ original, current, pathFrame }).toEqual(before);
  });

  it('rejects an absent exact robconf at a rounded zero-degree boundary instead of adjusting the target solution', async () => {
    const joints: JointAngles = [5, 20, -30, 0, 40, 0], current = context(joints);
    const original = point(joints, fk(joints).pose, configuration(joints), 'P001'), before = structuredClone(original);
    const target = literal<RobtargetLiteral>(moduleText([original], current), 'robtarget', 'P001');
    const candidates = native<IKSolution[]>({ op: 'inspect', request: { modelId, pose: storedPose([target[0], target[1]]), seedJoints: joints } });
    expect(candidates.length).toBeGreaterThan(0);
    expect(candidates.some(candidate => candidate.configuration.every((value, index) => value === target[2][index]))).toBe(false);
    await expect(resolvePathJointTargets([original], identityPose(), current)).rejects.toThrow(/robconf|配置/);
    expect(inspections()).toHaveLength(1);
    expect(original).toEqual(before);
  });

  it('rejects a valid native branch whose emitted float32 joint angle crosses a configuration boundary', async () => {
    const joints: JointAngles = [20.776717, 25, -35, 89.9999999, 45, -20], current = context(joints);
    const original = point(joints, fk(joints).pose, configuration(joints), 'P001'), before = structuredClone(original);
    const target = literal<RobtargetLiteral>(moduleText([original], current), 'robtarget', 'P001');
    const candidates = native<IKSolution[]>({ op: 'inspect', request: { modelId, pose: storedPose([target[0], target[1]]), seedJoints: joints } });
    const matching = candidates.filter(candidate => candidate.configuration.every((value, index) => value === target[2][index]));
    expect(matching).toHaveLength(1);
    const exported = formatJointTargets(modelId, [{ pointName: 'P001', joints: matching[0].joints }]);
    const decimalJoints = literal<[JointAngles, number[]]>(exported.text, 'jointtarget', 'J_P001')[0];
    expect(decimalJoints[3]).toBeLessThan(90);
    expect(configuration(decimalJoints)).toEqual(target[2]);
    const storedJoints = emittedJoints(exported.text, 'P001');
    expect(storedJoints[3]).toBe(90);
    expect(configuration(storedJoints)[1]).toBe(1);
    expect(target[2][1]).toBe(0);
    await expect(resolvePathJointTargets([original], identityPose(), current)).rejects.toThrow(/robconf|配置/);
    expect(inspections()).toHaveLength(1);
    expect(original).toEqual(before);
  });

  it('returns no completed prefix when export is cancelled after the first native resolution', async () => {
    const first = p007(), second = { ...structuredClone(first), id: 'P008', pointName: 'P008' };
    const points = [first, second], before = structuredClone(points), controller = new AbortController(), progress = vi.fn((done: number) => {
      if (done === 1) controller.abort();
    });
    await expect(resolvePathJointTargets(points, identityPose(), context(first.joints), controller.signal, progress)).rejects.toMatchObject({ name: 'AbortError' });
    expect(inspections()).toHaveLength(1);
    expect(progress.mock.calls.map(([done]) => done)).toEqual([0, 1]);
    expect(points).toEqual(before);
  });

  it('does not reuse valid cached joints or fall back to browser IK when the native engine fails', async () => {
    const original = p007(), before = structuredClone(original);
    vi.mocked(invoke).mockRejectedValueOnce('native endpoint unavailable');
    await expect(resolvePathJointTargets([original], identityPose(), context(original.joints))).rejects.toThrow('native endpoint unavailable');
    expect(inspections()).toHaveLength(1);
    expect(original).toEqual(before);
  });
});
