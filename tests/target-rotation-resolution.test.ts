import { invoke } from '@tauri-apps/api/core';
import { execFileSync } from 'node:child_process';
import { existsSync } from 'node:fs';
import { resolve } from 'node:path';
import { beforeEach, describe, expect, it, vi } from 'vitest';
import chainsJson from './fixtures/catalog/generic-chains.json';
import { getConfiguration } from '../src/robot/configuration';
import type { EndpointInspectionRequest } from '../src/robot/endpoint-inspection';
import { forwardGenericKinematics } from '../src/robot/generic-kinematics';
import type { GenericChain, GenericEndpointRequest, GenericIkSolution } from '../src/robot/generic-motion-types';
import { forwardKinematics, quaternionDistanceDeg, quaternionToMatrix } from '../src/robot/kinematics';
import { getRobotModel } from '../src/robot/model';
import { eulerZYXToQuaternion } from '../src/robot/rapid';
import type { IKSolution, JointAngles, Pose, RobotId } from '../src/robot/types';
import { composePose, identityPose, relativePose } from '../src/workspace/frame-graph';
import type { ProgramPoint } from '../src/workspace/program';
import { rotateTargetLocalZ } from '../src/workspace/target-rotation';
import { resolveTargetLocalZRotation, type TargetLocalZRotationInput } from '../src/workspace/target-rotation-resolution';

// Only the native IPC bridge is replaced. Production request/result validators
// run unchanged and actual Rust supplies all normal-case inverse solutions.
vi.mock('@tauri-apps/api/core', () => ({ isTauri: () => true, invoke: vi.fn() }));

const nativePath = process.env.EMULATION_NATIVE_CORE || resolve(process.env.CARGO_TARGET_DIR || 'target', 'debug', process.platform === 'win32' ? 'core-cli.exe' : 'core-cli');
function native<T>(command: unknown): T {
  if (!existsSync(nativePath)) throw new Error(`Target rotation regression requires the actual Rust core-cli: ${nativePath}. Build core-cli first.`);
  const output = execFileSync(nativePath, { input: JSON.stringify(command) + '\n', encoding: 'utf8', maxBuffer: 4 * 1024 * 1024, timeout: 15_000 });
  const response = JSON.parse(output.trim());
  if (response.error) throw new Error(response.error);
  return response.result as T;
}
function nativeReply(command: string, args: unknown): unknown {
  if (command === 'cancel_motion') return undefined;
  const { request } = args as { request: EndpointInspectionRequest | GenericEndpointRequest };
  if (command === 'inspect_endpoint') return native<IKSolution[]>({ op: 'inspect', request });
  if (command === 'inspect_generic_endpoint') return native<GenericIkSolution[]>({ op: 'generic_inspect', request });
  throw new Error(`Unexpected native command: ${command}`);
}
beforeEach(() => { vi.mocked(invoke).mockReset().mockImplementation(async (command, args) => nativeReply(command, args)); });

const originalJoints: JointAngles = [20, 20, -40, 25, 40, 10];
const base: Pose = { position: [110, -70, 45], orientation: eulerZYXToQuaternion([30, -15, 8]) };
const tool: Pose = { position: [25, -8, 40], orientation: eulerZYXToQuaternion([-15, 10, 20]) };
const pathFrame: Pose = { position: [-50, 40, 10], orientation: eulerZYXToQuaternion([13, 24, -7]) };
function input(modelId: string = 'irb1100-4-0.58', joints: JointAngles = originalJoints, angle = 5, framed = true): TargetLocalZRotationInput {
  const genericChain = (chainsJson as GenericChain[]).find(chain => chain.modelId === modelId);
  const fk = genericChain ? forwardGenericKinematics(genericChain, joints) : forwardKinematics(getRobotModel(modelId as RobotId), joints);
  const configuration = genericChain ? null : getConfiguration(getRobotModel(modelId as RobotId), joints, forwardKinematics(getRobotModel(modelId as RobotId), joints)).configuration;
  const basePose = framed ? structuredClone(base) : identityPose(), toolPose = framed ? structuredClone(tool) : identityPose(), pathPose = framed ? structuredClone(pathFrame) : identityPose();
  const point: ProgramPoint = { id: 'target', pathId: 'path', pointName: 'P001', revision: 7, kind: 'MoveL',
    pose: relativePose(pathPose, composePose(composePose(basePose, fk.pose), toolPose)), joints: [...joints], configuration,
    speedMmPerSecond: 80, motionRole: 'process' };
  return { point, pose: rotateTargetLocalZ(point.pose, angle), pathPose, basePose, toolPose, modelId, ...(genericChain ? { genericChain: structuredClone(genericChain) } : {}) };
}
function worldFk(current: TargetLocalZRotationInput, joints: JointAngles): Pose {
  const fk = current.genericChain ? forwardGenericKinematics(current.genericChain, joints) : forwardKinematics(getRobotModel(current.modelId as RobotId), joints);
  return composePose(composePose(current.basePose, fk.pose), current.toolPose);
}
const zAxis = (pose: Pose) => { const matrix = quaternionToMatrix(pose.orientation); return [matrix[2], matrix[6], matrix[10]]; };

describe('local target Z rotation through actual native endpoint solvers', () => {
  it.each(['irb1100-4-0.58', 'irb1100-4-0.475'])('solves %s across translated/rotated Path, base and TCP frames', async modelId => {
    const request = input(modelId), before = structuredClone(request);
    const result = await resolveTargetLocalZRotation(request);
    expect(invoke).toHaveBeenCalledWith('inspect_endpoint', expect.any(Object));
    expect(result.pose.position).toEqual(before.point.pose.position);
    expect(result.speedMmPerSecond).toBe(80); expect(result.motionRole).toBe('process');
    expect(result.configuration![3]).toBe(before.point.configuration![3]);
    const actual = worldFk(request, result.joints), expected = composePose(request.pathPose, request.pose);
    expect(Math.hypot(...actual.position.map((value, index) => value - expected.position[index]))).toBeLessThan(1e-5);
    expect(quaternionDistanceDeg(actual.orientation, expected.orientation)).toBeLessThan(1e-5);
    expect(Math.hypot(...zAxis(result.pose).map((value, index) => value - zAxis(before.point.pose)[index]))).toBeLessThan(1e-12);
    expect(request).toEqual(before);
  });

  it.each([89, 370, -370])('retains the nearest real A6 turn around %s degrees while allowing normal quadrant changes', async axis6 => {
    const request = input('irb1100-4-0.58', [20, 20, -40, 25, 40, axis6], 5, false);
    const result = await resolveTargetLocalZRotation(request);
    expect(Math.abs(result.joints[5] - axis6)).toBeCloseTo(5, 7);
    expect(result.configuration![3]).toBe(request.point.configuration![3]);
    if (axis6 === 89) expect(result.configuration![2]).not.toBe(request.point.configuration![2]);
    else expect(Math.abs(result.joints[5])).toBeGreaterThan(350);
  });

  it.each([399, -399])('does not jump to an equivalent turn when rolling outward at A6=%s reaches its limit', async axis6 => {
    const request = input('irb1100-4-0.58', [20, 20, -40, 25, 40, axis6], Math.sign(axis6) * 5, false);
    const before = structuredClone(request);
    let sameBranch: IKSolution[] = [];
    vi.mocked(invoke).mockImplementationOnce(async (command, args) => {
      const candidates = nativeReply(command, args) as IKSolution[];
      sameBranch = candidates.filter(solution => solution.configuration[3] === request.point.configuration![3]);
      return candidates;
    });
    await expect(resolveTargetLocalZRotation(request)).rejects.toThrow('不会自动切换整圈');
    expect(sameBranch.length).toBeGreaterThan(0);
    expect(sameBranch.every(solution => Math.abs(solution.joints[5] - axis6) > 180)).toBe(true);
    expect(request).toEqual(before);
  });

  it.each((chainsJson as GenericChain[]).map(chain => chain.modelId))('uses %s native URDF IK without inventing ABB configuration', async modelId => {
    const request = input(modelId, [20, 15, -25, 25, 35, 10]), before = structuredClone(request);
    const result = await resolveTargetLocalZRotation(request);
    expect(invoke).toHaveBeenCalledWith('inspect_generic_endpoint', expect.any(Object));
    const actual = worldFk(request, result.joints), expected = composePose(request.pathPose, request.pose);
    expect(Math.hypot(...actual.position.map((value, index) => value - expected.position[index]))).toBeLessThan(0.001001);
    expect(quaternionDistanceDeg(actual.orientation, expected.orientation)).toBeLessThan(0.00058);
    expect(result.configuration).toBeNull();
    expect(result.pose.position).toEqual(request.point.pose.position);
    expect(request).toEqual(before);
  });

  it('rejects otherwise reachable ABB targets when the returned solutions only use another cfx branch', async () => {
    const request = input('irb1100-4-0.58', originalJoints, 5, false), before = structuredClone(request);
    vi.mocked(invoke).mockImplementation(async (command, args) => {
      const candidates = nativeReply(command, args) as IKSolution[];
      const different = candidates.filter(solution => solution.configuration[3] !== request.point.configuration![3]);
      expect(different.length).toBeGreaterThan(0);
      return different;
    });
    await expect(resolveTargetLocalZRotation(request)).rejects.toThrow('原 cfx 分支');
    expect(request).toEqual(before);
  });

  it('rejects translation, tilt, stale configuration and mismatched generic chains before IPC', async () => {
    const original = input();
    const translated = structuredClone(original); translated.pose.position[0] += 1;
    const tilted = structuredClone(original); tilted.pose.orientation = eulerZYXToQuaternion([0, 0, 30]);
    const staleBranch = structuredClone(original); staleBranch.point.configuration![3] ^= 1;
    const generic = input((chainsJson as GenericChain[])[0].modelId); generic.genericChain!.modelId = 'other';
    for (const invalid of [translated, tilted, staleBranch, generic]) await expect(resolveTargetLocalZRotation(invalid)).rejects.toThrow();
    expect(invoke).not.toHaveBeenCalled();
  });

  it('never falls back after native failure or accepts corrupt returned joints', async () => {
    const request = input(), before = structuredClone(request);
    vi.mocked(invoke).mockRejectedValueOnce('native engine unavailable');
    await expect(resolveTargetLocalZRotation(request)).rejects.toThrow('native engine unavailable');
    expect(invoke).toHaveBeenCalledTimes(1);
    vi.mocked(invoke).mockImplementationOnce(async (command, args) => {
      const candidates = nativeReply(command, args) as IKSolution[];
      candidates[0].joints[0] = 10000;
      return candidates;
    });
    await expect(resolveTargetLocalZRotation(request)).rejects.toThrow();
    expect(request).toEqual(before);
  });

  it('snapshots frames, pose and motion metadata before a delayed native reply', async () => {
    const request = input(), before = structuredClone(request);
    let release!: () => void;
    vi.mocked(invoke).mockImplementationOnce((command, args) => {
      const response = nativeReply(command, args);
      return new Promise(resolve => { release = () => resolve(response); });
    });
    const pending = resolveTargetLocalZRotation(request);
    request.basePose.position[0] += 999;
    request.pathPose.orientation = [1, 0, 0, 0];
    request.point.joints[0] = -100;
    request.point.configuration![3] ^= 1;
    request.point.speedMmPerSecond = 500;
    request.pose.position[0] += 10;
    release();
    const result = await pending;
    expect(result.speedMmPerSecond).toBe(80);
    expect(result.pose.position).toEqual(before.point.pose.position);
    expect(result.configuration![3]).toBe(before.point.configuration![3]);
    expect(Math.hypot(...worldFk(before, result.joints).position.map((value, index) => value - composePose(before.pathPose, before.pose).position[index]))).toBeLessThan(1e-5);
  });

  it('cancels before dispatch and discards late native completion without partial output', async () => {
    const request = input(), before = structuredClone(request), controller = new AbortController();
    controller.abort();
    await expect(resolveTargetLocalZRotation(request, controller.signal)).rejects.toMatchObject({ name: 'AbortError' });
    expect(invoke).not.toHaveBeenCalled();
    const active = new AbortController(); let release!: () => void;
    vi.mocked(invoke).mockImplementationOnce((command, args) => {
      const result = nativeReply(command, args);
      return new Promise(resolve => { release = () => resolve(result); });
    });
    const pending = resolveTargetLocalZRotation(request, active.signal);
    active.abort(); release();
    await expect(pending).rejects.toMatchObject({ name: 'AbortError' });
    expect(invoke).toHaveBeenCalledWith('cancel_motion', expect.any(Object));
    expect(request).toEqual(before);
  });
});
