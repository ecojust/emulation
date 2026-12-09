import { describe, expect, it } from 'vitest';
import type { JointAngles, Pose } from '../src/robot/types';
import type { PathCollisionResult } from '../src/robot/path-collision';
import type { SceneSurface } from '../src/surface/types';
import type { ProgramPath } from '../src/workspace/program';
import type { ProgramLeg, ProgramRunPlan } from '../src/workspace/program-runner';
import { pathCollisionSamples, pathCollisionSelectionReason, verifyPathRunCollisions } from '../src/workspace/path-run-collision';

const pose: Pose = { position: [0, 0, 0], orientation: [1, 0, 0, 0] };
const joints = (angle: number): JointAngles => [angle, 0, 0, 0, 0, 0];
const leg = (values: number[], id = 'p1', lineNumber = 1): ProgramLeg => ({ pointId: id, lineNumber, startSeconds: 0, durationSeconds: 1,
  path: values.map((value, index) => ({ t: values.length === 1 ? 0 : index / (values.length - 1), joints: joints(value), pose })) });
const plan = (values: number[]): ProgramRunPlan => ({ initial: { legs: [leg(values)], durationSeconds: 1 }, cycle: null });
const path: ProgramPath = { id: 'path', name: 'Path', pointIds: [], collision: { robot: true, surfaceIds: ['part'] } };
const surface: SceneSurface = { id: 'part', name: '工件', revision: 0, visible: false, pose, source: { name: 'part.obj', format: 'obj', unit: 'mm' }, mesh: { positions: [0,0,0, 1,0,0, 0,1,0], normals: [0,0,1, 0,0,1, 0,0,1] } };
const clear = (count: number): PathCollisionResult => ({ status: 'clear', sampleIndex: null, surfaceId: null, linkIndex: null, checkedSamples: count });
const options = (values = [0, 2.5]) => ({ path, plan: plan(values), modelId: 'irb1100-4-0.58', basePose: pose, surfaces: [surface], signal: new AbortController().signal });

describe('selected model preflight before Path playback', () => {
  it('includes initial/end poses and subdivides the actual multi-turn joint interpolation', () => {
    const samples = pathCollisionSamples(plan([180, 540]));
    expect(samples).toHaveLength(361); expect(samples[0].joints[0]).toBe(180); expect(samples.at(-1)!.joints[0]).toBe(540);
    for (let i = 1; i < samples.length; i++) expect(samples[i].joints[0] - samples[i - 1].joints[0]).toBeLessThanOrEqual(1);
    expect(pathCollisionSamples(plan([12]))).toHaveLength(1);
  });
  it('checks a collision between endpoints and includes a selected hidden model', async () => {
    await expect(verifyPathRunCollisions({ ...options(), check: async request => {
      expect(request.surfaces[0].id).toBe('part'); expect(request.samples).toHaveLength(4);
      return { status: 'collision', sampleIndex: 1, surfaceId: 'part', linkIndex: 0, checkedSamples: 1 };
    } })).rejects.toThrow('第 1 条指令：机器人与“工件”发生碰撞');
  });
  it('checks only the new loop closure, and reports closure provenance', async () => {
    const value = plan([0, 2]);
    value.cycle = { legs: [leg([2, -2], 'p1'), leg([0, 2], 'p2', 2)], durationSeconds: 2 };
    const samples = pathCollisionSamples(value);
    expect(samples).toHaveLength(8); expect(samples.at(-1)!.closing).toBe(true);
    await expect(verifyPathRunCollisions({ ...options(), plan: value, check: async () => ({ status: 'collision', sampleIndex: 7, surfaceId: 'part', linkIndex: 1, checkedSamples: 7 }) })).rejects.toThrow('循环回到首点');
  });
  it('blocks uncertainty and incomplete clear responses', async () => {
    await expect(verifyPathRunCollisions({ ...options(), check: async () => ({ status: 'uncertain', sampleIndex: 0, surfaceId: 'part', linkIndex: 0, checkedSamples: 0 }) })).rejects.toThrow('无法确认');
    await expect(verifyPathRunCollisions({ ...options(), check: async () => ({ status: 'uncertain', sampleIndex: null, surfaceId: null, linkIndex: null, checkedSamples: 0, message: '计算预算不足' }) })).rejects.toThrow('计算预算不足');
    await expect(verifyPathRunCollisions({ ...options(), check: async () => clear(1) })).rejects.toThrow('未覆盖完整运动');
  });
  it('does not check deselected pairs, but refuses missing selected models', async () => {
    let calls = 0;
    const check = async () => { calls++; return clear(4); };
    await verifyPathRunCollisions({ ...options(), path: { ...path, collision: { robot: false, surfaceIds: ['part'] } }, check });
    await verifyPathRunCollisions({ ...options(), path: { ...path, collision: undefined }, check });
    expect(calls).toBe(0); expect(pathCollisionSelectionReason(path, [])).toContain('已删除');
    await expect(verifyPathRunCollisions({ ...options(), surfaces: [], check })).rejects.toThrow('已删除');
  });
  it('requires missing tool collision models even when the planned robot pair is unchecked', () => {
    const selected = { ...path, collision: { robot: false, surfaceIds: ['part'] } };
    expect(pathCollisionSelectionReason(selected, [])).toBeNull();
    expect(pathCollisionSelectionReason({ ...selected, collision: { ...selected.collision, tool: true }, planning: { kind: 'grinding', clearanceMm: 0, autoAdjust: true } }, [])).toContain('已删除');
  });
  it('sends at most 256 samples per batch without skipping endpoints', async () => {
    const values: number[] = [], counts: number[] = [];
    await verifyPathRunCollisions({ ...options([0, 512]), check: async request => { counts.push(request.samples.length); values.push(...request.samples.map(row => row[0])); return clear(request.samples.length); } });
    expect(counts).toEqual([256, 256, 1]); expect(values).toEqual(Array.from({ length: 513 }, (_, i) => i));
  });
  it('rejects a late clear after cancellation and does not request the next batch', async () => {
    const controller = new AbortController(); let calls = 0;
    await expect(verifyPathRunCollisions({ ...options([0, 512]), signal: controller.signal, check: async request => { calls++; controller.abort(); return clear(request.samples.length); } })).rejects.toMatchObject({ name: 'AbortError' });
    expect(calls).toBe(1);
  });
});
