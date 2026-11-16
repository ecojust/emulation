import { describe, expect, it } from 'vitest';
import {
  appendSurfacePathPoints, captureProgramPointToPath, createProgramPath, createProgramPathFromSnapshots, createProgramStore,
  createRobotProgram, getProgramPathPoints, replaceRobotProgram, updateProgramPoint,
  type ProgramPoint, type ProgramSnapshot, type RobotProgram,
} from '../src/workspace/program';
import type { SurfacePathSample } from '../src/workspace/surface-path';

function snapshot(value = 1, abb = true): ProgramSnapshot {
  return { pose: { position: [300 + value, value * 2, 500], orientation: [1, 0, 0, 0] }, joints: [value, 20, -30, 40, 50, 60], configuration: abb ? [0, 0, 0, 0] : null, speedMmPerSecond: 100 + value };
}
function populated(count: number): RobotProgram {
  const initial = createProgramPath(createRobotProgram('irb1100-4-0.58'), 'Existing', 'existing');
  const points = Object.freeze(Array.from({ length: count }, (_, index): ProgramPoint => Object.freeze({
    ...snapshot(), id: `existing-point-${index + 1}`, pointName: `P${String(index + 1).padStart(3, '0')}`, kind: 'MoveL', pathId: 'existing', revision: 0,
  })));
  return Object.freeze({ ...initial.program, points, nextPointNumber: count + 1, paths: Object.freeze([{ ...initial.value, pointIds: Object.freeze(points.map(point => point.id)) }]) });
}

describe('atomic source-target Path creation', () => {
  it.each(['irb1100-4-0.475', 'irb1100-4-0.58', 'fanuc-crx10ia-l', 'fanuc-r2000ib-165f', 'yaskawa-gp7', 'yaskawa-gp110'])('creates independent ordered %s points, keeping repeated poses as distinct occurrences', modelId => {
    const initial = createProgramPath(createRobotProgram(modelId), 'Existing', 'existing').program;
    const abb = modelId.startsWith('irb');
    const original = captureProgramPointToPath(initial, 'existing', snapshot(1, abb), 'existing-point').program;
    const input = [snapshot(4, abb), snapshot(1, abb), snapshot(4, abb)];
    const before = structuredClone(original), sourceBefore = structuredClone(input);
    const changed = createProgramPathFromSnapshots(original, input, 'Extracted');
    const points = getProgramPathPoints(changed.program, changed.value.id);
    expect(changed.value.name).toBe('Extracted'); expect(changed.value.id).not.toBe('existing');
    expect(points.map(point => point.pose.position[0])).toEqual([304, 301, 304]);
    expect(points.map(point => point.pointName)).toEqual(['P002', 'P003', 'P004']);
    expect(new Set(points.map(point => point.id)).size).toBe(3);
    expect(points[0].joints).toEqual(input[0].joints); expect(points[2].joints).toEqual(input[2].joints);
    expect(points.every(point => point.kind === 'MoveL' && point.pathId === changed.value.id)).toBe(true);
    expect(points.map(point => point.configuration)).toEqual(input.map(point => point.configuration));
    expect(changed.program.points[0]).toBe(original.points[0]); expect(changed.program.paths[0]).toBe(original.paths[0]);
    expect(original).toEqual(before); expect(input).toEqual(sourceBefore);
    expect(changed.program.nextPointNumber).toBe(5); expect(changed.program.nextPathNumber).toBe(3);
  });

  it('clones and freezes imported arrays and keeps the original model store unchanged', () => {
    const store = createProgramStore(), before = structuredClone(store), input = [snapshot()];
    const changed = createProgramPathFromSnapshots(store['irb1100-4-0.58'], input);
    expect(store).toEqual(before); expect(changed.value.name).toBe('Path 1');
    const point = getProgramPathPoints(changed.program, changed.value.id)[0];
    input[0].pose.position[0] = 999; input[0].joints[0] = 999; input[0].configuration![0] = 999;
    expect(point.pose.position[0]).toBe(301); expect(point.joints[0]).toBe(1); expect(point.configuration![0]).toBe(0);
    expect(Object.isFrozen(point)).toBe(true); expect(Object.isFrozen(point.pose.position)).toBe(true);
    expect(Object.isFrozen(point.joints)).toBe(true); expect(Object.isFrozen(changed.value.pointIds)).toBe(true);
    const next = replaceRobotProgram(store, changed.program);
    expect(store['irb1100-4-0.58'].paths).toEqual([]); expect(next['irb1100-4-0.58']).toBe(changed.program);
    expect(next['yaskawa-gp7']).toBe(store['yaskawa-gp7']);
  });

  it('rejects a later invalid snapshot without leaving an empty Path or partially inserted points', () => {
    const initial = populated(2), before = structuredClone(initial);
    const invalid: ProgramSnapshot = { ...snapshot(), pose: { position: [1, 2, NaN], orientation: [1, 0, 0, 0] } };
    expect(() => createProgramPathFromSnapshots(initial, [snapshot(3), invalid], 'Import')).toThrow('有效');
    expect(initial).toEqual(before); expect(initial.paths).toHaveLength(1); expect(initial.points).toHaveLength(2);
    expect(() => createProgramPathFromSnapshots(initial, [snapshot(), { ...snapshot(), configuration: null }])).toThrow('robconf');
    expect(() => createProgramPathFromSnapshots(createRobotProgram('fanuc-crx10ia-l'), [snapshot()])).toThrow('ABB');
    expect(initial.nextPointNumber).toBe(3);
  });

  it('enforces the per-import count and validates names before exposing a changed program', () => {
    const initial = createRobotProgram('irb1100-4-0.58');
    expect(() => createProgramPathFromSnapshots(initial, [])).toThrow('1至256');
    expect(() => createProgramPathFromSnapshots(initial, Array(257).fill(snapshot()))).toThrow('1至256');
    for (const name of ['', ' ', '长'.repeat(81)]) expect(() => createProgramPathFromSnapshots(initial, [snapshot()], name)).toThrow('名称');
    const changed = createProgramPathFromSnapshots(initial, Array.from({ length: 256 }, () => snapshot()));
    expect(changed.value.pointIds).toHaveLength(256); expect(changed.program.points.at(-1)!.pointName).toBe('P256');
    expect(initial.paths).toEqual([]); expect(initial.points).toEqual([]);
  });

  it('allows the final point number and refuses overflow or invalid numbering atomically', () => {
    const initial = Object.freeze({ ...createRobotProgram('irb1100-4-0.58'), nextPointNumber: 99999 });
    const changed = createProgramPathFromSnapshots(initial, [snapshot()]);
    expect(changed.program.points[0].pointName).toBe('P99999'); expect(changed.program.nextPointNumber).toBe(100000);
    expect(() => createProgramPathFromSnapshots(initial, [snapshot(), snapshot()])).toThrow('P99999');
    expect(() => createProgramPathFromSnapshots(changed.program, [snapshot()])).toThrow('P99999');
    for (const nextPointNumber of [0, -1, 1.5, NaN]) expect(() => createProgramPathFromSnapshots({ ...initial, nextPointNumber }, [snapshot()])).toThrow('编号');
    expect(initial.paths).toEqual([]); expect(initial.points).toEqual([]);
  });

  it('allows the 256th Path and refuses a 257th without mutating existing containers', () => {
    let original = createRobotProgram('irb1100-4-0.58');
    for (let i = 0; i < 255; i++) original = createProgramPath(original, `Existing ${i}`, `path-${i}`).program;
    const changed = createProgramPathFromSnapshots(original, [snapshot()]);
    expect(changed.program.paths).toHaveLength(256); expect(changed.value.name).toBe('Path 256');
    expect(() => createProgramPathFromSnapshots(changed.program, [snapshot()])).toThrow('Path数量不能超过256');
    expect(original.paths).toHaveLength(255); expect(original.points).toEqual([]);
  });

  it('counts both existing and newly imported program points against the 4096-point project limit', () => {
    const original = populated(4095), before = structuredClone(original);
    const changed = createProgramPathFromSnapshots(original, [snapshot()]);
    expect(changed.program.points).toHaveLength(4096);
    expect(() => createProgramPathFromSnapshots(original, [snapshot(), snapshot()])).toThrow('4096');
    expect(() => createProgramPathFromSnapshots(changed.program, [snapshot()])).toThrow('4096');
    expect(original).toEqual(before);
  });

  it('includes surface geometry in the total point budget and preserves the surface on failure', () => {
    let original = createProgramPath(populated(4091), 'Region', 'region').program;
    const samples: SurfacePathSample[] = [10, 20, 30, 40].map(x => ({ pose: { position: [x, 10, 0], orientation: [1, 0, 0, 0] },
      pick: { surfaceId: 'mesh', surfaceRevision: 1, triangleIndex: 0, barycentric: [1 - (x + 10) / 100, x / 100, .1], position: [x, 10, 0], normal: [0, 0, 1] } }));
    original = appendSurfacePathPoints(original, 'region', samples, ['s1', 's2', 's3', 's4']).program;
    const before = structuredClone(original), changed = createProgramPathFromSnapshots(original, [snapshot()]);
    expect(changed.program.points.length + changed.program.paths.find(path => path.id === 'region')!.surface!.points.length).toBe(4096);
    expect(() => createProgramPathFromSnapshots(original, [snapshot(), snapshot()])).toThrow('4096');
    expect(original).toEqual(before); expect(original.paths.find(path => path.id === 'region')!.surface!.points).toHaveLength(4);
  });

  it('allows later editing of the new Path without changing unrelated Path snapshots', () => {
    const original = populated(1);
    const changed = createProgramPathFromSnapshots(original, [snapshot(2)]);
    const newPoint = getProgramPathPoints(changed.program, changed.value.id)[0];
    const edited = updateProgramPoint(changed.program, newPoint.id, snapshot(3)).program;
    expect(edited.points[0]).toBe(original.points[0]); expect(edited.paths[0]).toBe(original.paths[0]);
    expect(getProgramPathPoints(edited, changed.value.id)[0].pose.position[0]).toBe(303);
  });
});
