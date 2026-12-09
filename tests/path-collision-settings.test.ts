import { describe, expect, it } from 'vitest';
import { createSimulationProject, validateSimulationProject } from '../src/projects/schema';
import { createFrameGraph } from '../src/workspace/frame-graph';
import {
  appendManualSurfacePoints, appendSurfacePathPoints, captureProgramPointToPath, clearSurfacePath,
  createProgramPath, createRobotProgram, createSurfaceProjectionPath, createSurfaceUvPath,
  invalidateSurfacePaths, invalidateSurfaceSolutions, normalizeSurfacePathReferences, removeProgramPath,
  removeProgramPoint, removeSurfacePathPoint, renameProgramPath, replaceProgramPathPoints,
  resolveSurfacePath, setPathCollision, setSurfacePathControl, updateProgramPoint,
  type ProgramSnapshot, type RobotProgram,
} from '../src/workspace/program';
import { DEFAULT_PATH_COLLISION_SETTINGS, getPathCollisionSettings, validatePathCollisionSettings, type PathCollisionSettings } from '../src/workspace/path-collision-settings';
import type { SurfacePathSample } from '../src/workspace/surface-path';

const ID = 'irb1100-4-0.58', settings: PathCollisionSettings = { robot: false, surfaceIds: ['body', 'deleted-model'] };
const sample = (x = 10): SurfacePathSample => ({ pose: { position: [x, 10, 0], orientation: [1, 0, 0, 0] },
  pick: { surfaceId: 'body', surfaceRevision: 0, triangleIndex: 0, barycentric: [1 - (x + 10) / 100, x / 100, .1], position: [x, 10, 0], normal: [0, 0, 1] } });
const snapshot = (point = sample()): ProgramSnapshot => ({ pose: point.pose, joints: [0, 20, -30, 0, 40, 0], configuration: [0, 0, 0, 0], speedMmPerSecond: 100 });
const empty = () => createProgramPath(createRobotProgram(ID), 'Path', 'path').program;
const configured = () => setPathCollision(empty(), 'path', settings);
const collision = (program: RobotProgram, id = 'path') => getPathCollisionSettings(program.paths.find(path => path.id === id)!);
const expectPreserved = (program: RobotProgram, id = 'path') => expect(collision(program, id)).toEqual(settings);
const uvSettings = { uSpacingMm: 5, vSpacingMm: 5, reverseNormal: false };
function roundtrip(program: RobotProgram): RobotProgram {
  const project = createSimulationProject('Collision settings', ID);
  project.scene.models[ID] = { robotPresent: true, joints: snapshot().joints, graph: createFrameGraph(ID), program };
  return validateSimulationProject(JSON.parse(JSON.stringify(project))).scene.models[ID].program;
}

describe('per-Path collision participant settings', () => {
  it('keeps legacy paths on robot checks with imported models opt-in', () => {
    const program = empty(), path = program.paths[0];
    expect(path.collision).toBeUndefined();
    expect(getPathCollisionSettings(path)).toBe(DEFAULT_PATH_COLLISION_SETTINGS);
    expect(DEFAULT_PATH_COLLISION_SETTINGS).toEqual({ robot: true, surfaceIds: [] });
    expect(roundtrip(program).paths[0].collision).toBeUndefined();
    expect(setPathCollision(program, 'path', { robot: true, surfaceIds: [] })).toBe(program);
    expect(Object.isFrozen(DEFAULT_PATH_COLLISION_SETTINGS)).toBe(true);
    expect(Object.isFrozen(DEFAULT_PATH_COLLISION_SETTINGS.surfaceIds)).toBe(true);
  });

  it('commits immutable independent settings and increments revision only on a real change', () => {
    const initial = createProgramPath(empty(), 'Other', 'other').program;
    const input = { robot: false, surfaceIds: ['body', 'deleted-model'] };
    const changed = setPathCollision(initial, 'path', input);
    expect(changed.revision).toBe(initial.revision + 1);
    expect(initial.paths[0].collision).toBeUndefined(); expect(changed.paths[1]).toBe(initial.paths[1]);
    expectPreserved(changed); input.surfaceIds[0] = 'mutated'; expectPreserved(changed);
    expect(Object.isFrozen(changed.paths[0].collision)).toBe(true);
    expect(Object.isFrozen(changed.paths[0].collision!.surfaceIds)).toBe(true);
    expect(setPathCollision(changed, 'path', settings)).toBe(changed);
    expect(() => setPathCollision(initial, 'missing', settings)).toThrow('不存在');
    expect(collision(setPathCollision(changed, 'path', { robot: false, surfaceIds: [] }))).toEqual({ robot: false, surfaceIds: [] });
  });

  it('keeps tool checks opt-in and persists an independent tool selection', () => {
    expect(validatePathCollisionSettings(settings)).not.toHaveProperty('tool');
    const before = configured(), selected = { ...settings, tool: true };
    const withTool = setPathCollision(before, 'path', selected);
    expect(withTool.revision).toBe(before.revision + 1);
    expect(collision(withTool)).toEqual(selected);
    expect(collision(roundtrip(withTool))).toEqual(selected);
    expect(setPathCollision(withTool, 'path', selected)).toBe(withTool);
    const disabled = setPathCollision(withTool, 'path', settings);
    expect(disabled.revision).toBe(withTool.revision + 1);
    expect(collision(disabled)).toEqual(settings);
    expect(setPathCollision(disabled, 'path', { ...settings, tool: false })).toBe(disabled);
    expect(() => validatePathCollisionSettings({ ...settings, tool: 'true' })).toThrow('碰撞检测');
    expect(() => validatePathCollisionSettings({ ...settings, tool: null })).toThrow('碰撞检测');
  });

  it('rejects invalid switches, malformed IDs and duplicates without imposing a surface count limit', () => {
    for (const input of [null, [], {}, { robot: 1, surfaceIds: [] }, { robot: true, surfaceIds: null },
      ...['', ' ', 'a'.repeat(129), '__proto__', 'constructor', 'prototype', 'bad\nname', 7].map(id => ({ robot: false, surfaceIds: [id] })),
      { robot: false, surfaceIds: ['body', 'body'] }, { robot: false, surfaceIds: Array(2) },
    ]) expect(() => validatePathCollisionSettings(input)).toThrow('碰撞检测');
    const many = Array.from({ length: 1025 }, (_, i) => `surface-${i}`);
    expect(validatePathCollisionSettings({ robot: true, surfaceIds: many }).surfaceIds).toEqual(many);
    expect(validatePathCollisionSettings({ robot: true, surfaceIds: ['a'.repeat(128)] }).surfaceIds[0]).toHaveLength(128);
  });

  it('preserves choices through ordinary Path recording, renaming, updating, replacing and removing points', () => {
    const initial = configured(), captured = captureProgramPointToPath(initial, 'path', snapshot(), 'p1').program;
    expectPreserved(captured); expectPreserved(renameProgramPath(captured, 'path', 'Renamed'));
    expectPreserved(updateProgramPoint(captured, 'p1', { ...snapshot(), speedMmPerSecond: 200 }).program);
    expectPreserved(removeProgramPoint(captured, 'p1'));
    const replaced = replaceProgramPathPoints(captured, 'path', [snapshot(), snapshot(sample(20))], { kind: 'grinding', clearanceMm: 2 }).program;
    expectPreserved(replaced); expect(replaced.paths[0].planning?.clearanceMm).toBe(2);
    const withOther = createProgramPath(captured, 'Other', 'other').program;
    expect(collision(withOther, 'other')).toEqual(DEFAULT_PATH_COLLISION_SETTINGS);
    expectPreserved(removeProgramPath(withOther, 'other'));
  });

  it('preserves choices while editing and solving manual paths, including stale geometry and reset', () => {
    let program = appendManualSurfacePoints(configured(), 'path', [sample(), sample(20)], ['s1', 's2']).program;
    expectPreserved(program);
    program = resolveSurfacePath(program, 'path', 0, program.paths[0].surface!.points.map(point => snapshot(point))).program;
    expectPreserved(program); expectPreserved(invalidateSurfaceSolutions(program));
    expectPreserved(invalidateSurfacePaths(program, 'body')); expectPreserved(normalizeSurfacePathReferences(program, []));
    expectPreserved(removeProgramPoint(program, program.points[0].id));
    expectPreserved(removeSurfacePathPoint(program, 'path', 's1')); expectPreserved(clearSurfacePath(program, 'path'));
    const appended = appendManualSurfacePoints(program, 'path', [sample(30)]).program;
    expectPreserved(appended); expect(appended.points).toEqual([]);
    const remaining = removeSurfacePathPoint(removeSurfacePathPoint(program, 'path', 's1'), 'path', 's2');
    expectPreserved(remaining); expect(remaining.paths[0].surface).toBeUndefined();
  });

  it('preserves choices during region controls and generated Path invalidation without inheriting into independent new Paths', () => {
    let region = appendSurfacePathPoints(configured(), 'path', [sample(), sample(20), sample(30), sample(40)], ['s1', 's2', 's3', 's4']).program;
    for (const id of ['s1', 's2', 's3', 's4']) { region = setSurfacePathControl(region, 'path', id, true); expectPreserved(region); }
    const generated = createSurfaceUvPath(region, 'path', region.paths[0].surface!.revision, [sample(), sample(20)], uvSettings,
      { id: 'uv', resolvedSnapshots: [snapshot(), snapshot(sample(20))] }).program;
    expectPreserved(generated); expect(collision(generated, 'uv')).toEqual(DEFAULT_PATH_COLLISION_SETTINGS);
    const configuredUv = setPathCollision(generated, 'uv', settings);
    expectPreserved(invalidateSurfacePaths(configuredUv, 'body'), 'uv');
    expectPreserved(removeProgramPath(configuredUv, 'path'), 'uv');
    const projection = createSurfaceProjectionPath(createRobotProgram(ID), [sample()], { ...uvSettings, widthMm: 5, heightMm: 5, offsetMm: 0 }, [snapshot()]).program;
    const projectionId = projection.paths[0].id, configuredProjection = setPathCollision(projection, projectionId, settings);
    expectPreserved(invalidateSurfaceSolutions(configuredProjection), projectionId);
    expectPreserved(removeProgramPoint(configuredProjection, configuredProjection.points[0].id), projectionId);
  });

  it('roundtrips missing model IDs and rejects malformed persisted settings instead of silently changing participants', () => {
    const restored = roundtrip(configured());
    expectPreserved(restored); expect(Object.isFrozen(restored.paths[0].collision)).toBe(true);
    expect(Object.isFrozen(restored.paths[0].collision!.surfaceIds)).toBe(true);
    // Neither referenced model exists in this project; preserving the IDs lets runtime report missing participants.
    expect(restored.paths[0].collision!.surfaceIds).toEqual(['body', 'deleted-model']);
    const raw = structuredClone(configured()) as unknown as { paths: { collision: unknown }[] };
    for (const invalid of [{ robot: 'true', surfaceIds: [] }, { robot: true, surfaceIds: ['same', 'same'] }, null]) {
      raw.paths[0].collision = invalid;
      expect(() => roundtrip(raw as unknown as RobotProgram)).toThrow('碰撞检测');
    }
  });
});
