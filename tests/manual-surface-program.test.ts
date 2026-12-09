import { describe, expect, it } from 'vitest';
import { createSimulationProject, validateSimulationProject } from '../src/projects/schema';
import { createFrameGraph } from '../src/workspace/frame-graph';
import { createPathModule } from '../src/workspace/path-module';
import {
  appendManualSurfacePoints, appendSurfacePathPoints, assertSurfacePathProgram, captureProgramPointToPath,
  clearSurfacePath, createProgramPath, createRobotProgram, invalidateSurfacePaths, invalidateSurfaceSolutions,
  normalizeSurfacePathReferences, removeProgramPoint, removeSurfacePathPoint, resolveSurfacePath,
  surfacePathDisabledReason, type ProgramSnapshot, type RobotProgram,
} from '../src/workspace/program';
import { validateSurfacePath, type SurfacePathSample } from '../src/workspace/surface-path';
import type { SceneSurface } from '../src/surface/types';

const ID = 'irb1100-4-0.58';
// Shading normal deliberately differs from the face normal used for target +Z.
const normal: [number, number, number] = [0, .6, .8];
const sample = (x = 10): SurfacePathSample => ({
  pose: { position: [x, 10, 0], orientation: [1, 0, 0, 0] },
  pick: { surfaceId: 'mesh', surfaceRevision: 0, triangleIndex: 0,
    barycentric: [1 - (x + 10) / 100, x / 100, .1], position: [x, 10, 0], normal: [...normal] },
});
const snapshot = (point: SurfacePathSample): ProgramSnapshot => ({ pose: point.pose,
  joints: [0, 20, -30, 0, 40, 0], configuration: [0, 0, 0, 0], speedMmPerSecond: 100 });
const empty = () => createProgramPath(createRobotProgram(ID), 'Manual', 'manual').program;
const picked = () => appendManualSurfacePoints(empty(), 'manual', [sample(), sample(20)], ['s1', 's2']).program;
const solved = (program = picked()) => resolveSurfacePath(program, 'manual', program.paths[0].surface!.revision,
  program.paths[0].surface!.points.map(snapshot)).program;
const surface: SceneSurface = { id: 'mesh', name: 'Mesh', revision: 0, visible: true,
  pose: { position: [0, 0, 0], orientation: [1, 0, 0, 0] }, source: { name: 'mesh.obj', format: 'obj', unit: 'mm' },
  mesh: { positions: [0, 0, 0, 100, 0, 0, 0, 100, 0], normals: [...normal, ...normal, ...normal] } };
function roundtrip(program: RobotProgram, surfaces = [surface]): RobotProgram {
  const project = createSimulationProject('Manual', ID);
  project.scene.surfaces = surfaces;
  project.scene.models[ID] = { robotPresent: true, joints: [0, 20, -30, 0, 40, 0], graph: createFrameGraph(ID), program };
  return validateSimulationProject(JSON.parse(JSON.stringify(project))).scene.models[ID].program;
}

describe('manual model picks in the selected Path', () => {
  it('preserves click order, exact pose and source anchors without inventing robot solutions', () => {
    const initial = empty(), first = appendManualSurfacePoints(initial, 'manual', [sample()], ['s1']);
    const program = appendManualSurfacePoints(first.program, 'manual', [sample(20)], ['s2']).program;
    const path = program.paths[0];
    expect(path.surface).toMatchObject({ kind: 'manual', revision: 1, controlPointIds: [] });
    expect(path.surface!.points.map(point => point.name)).toEqual(['S001', 'S002']);
    expect(path.surface!.points.map(point => point.pose)).toEqual([sample().pose, sample(20).pose]);
    expect(path.surface!.points[0].pick.normal).toEqual(normal);
    expect(path.surface).not.toHaveProperty('source'); expect(path.surface).not.toHaveProperty('settings');
    expect(program.points).toEqual([]); expect(path.pointIds).toEqual([]);
    expect(surfacePathDisabledReason(path)).toContain('连续逆解');
    expect(() => createPathModule(ID, path, [], 'rapid-rw6', [])).toThrow('连续逆解');
    expect(() => assertSurfacePathProgram(path, [], program.paths)).not.toThrow();
    expect(() => { path.surface!.points[0].pose.position[0] = 99; }).toThrow();
    expect(initial.paths[0].surface).toBeUndefined();
    expect(roundtrip(program)).toEqual(program);
  });

  it('rejects mixed meshes, stale revisions, nonempty taught paths and generated/region paths atomically', () => {
    const program = picked(), first = sample();
    for (const pick of [{ ...first.pick, surfaceId: 'other' }, { ...first.pick, surfaceRevision: 1 }]) {
      expect(() => appendManualSurfacePoints(program, 'manual', [{ ...first, pick }])).toThrow('同一模型');
    }
    expect(() => appendManualSurfacePoints(program, 'manual', [first, first], ['same', 'same'])).toThrow('重复');
    expect(() => appendManualSurfacePoints(program, 'manual', Array.from({ length: 255 }, () => first))).toThrow('数量');
    const taught = captureProgramPointToPath(empty(), 'manual', snapshot(first), 'taught').program;
    expect(() => appendManualSurfacePoints(taught, 'manual', [first])).toThrow('已有示教点');
    expect(taught.points).toHaveLength(1); expect(taught.paths[0].surface).toBeUndefined();
    const region = appendSurfacePathPoints(empty(), 'manual', [first]).program;
    expect(() => appendManualSurfacePoints(region, 'manual', [first])).toThrow('区域');
    expect(program.paths[0].surface!.points).toHaveLength(2);
    expect(() => validateSurfacePath({ ...program.paths[0].surface, settings: { uSpacingMm: 1, vSpacingMm: 1, reverseNormal: false } })).toThrow('自动生成设置');
    expect(() => validateSurfacePath({ ...program.paths[0].surface, source: { pathId: 'region', revision: 0 } })).toThrow('区域来源');
    expect(() => validateSurfacePath({ ...program.paths[0].surface, controlPointIds: ['s1'] })).toThrow('控制点');
  });

  it('solves all exact targets together and clears the entire old solution when another click is appended', () => {
    const initial = picked(), before = solved(initial), path = before.paths[0];
    expect(surfacePathDisabledReason(path)).toBeNull();
    expect(() => createPathModule(ID, path, before.points, 'rapid-rw6', [])).not.toThrow();
    expect(roundtrip(before)).toEqual(before);
    expect(before.points.map(point => point.pose)).toEqual(path.surface!.points.map(point => point.pose));
    const after = appendManualSurfacePoints(before, 'manual', [sample(30)], ['s3']).program;
    expect(after.points).toEqual([]); expect(after.paths[0].pointIds).toEqual([]);
    expect(after.paths[0].surface).toMatchObject({ kind: 'manual', revision: 1 });
    expect(after.paths[0].surface!.resolvedRevision).toBeUndefined();
    expect(after.paths[0].surface!.invalidated).toBeUndefined();
    expect(after.paths[0].surface!.points.map(point => point.name)).toEqual(['S001', 'S002', 'S003']);
    expect(() => resolveSurfacePath(after, 'manual', 0, before.points)).toThrow('已改变');
    expect(() => resolveSurfacePath(after, 'manual', 1, before.points)).toThrow('完整求解');
    const offTarget = initial.paths[0].surface!.points.map(snapshot); offTarget[0] = { ...offTarget[0], pose: sample(40).pose };
    expect(() => resolveSurfacePath(initial, 'manual', 0, offTarget)).toThrow('偏离');
    expect(solved(after).points).toHaveLength(3);
    expect(before.points).toHaveLength(2);
  });

  it('allows removal and further edits without making unchanged geometry stale, clearing the last point to an empty Path', () => {
    const initial = solved(), removed = removeProgramPoint(initial, initial.points[0].id);
    expect(removed.points).toEqual([]); expect(removed.paths[0].surface!.points.map(point => point.id)).toEqual(['s2']);
    expect(removed.paths[0].surface!.invalidated).toBeUndefined();
    expect(solved(removed).points).toHaveLength(1);
    const appended = appendManualSurfacePoints(removed, 'manual', [sample(30)], ['s3']).program;
    expect(appended.paths[0].surface!.points.map(point => point.name)).toEqual(['S002', 'S003']);
    const cleared = removeSurfacePathPoint(removed, 'manual', 's2');
    expect(cleared.paths[0].surface).toBeUndefined(); expect(cleared.paths[0].pointIds).toEqual([]); expect(cleared.points).toEqual([]);
    expect(clearSurfacePath(initial, 'manual').points).toEqual([]);
  });

  it('clears robot solutions on tool edits and prohibits edits/solves after model deletion or movement', () => {
    const initial = solved(), toolEdited = invalidateSurfaceSolutions(initial);
    expect(toolEdited.points).toEqual([]); expect(toolEdited.paths[0].surface!.invalidated).toBeUndefined();
    expect(solved(toolEdited).points).toHaveLength(2);
    for (const stale of [invalidateSurfacePaths(initial, 'mesh'), normalizeSurfacePathReferences(initial, []), roundtrip(initial, [])]) {
      expect(stale.points).toEqual([]); expect(stale.paths[0].surface!.invalidated).toBe(true);
      expect(stale.paths[0].surface!.points).toEqual(initial.paths[0].surface!.points);
      expect(() => appendManualSurfacePoints(stale, 'manual', [sample()])).toThrow('模型已改变');
      expect(() => solved(stale)).toThrow('已改变');
    }
  });
});
