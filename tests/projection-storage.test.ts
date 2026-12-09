import { describe, expect, it } from 'vitest';
import { decodeProjectPackage, encodeProjectPackage } from '../src/projects/package';
import { createSimulationProject, validateSimulationProject } from '../src/projects/schema';
import { createFrameGraph } from '../src/workspace/frame-graph';
import { createPathModule } from '../src/workspace/path-module';
import { appendSurfacePathPoints, assertSurfacePathProgram, createRobotProgram, createSurfaceProjectionPath, invalidateSurfacePaths, invalidateSurfaceSolutions, normalizeSurfacePathReferences, removeProgramPoint, surfacePathDisabledReason, updateProgramPoint, type ProgramSnapshot } from '../src/workspace/program';
import { validateSurfacePath, type SurfacePathSample } from '../src/workspace/surface-path';
import type { SceneSurface } from '../src/surface/types';

const ID = 'irb1100-4-0.58';
const settings = { widthMm: 10, heightMm: 10, offsetMm: 20, uSpacingMm: 5, vSpacingMm: 5, reverseNormal: false };
const samples: SurfacePathSample[] = [10, 20].map(x => ({ pose: { position: [x, 10, 0], orientation: [1, 0, 0, 0] },
  pick: { surfaceId: 'bus', surfaceRevision: 0, triangleIndex: 0, barycentric: [1 - (x + 10) / 100, x / 100, .1], position: [x, 10, 0], normal: [0, 0, 1] } }));
const snapshots: ProgramSnapshot[] = samples.map(s => ({ pose: s.pose, joints: [0, 20, -30, 0, 40, 0], configuration: [0, 0, 0, 0], speedMmPerSecond: 50 }));
const built = () => createSurfaceProjectionPath(createRobotProgram(ID), samples, settings, snapshots, 'Bus side');
const surface: SceneSurface = { id: 'bus', name: 'Bus', revision: 0, visible: true, pose: { position: [0, 0, 0], orientation: [1, 0, 0, 0] },
  source: { name: 'bus.obj', format: 'obj', unit: 'mm' }, mesh: { positions: [0, 0, 0, 100, 0, 0, 0, 100, 0], normals: [0, 0, 1, 0, 0, 1, 0, 0, 1] } };

describe('standalone projected surface paths', () => {
  it('atomically creates all targets without a source region and permits RAPID generation', () => {
    const { program, value: path } = built();
    expect(program.paths).toHaveLength(1);
    expect(path.surface).toMatchObject({ kind: 'projection', settings, resolvedRevision: 0 });
    expect(path.surface?.source).toBeUndefined();
    expect(program.points.map(point => point.pose)).toEqual(samples.map(sample => sample.pose));
    expect(program.points.every(point => point.motionRole === 'process')).toBe(true);
    expect(surfacePathDisabledReason(path, { paths: program.paths, surfaceRevision: 0 })).toBeNull();
    expect(() => assertSurfacePathProgram(path, program.points, program.paths)).not.toThrow();
    expect(() => createPathModule(ID, path, program.points, 'rapid-rw6', [])).not.toThrow();
    expect(normalizeSurfacePathReferences(program, [surface])).toBe(program);
    expect(() => appendSurfacePathPoints(program, path.id, samples)).toThrow('不能作为点选区域');
  });
  it('does not leave a Path or points after incomplete or mismatched robot results', () => {
    const original = createRobotProgram(ID);
    for (const invalid of [snapshots.slice(1), [{ ...snapshots[0], pose: { ...snapshots[0].pose, position: [999, 0, 0] as [number, number, number] } }, snapshots[1]], [{ ...snapshots[0], configuration: null }, snapshots[1]]]) {
      expect(() => createSurfaceProjectionPath(original, samples, settings, invalid)).toThrow();
      expect(original.paths).toEqual([]); expect(original.points).toEqual([]); expect(original.nextPointNumber).toBe(1);
    }
    expect(() => createSurfaceProjectionPath(original, samples, { ...settings, widthMm: NaN }, snapshots)).toThrow('宽高');
    expect(() => createSurfaceProjectionPath(original, samples, { ...settings, offsetMm: -1 }, snapshots)).toThrow('距离');
    expect(() => createSurfaceProjectionPath(original, samples, { ...settings, offsetMm: 0 }, snapshots)).not.toThrow();
  });
  it('invalidates robot solutions on tool edits and preserves geometry after model changes', () => {
    const { program, value: path } = built();
    const robotChanged = invalidateSurfaceSolutions(program);
    expect(robotChanged.points).toEqual([]); expect(robotChanged.paths[0].pointIds).toEqual([]);
    expect(robotChanged.paths[0].surface?.points).toEqual(path.surface?.points);
    expect(robotChanged.paths[0].surface?.invalidated).toBeUndefined();
    expect(surfacePathDisabledReason(robotChanged.paths[0])).toContain('连续逆解');
    for (const changed of [invalidateSurfacePaths(program, 'bus'), normalizeSurfacePathReferences(program, []), normalizeSurfacePathReferences(program, [{ id: 'bus', revision: 1 }])]) {
      expect(changed.points).toEqual([]); expect(changed.paths[0].pointIds).toEqual([]);
      expect(changed.paths[0].surface?.invalidated).toBe(true);
      expect(changed.paths[0].surface?.points).toEqual(path.surface?.points);
    }
  });
  it('locks solved poses and invalidates the full solution when a geometric target is removed', () => {
    const { program } = built(), first = program.points[0];
    expect(() => updateProgramPoint(program, first.id, { ...first, pose: samples[1].pose })).toThrow('位置和法向');
    const changed = removeProgramPoint(program, first.id);
    expect(changed.points).toEqual([]); expect(changed.paths[0].surface?.points).toHaveLength(1);
    expect(changed.paths[0].surface?.invalidated).toBe(true);
    expect(() => validateSurfacePath({ ...program.paths[0].surface, source: { pathId: 'invented', revision: 0 } })).toThrow('不能引用');
  });
  it('preserves legacy projected metadata in projects and epkg and clears stale mesh solutions during loading', async () => {
    const { program } = built(), project = createSimulationProject('Projection', ID);
    project.scene.surfaces = [surface];
    project.scene.models[ID] = { robotPresent: true, joints: snapshots[0].joints, graph: createFrameGraph(ID), program };
    const restored = validateSimulationProject(JSON.parse(JSON.stringify(project)));
    expect(restored.scene.models[ID].program).toEqual(program);
    expect(await decodeProjectPackage(await encodeProjectPackage(restored))).toEqual(restored);
    const deleted = structuredClone(project); deleted.scene.surfaces = [];
    const stale = validateSimulationProject(deleted).scene.models[ID].program;
    expect(stale.paths[0].surface?.invalidated).toBe(true); expect(stale.points).toEqual([]);
    expect(stale.paths[0].surface?.settings).toEqual(settings);
  });
});
