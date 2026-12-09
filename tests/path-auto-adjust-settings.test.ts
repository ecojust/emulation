import { describe, expect, it } from 'vitest';
import { pathCollisionMeshes, validatePathCollisionSelection } from '../src/workspace/path-collision';
import { appendManualSurfacePoints, appendSurfacePathPoints, applyAutoAdjustedPath, assertSurfacePathProgram, captureProgramPointToPath,
  createProgramPath, createRobotProgram, createSurfaceProjectionPath, createSurfaceUvPath, getProgramPathPoints,
  invalidateSurfacePaths, replaceProgramPathPoints, setPathCollision, setSurfacePathControl, type ProgramSnapshot, type RobotProgram } from '../src/workspace/program';
import { composePose, createFrameGraph } from '../src/workspace/frame-graph';
import { createSimulationProject, validateSimulationProject } from '../src/projects/schema';
import type { SceneSurface } from '../src/surface/types';
import type { SurfacePathSample } from '../src/workspace/surface-path';

const modelId = 'irb1100-4-0.58';
const selection = { robot: true, surfaceIds: ['mesh'] };
const planning = { kind: 'grinding' as const, clearanceMm: 0, autoAdjust: true };
const sample = (x = 10, y = 10): SurfacePathSample => ({ pose: { position: [x, y, 0], orientation: [1, 0, 0, 0] },
  pick: { surfaceId: 'mesh', surfaceRevision: 2, triangleIndex: 0, barycentric: [1 - (x + y) / 100, x / 100, y / 100], position: [x, y, 0], normal: [0, 0, 1] } });
const snapshot = (s = sample()): ProgramSnapshot => ({ pose: structuredClone(s.pose), joints: [0, 20, -30, 0, 40, 0], configuration: [0, 0, 0, 0], speedMmPerSecond: 100 });
const rolled = (s: SurfacePathSample): ProgramSnapshot => ({ ...snapshot(s), pose: composePose(s.pose, { position: [0, 0, 0], orientation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2] }) });
const mesh = (): SceneSurface => ({ id: 'mesh', name: 'Workpiece', revision: 2, visible: false,
  pose: { position: [10, 20, 30], orientation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2] }, source: { name: 'triangle.obj', format: 'obj', unit: 'mm' },
  mesh: { positions: [0, 0, 0, 10, 0, 0, 0, 20, 0], normals: [0, 0, 1, 0, 0, 1, 0, 0, 1] } });
function ordinary(): RobotProgram {
  let program = createProgramPath(createRobotProgram(modelId), 'Path', 'path').program;
  program = captureProgramPointToPath(program, 'path', snapshot(sample(10)), 'p1').program;
  return captureProgramPointToPath(program, 'path', snapshot(sample(20)), 'p2').program;
}
function surfaceProgram(kind: 'manual' | 'uv' | 'projection'): { program: RobotProgram; id: string } {
  let program = createProgramPath(createRobotProgram(modelId), 'Path', 'path').program;
  const samples = [sample(10), sample(20)];
  if (kind === 'manual') return { program: appendManualSurfacePoints(program, 'path', samples).program, id: 'path' };
  if (kind === 'projection') {
    const result = createSurfaceProjectionPath(program, samples, { widthMm: 10, heightMm: 10, offsetMm: 0, uSpacingMm: 5, vSpacingMm: 5, reverseNormal: false }, samples.map(s => snapshot(s)));
    return { program: result.program, id: result.value.id };
  }
  program = appendSurfacePathPoints(program, 'path', [sample(10, 10), sample(20, 10), sample(20, 20), sample(10, 20)], ['a', 'b', 'c', 'd']).program;
  for (const id of ['a', 'b', 'c', 'd']) program = setSurfacePathControl(program, 'path', id, true);
  const result = createSurfaceUvPath(program, 'path', program.paths[0].surface!.revision, samples, { uSpacingMm: 5, vSpacingMm: 5, reverseNormal: false });
  return { program: result.program, id: result.value.id };
}

describe('Path collision element selection', () => {
  it('transforms actual triangles once and includes hidden selected models', () => {
    const original = mesh(), before = structuredClone(original);
    const result = pathCollisionMeshes(selection, [original]);
    expect(result).toHaveLength(1); expect(result[0].id).toBe('mesh');
    [10, 20, 30, 10, 30, 30, -10, 20, 30].forEach((v, i) => expect(result[0].positions[i]).toBeCloseTo(v, 10));
    result[0].positions[0] = 999; expect(original).toEqual(before);
    expect(pathCollisionMeshes({ robot: false, surfaceIds: [] }, [original])).toEqual([]);
  });
  it('does not silently omit missing models or impose a model count limit', () => {
    expect(() => pathCollisionMeshes(selection, [])).toThrow('已删除');
    const surfaces = Array.from({ length: 65 }, (_, index) => ({ ...mesh(), id: `mesh-${index}` }));
    expect(pathCollisionMeshes({ robot: true, surfaceIds: surfaces.map(s => s.id) }, surfaces)).toHaveLength(65);
    expect(() => validatePathCollisionSelection({ robot: true, surfaceIds: ['mesh', 'mesh'] })).toThrow();
    expect(() => validatePathCollisionSelection({ robot: 'yes', surfaceIds: [] })).toThrow();
  });
  it('prepares meshes only for enabled bodies and retains missing-reference errors for tool-only checks', () => {
    expect(pathCollisionMeshes({ robot: false, surfaceIds: ['missing'] }, [])).toEqual([]);
    expect(pathCollisionMeshes({ robot: false, tool: false, surfaceIds: ['missing'] }, [])).toEqual([]);
    expect(() => pathCollisionMeshes({ robot: false, tool: true, surfaceIds: ['missing'] }, [])).toThrow('已删除');
    expect(pathCollisionMeshes({ robot: false, tool: true, surfaceIds: ['mesh'] }, [mesh()])).toHaveLength(1);
    const result = applyAutoAdjustedPath(ordinary(), 'path', [rolled(sample(10)), rolled(sample(20))], planning, { ...selection, tool: true });
    expect(result.program.paths[0].collision).toEqual({ ...selection, tool: true });
  });
  it('persists selection and protects stored nested settings against caller mutation', () => {
    const mutable = structuredClone(selection), before = ordinary();
    const result = applyAutoAdjustedPath(before, 'path', [rolled(sample(10)), rolled(sample(20))], planning, mutable);
    mutable.surfaceIds.push('other'); mutable.robot = false;
    expect(result.program.paths[0].planning).toEqual(planning);
    expect(result.program.paths[0].collision).toEqual(selection);
    expect(Object.isFrozen(result.program.paths[0].collision!.surfaceIds)).toBe(true);
    expect(result.value.map(p => [p.id, p.pointName])).toEqual(before.points.map(p => [p.id, p.pointName]));
    const project = createSimulationProject('Collision settings', modelId);
    project.scene.models[modelId] = { program: result.program, graph: createFrameGraph(modelId), robotPresent: true, joints: [0, 20, -30, 0, 40, 0] };
    const saved = validateSimulationProject(JSON.parse(JSON.stringify(project)));
    expect(saved.scene.models[modelId].program.paths[0].planning).toEqual(planning);
    expect(saved.scene.models[modelId].program.paths[0].planning).not.toHaveProperty('collision');
    expect(saved.scene.models[modelId].program.paths[0].collision).toEqual(selection);
    const invalid = JSON.parse(JSON.stringify(project)); invalid.scene.models[modelId].program.paths[0].collision.robot = 1;
    expect(() => validateSimulationProject(invalid)).toThrow('碰撞');
  });
  it('preserves inspector selection when omitted and applies explicit replacement atomically', () => {
    const before = setPathCollision(ordinary(), 'path', selection), values = [rolled(sample(10)), rolled(sample(20))];
    expect(applyAutoAdjustedPath(before, 'path', values, planning).program.paths[0].collision).toEqual(selection);
    const replacement = { robot: false, surfaceIds: ['other'] };
    const result = replaceProgramPathPoints(before, 'path', values, planning, replacement).program;
    expect(result.paths[0].collision).toEqual(replacement); expect(before.paths[0].collision).toEqual(selection);
    expect(() => applyAutoAdjustedPath(before, 'path', values, planning, { robot: true, surfaceIds: ['duplicate', 'duplicate'] })).toThrow();
    expect(before.paths[0].collision).toEqual(selection);
  });
});

describe('atomic Path robtarget adjustment', () => {
  it.each(['manual', 'uv', 'projection'] as const)('updates %s Z rolls and joints while retaining every anchor and source', kind => {
    const { program, id } = surfaceProgram(kind), path = program.paths.find(p => p.id === id)!, before = JSON.stringify(program);
    const result = applyAutoAdjustedPath(program, id, path.surface!.points.map(rolled), planning, selection);
    const next = result.program.paths.find(p => p.id === id)!;
    expect(JSON.stringify(program)).toBe(before);
    expect(next.surface!.points.map(p => [p.id, p.name, p.pick, p.pose.position])).toEqual(path.surface!.points.map(p => [p.id, p.name, p.pick, p.pose.position]));
    expect(next.collision).toEqual(selection); expect(next.planning).toEqual(planning);
    expect(next.surface!.source).toEqual(path.surface!.source); expect(next.surface!.settings).toEqual(path.surface!.settings);
    expect(next.surface!.revision).toBe(path.surface!.revision + 1); expect(next.surface!.resolvedRevision).toBe(next.surface!.revision);
    expect(getProgramPathPoints(result.program, id).map(p => p.pose)).toEqual(next.surface!.points.map(p => p.pose));
    expect(() => assertSurfacePathProgram(next, result.program.points, result.program.paths)).not.toThrow();
  });
  it('rejects moved targets, tilted normals, partial results and stale geometry atomically', () => {
    const { program, id } = surfaceProgram('manual'), path = program.paths[0], values = path.surface!.points.map(rolled), before = JSON.stringify(program);
    const moved = structuredClone(values); moved[1].pose.position[0] += 1;
    const tilted = structuredClone(values); tilted[1].pose.orientation = [Math.SQRT1_2, Math.SQRT1_2, 0, 0];
    for (const candidate of [moved, tilted, values.slice(1)]) expect(() => applyAutoAdjustedPath(program, id, candidate, planning)).toThrow();
    expect(() => applyAutoAdjustedPath(invalidateSurfacePaths(program, 'mesh'), id, values, planning)).toThrow('过期');
    expect(JSON.stringify(program)).toBe(before);
  });
  it('accepts fixed-orientation surface solving but refuses rotation when auto adjustment is disabled', () => {
    const { program, id } = surfaceProgram('manual'), points = program.paths[0].surface!.points;
    expect(applyAutoAdjustedPath(program, id, points.map(p => snapshot(p)), { ...planning, autoAdjust: false }).value).toHaveLength(2);
    expect(() => applyAutoAdjustedPath(program, id, points.map(rolled), { ...planning, autoAdjust: false })).toThrow('保持姿态');
  });
});
