import { describe, expect, it } from 'vitest';
import { quaternionDistanceDeg, quaternionToMatrix } from '../src/robot/kinematics';
import { eulerZYXToQuaternion } from '../src/robot/rapid';
import type { Pose, Vec3 } from '../src/robot/types';
import { composePose, createFrameGraph, pathPointToWorld, worldPointToPath } from '../src/workspace/frame-graph';
import {
  appendSurfacePathPoints, applyAutoAdjustedPath, assertSurfacePathProgram, captureProgramPointToPath, createProgramPath, createRobotProgram,
  createSurfaceUvPath, getProgramPathPoints, invalidateSurfaceSolutions, rotateProgramPointLocalZ, setSurfacePathControl,
  setPathCollision, surfacePathDisabledReason, updateProgramPoint, type ProgramSnapshot, type RobotProgram,
} from '../src/workspace/program';
import { constrainTargetLocalZRotation, rotateTargetLocalZ, TARGET_ROLL_LIMIT_DEG } from '../src/workspace/target-rotation';
import { surfacePathGeometryReason } from '../src/surface/path-planning';
import type { SceneSurface } from '../src/surface/types';
import { validateSurfacePath, type SurfacePathSample } from '../src/workspace/surface-path';

const pose = (position: Vec3 = [110.125, -42.7, 361.2], angles: Vec3 = [37, 58, -21]): Pose => ({ position, orientation: eulerZYXToQuaternion(angles) });
const toolZ = (value: Pose): Vec3 => { const m = quaternionToMatrix(value.orientation); return [m[2], m[6], m[10]]; };
function nearPose(actual: Pose, expected: Pose) {
  actual.position.forEach((value, axis) => expect(value).toBeCloseTo(expected.position[axis], 9));
  expect(quaternionDistanceDeg(actual.orientation, expected.orientation)).toBeLessThan(1e-5);
}
const snapshot = (value = pose()): ProgramSnapshot => ({ pose: value, joints: [12, 20, -30, -15, 40, 18], configuration: [0, -1, 0, 0], speedMmPerSecond: 120, motionRole: 'process' });
function ordinary(modelId = 'irb1100-4-0.58') {
  const program = createProgramPath(createRobotProgram(modelId), 'Polish', 'path').program;
  const input = snapshot(); if (modelId !== 'irb1100-4-0.58') input.configuration = null;
  return captureProgramPointToPath(program, 'path', input, 'target').program;
}

describe('local tool-Z target rotation', () => {
  it('rolls about the target Z rather than the world Z and fixes the exact target position', () => {
    const start: Pose = { position: [123.456789, -19.2, 473.8], orientation: [Math.SQRT1_2, 0, Math.SQRT1_2, 0] };
    const result = rotateTargetLocalZ(start, 90);
    expect(result.position).toEqual(start.position);
    result.orientation.forEach(value => expect(value).toBeCloseTo(.5, 14));
    toolZ(result).forEach((value, axis) => expect(value).toBeCloseTo([1, 0, 0][axis], 14));
    expect(start.orientation).toEqual([Math.SQRT1_2, 0, Math.SQRT1_2, 0]);
  });

  it.each([-3600, -360, -90, 0, 37.25, 180, 360, 3600])('preserves the tool direction for %s degrees in a rotated, translated parent', angle => {
    const start = pose(), parent = pose([411, -300, 173], [-72, 38, 66]);
    const originalWorld = composePose(parent, start), localRotation = rotateTargetLocalZ(start, angle);
    nearPose(composePose(parent, localRotation), rotateTargetLocalZ(originalWorld, angle));
    toolZ(localRotation).forEach((value, axis) => expect(value).toBeCloseTo(toolZ(start)[axis], 13));
    expect(localRotation.position).toEqual(start.position);
  });

  it('accepts equivalent quaternion signs and strips only world-to-local arithmetic drift', () => {
    const start = pose(), parent = pose([1e5, -2000, 73], [-27, 82, 16]);
    const graph = { ...createFrameGraph('irb1100-4-0.58'), paths: { path: { parent: { kind: 'world' as const }, localPose: parent } } };
    const world = pathPointToWorld(graph, 'path', start), requested = rotateTargetLocalZ(world, 75);
    requested.orientation = requested.orientation.map(value => -value) as Pose['orientation'];
    const roundtrip = worldPointToPath(graph, 'path', requested);
    const result = constrainTargetLocalZRotation(start, roundtrip);
    expect(result.position).toEqual(start.position);
    nearPose(result, rotateTargetLocalZ(start, 75));
    const same = constrainTargetLocalZRotation(start, { position: [...start.position], orientation: start.orientation.map(value => -value) as Pose['orientation'] });
    nearPose(same, start);
  });

  it('rejects translation, local tilt, bad quaternions and unbounded numeric input', () => {
    const start = pose(), moved = rotateTargetLocalZ(start, 10);
    moved.position[1] += .001;
    expect(() => constrainTargetLocalZRotation(start, moved)).toThrow('位置');
    const tilted = composePose(start, { position: [0, 0, 0], orientation: eulerZYXToQuaternion([0, 0, .01]) });
    expect(() => constrainTargetLocalZRotation(start, tilted)).toThrow('工具 Z');
    for (const angle of [NaN, Infinity, -Infinity, TARGET_ROLL_LIMIT_DEG + 1]) expect(() => rotateTargetLocalZ(start, angle)).toThrow();
    expect(() => rotateTargetLocalZ({ ...start, orientation: [0, 0, 0, 0] }, 10)).toThrow();
    expect(() => rotateTargetLocalZ({ ...start, position: [NaN, 0, 0] }, 10)).toThrow();
  });
});

describe('atomic solved target edits', () => {
  it('preserves identity, order, speed and processing role while replacing only pose and solved joints/config', () => {
    const before = ordinary(), previous = before.points[0], serialized = JSON.stringify(before);
    const input = { ...snapshot(rotateTargetLocalZ(previous.pose, 30)), joints: [12, 20, -30, -15, 40, 48] as ProgramSnapshot['joints'], speedMmPerSecond: 500, motionRole: 'transfer' as const };
    const changed = rotateProgramPointLocalZ(before, previous.id, previous.revision, input), point = changed.value;
    expect(point.id).toBe(previous.id); expect(point.pathId).toBe(previous.pathId); expect(point.pointName).toBe(previous.pointName);
    expect(changed.program.paths).toBe(before.paths); expect(changed.program.nextPointNumber).toBe(before.nextPointNumber);
    expect(point.speedMmPerSecond).toBe(120); expect(point.motionRole).toBe('process');
    expect(point.revision).toBe(previous.revision + 1); expect(changed.program.revision).toBe(before.revision + 1);
    expect(point.joints[5]).toBe(48); expect(point.configuration).toEqual(input.configuration);
    expect(JSON.stringify(before)).toBe(serialized);
    input.pose.position[0] = 99; input.pose.orientation[0] = 0; input.joints[5] = 999;
    expect(point.pose.position).toEqual(previous.pose.position); expect(point.joints[5]).toBe(48);
    expect(() => { point.pose.orientation[0] = 99; }).toThrow();
  });

  it('keeps generic manufacturer configuration empty', () => {
    const program = ordinary('yaskawa-gp7'), point = program.points[0];
    const changed = rotateProgramPointLocalZ(program, point.id, point.revision, { ...point, pose: rotateTargetLocalZ(point.pose, -25) });
    expect(changed.value.configuration).toBeNull();
    expect(() => rotateProgramPointLocalZ(program, point.id, point.revision, { ...point, configuration: [0, 0, 0, 0] })).toThrow('非 ABB');
  });

  it('rejects late results, removed membership, invalid solutions and tilted targets without touching the original', () => {
    const before = ordinary(), point = before.points[0], unchanged = JSON.stringify(before);
    const changed = rotateProgramPointLocalZ(before, point.id, point.revision, { ...point, pose: rotateTargetLocalZ(point.pose, 15) }).program;
    expect(() => rotateProgramPointLocalZ(changed, point.id, point.revision, point)).toThrow('过期');
    expect(() => rotateProgramPointLocalZ(before, 'missing', 0, point)).toThrow('不存在');
    expect(() => rotateProgramPointLocalZ({ ...before, paths: [] }, point.id, 0, point)).toThrow('所属 Path');
    expect(() => rotateProgramPointLocalZ(before, point.id, NaN, point)).toThrow('过期');
    expect(() => rotateProgramPointLocalZ(before, point.id, 0, { ...point, joints: [NaN, 0, 0, 0, 0, 0] })).toThrow();
    expect(() => rotateProgramPointLocalZ(before, point.id, 0, { ...point, configuration: null })).toThrow();
    expect(() => rotateProgramPointLocalZ(before, point.id, 0, { ...point, pose: composePose(point.pose, pose([0, 0, 0], [0, 5, 0])) })).toThrow('工具 Z');
    expect(JSON.stringify(before)).toBe(unchanged);
  });
});

/** Rotated workpiece and independent Path frames exercise real world-space surface validation. */
function uvFixture(reverseNormal = false) {
  const surface: SceneSurface = { id: 'mesh', name: 'Workpiece', revision: 2, visible: true, source: { name: 'plane.stl', format: 'stl', unit: 'mm' },
    pose: pose([350, -80, 220], [23, -19, 41]), mesh: { positions: [0, 0, 0, 100, 0, 0, 0, 100, 0], normals: [0, 0, 1, 0, 0, 1, 0, 0, 1] } };
  const graph = { ...createFrameGraph('irb1100-4-0.58'), paths: {
    region: { parent: { kind: 'world' as const }, localPose: pose([40, -15, 38], [11, 52, -30]) },
    uv: { parent: { kind: 'world' as const }, localPose: pose([-30, 65, 23], [-47, 12, 27]) },
  } };
  function sample(x: number, y: number, pathId: string): SurfacePathSample {
    const world = composePose(surface.pose, { position: [x, y, 0], orientation: pathId === 'uv' && reverseNormal ? [0, 1, 0, 0] : [1, 0, 0, 0] });
    return { pose: worldPointToPath(graph, pathId, world), pick: { surfaceId: surface.id, surfaceRevision: surface.revision,
      triangleIndex: 0, barycentric: [1 - (x + y) / 100, x / 100, y / 100], position: [...world.position], normal: toolZ(surface.pose) } };
  }
  let program = createProgramPath(createRobotProgram(graph.modelId), 'Region', 'region').program;
  program = appendSurfacePathPoints(program, 'region', [sample(10, 10, 'region'), sample(20, 10, 'region'), sample(20, 20, 'region'), sample(10, 20, 'region')], ['s1', 's2', 's3', 's4']).program;
  for (const id of ['s1', 's2', 's3', 's4']) program = setSurfacePathControl(program, 'region', id, true);
  const samples = [sample(12, 12, 'uv'), sample(17, 12, 'uv')];
  program = createSurfaceUvPath(program, 'region', program.paths[0].surface!.revision, samples, { uSpacingMm: 5, vSpacingMm: 5, reverseNormal },
    { id: 'uv', pointIds: ['u1', 'u2'], resolvedSnapshots: samples.map(value => snapshot(value.pose)) }).program;
  return { program, graph, surface };
}
const uv = (program: RobotProgram) => program.paths.find(path => path.id === 'uv')!;

describe('explicit local-Z edits on solved surface targets', () => {
  it.each(['uv', 'manual', 'projection'] as const)('keeps %s targets synchronized after automatic adjustment without dropping collision settings', kind => {
    const fixture = uvFixture(), original = uv(fixture.program).surface!;
    const { source: _source, settings: _settings, ...geometry } = original;
    const surface = kind === 'uv' ? original : validateSurfacePath({ ...geometry, kind,
      ...(kind === 'projection' ? { settings: { widthMm: 10, heightMm: 10, offsetMm: 0, uSpacingMm: 5, vSpacingMm: 5, reverseNormal: false } } : {}) });
    let program: RobotProgram = { ...fixture.program, paths: fixture.program.paths.map(path => path.id === 'uv' ? { ...path, surface } : path) };
    const collision = { robot: true, surfaceIds: ['mesh', 'deleted-mesh'] };
    program = setPathCollision(program, 'uv', collision);
    program = applyAutoAdjustedPath(program, 'uv', getProgramPathPoints(program, 'uv'), { kind: 'grinding', clearanceMm: 3, autoAdjust: true }).program;
    const before = uv(program), previous = getProgramPathPoints(program, 'uv')[0];
    const result = rotateProgramPointLocalZ(program, previous.id, previous.revision,
      { ...previous, pose: rotateTargetLocalZ(previous.pose, 25) });
    const changed = uv(result.program);
    expect(changed.collision).toEqual(collision);
    expect(changed.planning).toEqual(before.planning);
    expect(changed.surface!.kind).toBe(kind);
    expect(changed.surface!.points[0].pose).toEqual(result.value.pose);
    expect(changed.surface!.points[0].pick).toEqual(before.surface!.points[0].pick);
    expect(changed.surface!.points[1]).toEqual(before.surface!.points[1]);
    expect(changed.surface!.revision).toBe(before.surface!.revision + 1);
    expect(changed.surface!.resolvedRevision).toBe(changed.surface!.revision);
    expect(changed.pointIds).toEqual(before.pointIds);
    expect(surfacePathGeometryReason(changed, fixture.graph, [fixture.surface])).toBeNull();
    expect(() => assertSurfacePathProgram(changed, result.program.points, result.program.paths)).not.toThrow();
    expect(() => updateProgramPoint(program, previous.id, { ...previous, pose: result.value.pose })).toThrow('位置和法向');
    expect(uv(program).surface!.points[0].pose).toEqual(previous.pose);
  });

  it.each([false, true])('keeps model anchors and %s reversed-normal geometry valid while updating both saved target representations', reverseNormal => {
    const { program, graph, surface } = uvFixture(reverseNormal), path = uv(program), previous = getProgramPathPoints(program, path.id)[0];
    expect(surfacePathGeometryReason(path, graph, [surface])).toBeNull();
    const result = rotateProgramPointLocalZ(program, previous.id, previous.revision, { ...previous, pose: rotateTargetLocalZ(previous.pose, 40), joints: [12, 20, -30, -15, 40, 58] });
    const changed = uv(result.program), point = result.value;
    expect(changed.surface!.revision).toBe(path.surface!.revision + 1);
    expect(changed.surface!.resolvedRevision).toBe(changed.surface!.revision);
    expect(changed.surface!.points[0].pose).toEqual(point.pose);
    expect(changed.surface!.points[0].pick).toEqual(path.surface!.points[0].pick);
    expect(changed.surface!.points[0].id).toBe('u1');
    expect(changed.surface!.points[1]).toEqual(path.surface!.points[1]);
    expect(changed.surface!.source).toEqual(path.surface!.source); expect(changed.surface!.settings).toEqual(path.surface!.settings);
    expect(changed.pointIds).toEqual(path.pointIds);
    expect(result.program.points.find(item => item.id !== previous.id)).toBe(program.points.find(item => item.id !== previous.id));
    expect(surfacePathDisabledReason(changed, { paths: result.program.paths, surfaceRevision: surface.revision })).toBeNull();
    expect(surfacePathGeometryReason(changed, graph, [surface])).toBeNull();
    expect(() => assertSurfacePathProgram(changed, result.program.points, result.program.paths)).not.toThrow();
    // Candidate-preview updates must continue to reject arbitrary target changes.
    expect(() => updateProgramPoint(program, previous.id, { ...previous, pose: point.pose })).toThrow('位置和法向');
    expect(uv(program).surface!.revision).toBe(path.surface!.revision);
  });

  it('rejects stale sources, invalidated/unsolved geometry and inconsistent paired targets atomically', () => {
    const { program } = uvFixture(), point = getProgramPathPoints(program, 'uv')[0], serialized = JSON.stringify(program);
    const edit = { ...point, pose: rotateTargetLocalZ(point.pose, 25) };
    const staleSource = { ...program, paths: program.paths.map(path => path.id === 'region' ? { ...path, surface: { ...path.surface!, revision: path.surface!.revision + 1 } } : path) };
    expect(() => rotateProgramPointLocalZ(staleSource, point.id, point.revision, edit)).toThrow('源区域');
    const staleUv = { ...program, paths: program.paths.map(path => path.id === 'uv' ? { ...path, surface: { ...path.surface!, invalidated: true as const } } : path) };
    expect(() => rotateProgramPointLocalZ(staleUv, point.id, point.revision, edit)).toThrow('已改变');
    expect(() => rotateProgramPointLocalZ(invalidateSurfaceSolutions(program), point.id, point.revision, edit)).toThrow('不存在');
    const unpaired = { ...program, paths: program.paths.map(path => path.id === 'uv' ? { ...path, surface: { ...path.surface!, points: path.surface!.points.map((sample, index) => index === 0 ? { ...sample, pose: rotateTargetLocalZ(sample.pose, 5) } : sample) } } : path) };
    expect(() => rotateProgramPointLocalZ(unpaired, point.id, point.revision, edit)).toThrow('对应');
    expect(JSON.stringify(program)).toBe(serialized);
  });
});
