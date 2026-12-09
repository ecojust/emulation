import { beforeEach, describe, expect, it, vi } from 'vitest';
import { execFileSync } from 'node:child_process';
import { resolve } from 'node:path';
import { forwardKinematics, inverseKinematics, quaternionToMatrix } from '../src/robot/kinematics';
import { getRobotModel } from '../src/robot/model';
import { planGrindingReference } from '../src/robot/grinding-reference';
import type { GrindingRequest } from '../src/robot/grinding-types';
import type { EndpointInspectionRequest } from '../src/robot/endpoint-inspection';
import { composePose, identityPose } from '../src/workspace/frame-graph';
import type { SurfaceGeneratedPoint } from '../src/surface/generation-types';
import type { Vec3 } from '../src/robot/types';
import { createBuiltinBus, builtinBusDemoPick } from '../src/surface/builtin-bus';
import { surfaceWorldMesh } from '../src/surface/validation';
import { planSurfaceProjectionReference } from '../src/surface/projection-reference';
import { validateSurfaceProjectionResult } from '../src/surface/projection-validation';
import type { SurfaceProjectionRequest } from '../src/surface/projection-types';
import { validateEndpointSolutions } from '../src/robot/endpoint-inspection-validation';

const clients = vi.hoisted(() => ({ endpoint: vi.fn(), generic: vi.fn(), motion: vi.fn() }));
vi.mock('../src/robot/endpoint-inspection', () => ({ inspectEndpoint: clients.endpoint }));
vi.mock('../src/robot/generic-endpoint', () => ({ inspectGenericEndpoint: clients.generic }));
vi.mock('../src/robot/grinding', () => ({ planGrindingPath: clients.motion }));
import { planProjectionPath, projectionRollCandidates, rollProjectionPose, type ProjectionPathPlanInput } from '../src/surface/projection-planning';

function fixture(): ProjectionPathPlanInput {
  const model = getRobotModel('irb1100-4-0.58'), ready = forwardKinematics(model, model.readyJoints).pose;
  const matrix = quaternionToMatrix(ready.orientation), normal: Vec3 = [matrix[2], matrix[6], matrix[10]];
  const points: SurfaceGeneratedPoint[] = [0, 1, 2].map(index => ({ pose: { position: [ready.position[0] + index * 2, ready.position[1], ready.position[2]], orientation: [...ready.orientation] }, normal: [...normal], anchor: { triangleIndex: 0, barycentric: [1 - index / 2, index / 2, 0] }, uv: [index / 2, 0], row: 0 }));
  return { points, request: { robot: { kind: 'abb', modelId: model.id }, basePose: identityPose(), toolPose: identityPose(), startJoints: [...model.readyJoints], toolRadiusMm: 0, clearanceMm: 0, speedMmPerSecond: 50, zones: [] } };
}
beforeEach(() => {
  clients.endpoint.mockReset().mockImplementation(async (request: EndpointInspectionRequest) => inverseKinematics(getRobotModel(request.modelId), request.pose, request.seedJoints));
  clients.generic.mockReset();
  clients.motion.mockReset().mockImplementation(async (request: GrindingRequest) => planGrindingReference(request));
});

describe('surface-normal roll search and verified continuous path', () => {
  it('starts at zero and uses the preceding successful roll before nearby alternatives', () => {
    expect(projectionRollCandidates(null).slice(0, 4)).toEqual([0, 15, 30, 45]);
    expect(projectionRollCandidates(345).slice(0, 5)).toEqual([345, 0, 330, 15, 315]);
    expect(new Set(projectionRollCandidates(345)).size).toBe(24);
    for (const step of [0, 4, 91, 17, NaN]) expect(() => projectionRollCandidates(null, step)).toThrow();
  });
  it('rolls around the local normal without moving the TCP', () => {
    const point = fixture().points[0];
    for (const roll of [0, 15, 90, 180, 345]) {
      const pose = rollProjectionPose(point.pose, roll), matrix = quaternionToMatrix(pose.orientation);
      expect(pose.position).toEqual(point.pose.position);
      [matrix[2], matrix[6], matrix[10]].forEach((value, axis) => expect(value).toBeCloseTo(point.normal[axis], 12));
    }
  });
  it('keeps zero roll when reachable, verifies each segment, and joins correct target/configuration order', async () => {
    const input = fixture(), copy = structuredClone(input), result = await planProjectionPath(input);
    expect(input).toEqual(copy); expect(result.rollAnglesDeg).toEqual([0, 0, 0]); expect(result.attempts).toBe(3);
    expect(result.motion.waypoints.map(point => point.targetIndex)).toEqual([0, 1, 2]);
    expect(result.motion.waypoints.map(point => point.kind)).toEqual(['transfer', 'process', 'process']);
    expect(new Set(result.motion.waypoints.map(point => point.configuration![3])).size).toBe(1);
    result.points.forEach((point, index) => {
      expect({ ...point, pose: undefined }).toEqual({ ...copy.points[index], pose: undefined });
      expect(point.pose.position).toEqual(copy.points[index].pose.position);
      point.pose.orientation.forEach((value, axis) => expect(value).toBeCloseTo(copy.points[index].pose.orientation[axis], 14));
    });
    expect(result.motion.path[0].t).toBe(0); expect(result.motion.path.at(-1)!.t).toBe(1);
    clients.motion.mock.calls.forEach(([request]) => expect(request).toMatchObject({ orientation: null, allowDetours: false }));
  });
  it('propagates the first reachable nonzero roll and retries a failed continuous leg', async () => {
    clients.endpoint.mockResolvedValueOnce([]);
    clients.motion.mockResolvedValueOnce({ status: 'failure', code: 'unreachable', message: '该方向的直线段不可达。' });
    const input = fixture(), result = await planProjectionPath(input);
    expect(result.rollAnglesDeg).toEqual([30, 30, 30]); expect(result.attempts).toBe(5);
    result.points.forEach((point, index) => {
      expect(point.pose.position).toEqual(input.points[index].pose.position);
      expect(point.anchor).toEqual(input.points[index].anchor);
      const matrix = quaternionToMatrix(point.pose.orientation);
      [matrix[2], matrix[6], matrix[10]].forEach((value, axis) => expect(value).toBeCloseTo(point.normal[axis], 12));
    });
  });
  it('applies world-base and flange-tool transforms once before endpoint IK', async () => {
    const input = fixture(), flange = input.points[0].pose;
    input.request.basePose = { position: [100, -20, 30], orientation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2] };
    input.request.toolPose = { position: [0, 0, 10], orientation: [1, 0, 0, 0] };
    input.points = input.points.map(point => {
      const pose = composePose(composePose(input.request.basePose, point.pose), input.request.toolPose), matrix = quaternionToMatrix(pose.orientation);
      return { ...point, pose, normal: [matrix[2], matrix[6], matrix[10]] as Vec3 };
    });
    await planProjectionPath(input);
    const actual = (clients.endpoint.mock.calls[0][0] as EndpointInspectionRequest).pose;
    actual.position.forEach((value, axis) => expect(value).toBeCloseTo(flange.position[axis], 8));
    actual.orientation.forEach((value, axis) => expect(value).toBeCloseTo(flange.orientation[axis], 8));
  });
  it('fails atomically when a later point is unreachable for every sampled roll', async () => {
    const input = fixture(); input.points[1].pose.position = [5000, 5000, 5000];
    await expect(planProjectionPath(input)).rejects.toThrow(/第 2 个投影点/);
    expect(clients.endpoint).toHaveBeenCalledTimes(25); expect(clients.motion).toHaveBeenCalledTimes(1);
  });
  it('surfaces native failures and rejects malformed motion without returning a partial path', async () => {
    clients.endpoint.mockRejectedValueOnce(new Error('native unavailable'));
    await expect(planProjectionPath(fixture())).rejects.toThrow('native unavailable'); expect(clients.motion).not.toHaveBeenCalled();
    clients.motion.mockImplementationOnce(async (request: GrindingRequest) => {
      const result = planGrindingReference(request); if (result.status === 'success') result.path[1].joints[0] += 40;
      return result;
    });
    await expect(planProjectionPath(fixture())).rejects.toThrow();
  });
  it('does not accept endpoint or motion results after cancellation', async () => {
    const before = new AbortController(); before.abort();
    await expect(planProjectionPath(fixture(), before.signal)).rejects.toMatchObject({ name: 'AbortError' });
    expect(clients.endpoint).not.toHaveBeenCalled();
    const duringEndpoint = new AbortController();
    clients.endpoint.mockImplementationOnce(async () => { duringEndpoint.abort(); return []; });
    await expect(planProjectionPath(fixture(), duringEndpoint.signal)).rejects.toMatchObject({ name: 'AbortError' });
    expect(clients.motion).not.toHaveBeenCalled();
    const duringMotion = new AbortController();
    clients.motion.mockImplementationOnce(async (request: GrindingRequest) => { const result = planGrindingReference(request); duringMotion.abort(); return result; });
    await expect(planProjectionPath(fixture(), duringMotion.signal)).rejects.toMatchObject({ name: 'AbortError' });
  });
  it('rejects off-normal poses and invalid counts before contacting the solver', async () => {
    const input = fixture(); input.points[0].normal = [0, 0, 1];
    await expect(planProjectionPath(input)).rejects.toThrow(/Z 轴/);
    await expect(planProjectionPath({ ...fixture(), points: [] })).rejects.toThrow(/256/);
    expect(clients.endpoint).not.toHaveBeenCalled();
  });
  it('takes an immutable snapshot before asynchronous inspection', async () => {
    const input = fixture(), original = structuredClone(input);
    clients.endpoint.mockImplementationOnce(async (request: EndpointInspectionRequest) => {
      input.points[1].pose.position[0] = 5000; input.request.speedMmPerSecond = 1000;
      return inverseKinematics(getRobotModel(request.modelId), request.pose, request.seedJoints);
    });
    const result = await planProjectionPath(input);
    expect(result.points.map(point => point.pose.position)).toEqual(original.points.map(point => point.pose.position));
    clients.motion.mock.calls.forEach(([request]) => expect(request.speedMmPerSecond).toBe(50));
  });
  it('projects the built-in bus demo patch and solves every target from the ABB ready joints', async () => {
    const surface = createBuiltinBus(), pick = builtinBusDemoPick(surface);
    const geometry = planSurfaceProjectionReference({ mesh: surfaceWorldMesh(surface), anchor: pick,
      settings: { widthMm: 60, heightMm: 40, uSpacingMm: 20, vSpacingMm: 20, offsetMm: 30, reverseNormal: false }, maxNormalStepDeg: 30, maxPoints: 256 });
    if (geometry.status !== 'success') throw new Error(geometry.message);
    const result = await planProjectionPath({ points: geometry.points, request: fixture().request });
    expect(result.points).toHaveLength(12);
    expect(result.motion.waypoints).toHaveLength(12);
    expect(result.motion.waypoints.map(point => point.targetIndex)).toEqual(Array.from({ length: 12 }, (_, index) => index));
    expect(new Set(result.motion.waypoints.map(point => point.configuration![3])).size).toBe(1);
    expect(result.rollAnglesDeg.slice(1).every(angle => angle === result.rollAnglesDeg[0])).toBe(true);
    // The patch crosses Y=0, so axis 1 must cross a quadrant boundary. Retain
    // the smooth physical branch instead of pretending full confdata is equal.
    expect(new Set(result.motion.waypoints.map(point => point.configuration!.join(','))).size).toBeGreaterThan(1);
    result.points.forEach((point, index) => {
      expect(point.pose.position).toEqual(geometry.points[index].pose.position);
      expect(point.pose.position[0]).toBeCloseTo(382.5, 8);
      const matrix = quaternionToMatrix(point.pose.orientation);
      expect(matrix[2]).toBeCloseTo(1, 10); expect(matrix[6]).toBeCloseTo(0, 10); expect(matrix[10]).toBeCloseTo(0, 10);
    });
  });
  it('completes the built-in bus projection and roll search using actual Rust geometry, IK and motion', async () => {
    const nativePath = process.env.EMULATION_NATIVE_CORE || resolve(process.env.CARGO_TARGET_DIR || 'target', 'debug', process.platform === 'win32' ? 'core-cli.exe' : 'core-cli');
    const native = (op: string, request: unknown): unknown => {
      const response = JSON.parse(execFileSync(nativePath, { input: JSON.stringify({ op, request }) + '\n', encoding: 'utf8', maxBuffer: 8 * 1024 * 1024, timeout: 30_000 }));
      expect(response.error).toBeUndefined(); return response.result;
    };
    clients.endpoint.mockImplementation(async (request: EndpointInspectionRequest) => validateEndpointSolutions(native('inspect', request), request));
    clients.motion.mockImplementation(async (request: GrindingRequest) => native('grinding', request));
    const surface = createBuiltinBus(), pick = builtinBusDemoPick(surface);
    const request: SurfaceProjectionRequest = { mesh: surfaceWorldMesh(surface), anchor: pick, settings: { widthMm: 60, heightMm: 40, uSpacingMm: 20, vSpacingMm: 20, offsetMm: 30, reverseNormal: false }, maxNormalStepDeg: 30, maxPoints: 256 };
    const geometry = validateSurfaceProjectionResult(native('projection', request), request);
    if (geometry.status !== 'success') throw new Error(geometry.message);
    const result = await planProjectionPath({ points: geometry.points, request: fixture().request });
    expect(result.points).toHaveLength(12); expect(result.motion.waypoints).toHaveLength(12);
    expect(result.rollAnglesDeg.slice(1).every(angle => angle === result.rollAnglesDeg[0])).toBe(true);
    expect(new Set(result.motion.waypoints.map(point => point.configuration![3])).size).toBe(1);
    expect(result.points.map(point => point.pose.position)).toEqual(geometry.points.map(point => point.pose.position));
  });
});
