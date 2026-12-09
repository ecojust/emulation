import { describe, expect, test } from 'vitest';
import * as THREE from 'three';
import type { Pose, Quaternion, Vec3 } from '../src/robot/types';
import { createSurfaceVisual, disposeSurfaceVisual, pickSurface } from '../src/scene/surface-visuals';
import { manualSurfacePickPose } from '../src/surface/manual-picking';
import { surfacePathGeometryReason } from '../src/surface/path-planning';
import { surfacePickPose } from '../src/surface/pose';
import type { SceneSurface, SurfacePick } from '../src/surface/types';
import { evaluateSurfaceAnchor } from '../src/surface/validation';
import { createFrameGraph, worldPointToPath } from '../src/workspace/frame-graph';
import type { ProgramPath } from '../src/workspace/program';

function surface(patch: Partial<SceneSurface> = {}): SceneSurface {
  return {
    id: 'model', name: 'Model', revision: 1, visible: true,
    pose: { position: [0, 0, 0], orientation: [1, 0, 0, 0] },
    source: { name: 'model.obj', format: 'obj', unit: 'mm' },
    mesh: {
      positions: [0, 0, 0, 100, 0, 0, 0, 100, 0],
      // Valid smooth shading normals differ from the triangle's geometric +Z.
      normals: [0, .6, .8, .6, 0, .8, 0, -.6, .8],
    }, ...patch,
  };
}
function pick(source: SceneSurface, barycentric: Vec3 = [.2, .3, .5], triangleIndex = 0): SurfacePick {
  const anchor = { triangleIndex, barycentric };
  return { ...anchor, surfaceId: source.id, surfaceRevision: source.revision, ...evaluateSurfaceAnchor(source, anchor) };
}
function axis(pose: Pose, vector = [0, 0, 1]): number[] {
  const [w, x, y, z] = pose.orientation;
  return new THREE.Vector3(...vector).applyQuaternion(new THREE.Quaternion(x, y, z, w)).toArray();
}
function close(actual: readonly number[], expected: readonly number[]): void {
  actual.forEach((value, index) => expect(value).toBeCloseTo(expected[index], 10));
}

describe('manual model targets', () => {
  test('uses the triangle normal rather than interpolated vertex normals without changing the pick', () => {
    const source = surface(), selected = pick(source), before = structuredClone({ source, selected });
    expect(selected.normal).not.toEqual([0, 0, 1]);
    const pose = manualSurfacePickPose(source, selected);
    close(pose.position, [30, 50, 0]); close(axis(pose), [0, 0, 1]);
    expect({ source, selected }).toEqual(before);
  });

  test('transforms the face normal and millimetre position through the model pose once', () => {
    const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2);
    const source = surface({ pose: { position: [200, -300, 400], orientation: [q.w, q.x, q.y, q.z] } });
    const pose = manualSurfacePickPose(source, pick(source));
    close(pose.position, [230, -300, 450]); close(axis(pose), [0, -1, 0]);
  });

  test('keeps the same winding-derived normal for real front and back ray hits', () => {
    const source = surface(), visual = createSurfaceVisual(source);
    try {
      for (const direction of [-1, 1]) {
        const ray = new THREE.Raycaster(new THREE.Vector3(.02, .03, -.1 * direction), new THREE.Vector3(0, 0, direction));
        const selected = pickSurface(ray, [visual]);
        expect(selected).not.toBeNull();
        close(axis(manualSurfacePickPose(source, selected!)), [0, 0, 1]);
      }
    } finally { disposeSurfaceVisual(visual); }
  });

  test('uses the selected triangle index and preserves its reversed winding', () => {
    const source = surface();
    source.mesh.positions.push(0, 0, 50, 0, 100, 50, 100, 0, 50);
    source.mesh.normals.push(0, 0, -1, 0, 0, -1, 0, 0, -1);
    const pose = manualSurfacePickPose(source, pick(source, [.2, .3, .5], 1));
    close(pose.position, [50, 30, 50]); close(axis(pose), [0, 0, -1]);
  });

  test('preserves the preceding roll on coplanar clicks', () => {
    const source = surface();
    const previous: Quaternion = [Math.cos(.35), 0, 0, Math.sin(.35)];
    const pose = manualSurfacePickPose(source, pick(source), previous);
    close(pose.orientation, previous); close(axis(pose), [0, 0, 1]);
    close(axis(pose, [1, 0, 0]), [Math.cos(.7), Math.sin(.7), 0]);
  });

  test('rejects hidden, stale and malformed anchors rather than adding displaced targets', () => {
    const source = surface(), selected = pick(source);
    expect(() => manualSurfacePickPose({ ...source, visible: false }, selected)).toThrow('隐藏');
    expect(() => manualSurfacePickPose(source, { ...selected, surfaceId: 'different' })).toThrow('重新点选');
    expect(() => manualSurfacePickPose(source, { ...selected, surfaceRevision: 0 })).toThrow('重新点选');
    expect(() => manualSurfacePickPose(source, { ...selected, triangleIndex: 99 })).toThrow('三角形不存在');
    expect(() => manualSurfacePickPose(source, { ...selected, position: [0, 0, 0] })).toThrow('位置与模型锚点不一致');
    expect(() => manualSurfacePickPose(source, { ...selected, barycentric: [0, 0, 0] })).toThrow('重心坐标无效');
  });

  test('rejects a degenerate triangle even if stored normals are finite', () => {
    const source = surface(); source.mesh.positions = [0, 0, 0, 1, 0, 0, 2, 0, 0];
    expect(() => manualSurfacePickPose(source, pick(source))).toThrow('三角面法向量无效');
  });

  test('validates face alignment in a rotated Path frame while retaining smooth pick metadata', () => {
    const source = surface({ pose: { position: [200, 300, 400], orientation: [Math.SQRT1_2, Math.SQRT1_2, 0, 0] } });
    const graph = {
      ...createFrameGraph('irb1100-4-0.58'),
      paths: { manual: { parent: { kind: 'world' as const }, localPose: { position: [50, -20, 70] as Vec3, orientation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2] as Quaternion } } },
    };
    const selected = pick(source);
    const point = { id: 's1', name: 'S001', pick: selected, pose: worldPointToPath(graph, 'manual', manualSurfacePickPose(source, selected)) };
    const path: ProgramPath = {
      id: 'manual', name: 'Manual', pointIds: [], surface: {
        kind: 'manual', revision: 1, surfaceId: source.id, surfaceRevision: source.revision, points: [point], controlPointIds: [],
      },
    };
    expect(surfacePathGeometryReason(path, graph, [source])).toBeNull();
    const smoothed = { ...point, pose: worldPointToPath(graph, path.id, surfacePickPose(selected)) };
    expect(surfacePathGeometryReason({ ...path, surface: { ...path.surface!, points: [smoothed] } }, graph, [source])).toMatch(/Z 轴/);
    expect(surfacePathGeometryReason(path, graph, [{ ...source, revision: source.revision + 1 }])).toMatch(/失效/);
  });
});
