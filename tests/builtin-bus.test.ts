import { describe, expect, it } from 'vitest';
import { Raycaster, DoubleSide, BufferGeometry, Float32BufferAttribute, Mesh, MeshBasicMaterial, Vector3 } from 'three';
import { BUILTIN_BUS, builtinBusDemoPick, createBuiltinBus } from '../src/surface/builtin-bus';
import { surfaceWorldMesh, validateSceneSurface, validateSurfacePickReference } from '../src/surface/validation';
import { planSurfaceProjectionReference } from '../src/surface/projection-reference';

describe('original built-in coach workpiece', () => {
  it('creates independent, serializable millimetre meshes with stable valid normals and anchors', () => {
    const first = createBuiltinBus({ id: 'first' }), second = createBuiltinBus({ id: 'second', name: '我的大巴' });
    expect(first.name).toBe(BUILTIN_BUS.name); expect(second.name).toBe('我的大巴');
    expect(first.source).toEqual({ name: 'builtin-coach-1-20.obj', format: 'obj', unit: 'mm' });
    expect(first.mesh.positions.length / 9).toBeGreaterThan(500);
    expect(first.mesh.positions.length / 9).toBeLessThan(2000);
    expect(validateSceneSurface(JSON.parse(JSON.stringify(first)))).toEqual(first);
    const pick = builtinBusDemoPick(first);
    expect(pick.position[0]).toBeCloseTo(382.5); expect(pick.position[1]).toBeCloseTo(0); expect(pick.position[2]).toBeCloseTo(230);
    expect(pick.normal).toEqual([1, 0, 0]); expect(() => validateSurfacePickReference(pick, first)).not.toThrow();
    first.mesh.positions[0] += 10;
    expect(second.mesh.positions[0]).toBe(62.5);
  });

  it('offers an unobstructed planar side patch and the advertised scaled silhouette', () => {
    const surface = createBuiltinBus(), mesh = surfaceWorldMesh(surface);
    const geometry = new BufferGeometry(); geometry.setAttribute('position', new Float32BufferAttribute(mesh.positions, 3));
    const material = new MeshBasicMaterial({ side: DoubleSide }), object = new Mesh(geometry, material);
    const ray = new Raycaster();
    try {
      // A 100 x 30 mm rectangle centred at the demo point stays on the actual
      // bus shell and clear of wheel/window detail; no proxy surface is used.
      for (const y of [-50, 0, 50]) for (const z of [215, 230, 245]) {
        ray.set(new Vector3(500, y, z), new Vector3(-1, 0, 0));
        const hits = ray.intersectObject(object);
        expect(hits.length).toBeGreaterThan(0); expect(hits[0].point.x).toBeCloseTo(382.5);
        expect(hits[0].face!.normal.x).toBeCloseTo(1);
      }
      geometry.computeBoundingBox();
      const size = geometry.boundingBox!.getSize(new Vector3());
      expect(size.toArray()).toEqual([154, 608, 170]);
    } finally { geometry.dispose(); material.dispose(); }
  });

  it('projects the default 60 x 40 mm demonstration rectangle onto twelve actual bus anchors', () => {
    const surface = createBuiltinBus(), anchor = builtinBusDemoPick(surface);
    const result = planSurfaceProjectionReference({ mesh: surfaceWorldMesh(surface), anchor,
      settings: { widthMm: 60, heightMm: 40, uSpacingMm: 20, vSpacingMm: 20, offsetMm: 30, reverseNormal: false },
      maxNormalStepDeg: 30, maxPoints: 256 });
    expect(result.status).toBe('success');
    if (result.status !== 'success') throw new Error(result.message);
    expect(result.points).toHaveLength(12); expect(result.rowOffsets).toHaveLength(3);
    for (const point of result.points) {
      expect(point.pose.position[0]).toBeCloseTo(382.5);
      expect(point.normal).toEqual([1, 0, 0]);
      expect(() => validateSurfacePickReference({ ...anchor, ...point.anchor, position: point.pose.position, normal: point.normal }, surface)).not.toThrow();
    }
  });
});
