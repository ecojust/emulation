import type { Vec3 } from '../robot/types';
import { evaluateSurfaceAnchor, validateSceneSurface } from './validation';
import type { SceneSurface, SurfaceMesh, SurfacePick } from './types';

/** Original procedural demonstration asset, distributed under this project's MIT license.
 * No manufacturer's CAD, trademark or third-party mesh is used. Dimensions are
 * millimetres at 1:20 scale (a nominal 12 m coach), not a full-size vehicle.
 * The long axis is Y; world Z is up. The raised placement suits a tabletop demo.
 */
export const BUILTIN_BUS = {
  name: '内置大巴（1:20 演示）',
  bodyDimensionsMm: [125, 600, 170] as Vec3,
  position: [320, 0, 160] as Vec3,
} as const;

function busMesh(): SurfaceMesh {
  const mesh: SurfaceMesh = { positions: [], normals: [] };
  function triangle(a: Vec3, b: Vec3, c: Vec3, outward: Vec3) {
    const ab = b.map((n, i) => n - a[i]), ac = c.map((n, i) => n - a[i]);
    const cross = [ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0]];
    const flip = cross.reduce((sum, n, i) => sum + n * outward[i], 0) < 0;
    const length = Math.hypot(...cross), normal = cross.map(n => n === 0 ? 0 : n * (flip ? -1 : 1) / length);
    mesh.positions.push(...a, ...(flip ? c : b), ...(flip ? b : c));
    mesh.normals.push(...normal, ...normal, ...normal);
  }
  function quad(a: Vec3, b: Vec3, c: Vec3, d: Vec3, outward: Vec3) {
    triangle(a, b, c, outward); triangle(a, c, d, outward);
  }
  function side(x: number, y0: number, y1: number, z0: number, z1: number, sign: number) {
    quad([x, y0, z0], [x, y1, z0], [x, y1, z1], [x, y0, z1], [sign, 0, 0]);
  }
  function box(min: Vec3, max: Vec3) {
    for (const axis of [0, 1, 2]) for (const sign of [-1, 1]) {
      const u = (axis + 1) % 3, v = (axis + 2) % 3, normal: Vec3 = [0, 0, 0]; normal[axis] = sign;
      const points = [[0, 0], [1, 0], [1, 1], [0, 1]].map(([a, b]) => {
        const point: Vec3 = [0, 0, 0]; point[axis] = sign < 0 ? min[axis] : max[axis];
        point[u] = a ? max[u] : min[u]; point[v] = b ? max[v] : min[v]; return point;
      });
      quad(points[0], points[1], points[2], points[3], normal);
    }
  }

  // These first two triangles are the unobstructed right side work area. Keep
  // their order stable: builtinBusDemoPick uses an exact barycentric anchor.
  side(62.5, -300, 300, 32, 100, 1);
  side(-62.5, -300, 300, 32, 100, -1);
  for (const sign of [-1, 1]) {
    const x = sign * 62.5, recessed = sign * 60;
    side(x, -300, 300, 100, 106, sign);
    side(x, -300, 300, 146, 152, sign);
    const edges = [-300, -286, -196, -188, -98, -90, 0, 8, 98, 106, 196, 204, 286, 300];
    for (let i = 0; i < edges.length - 1; i++) {
      const a = edges[i], b = edges[i + 1], window = i % 2 === 1;
      side(window ? recessed : x, a, b, 106, 146, sign);
      if (window) {
        // Each window is inset into the shell, with actual reveal faces; no
        // transparent/decorative plane overlaps the selectable body surface.
        quad([x, a, 106], [x, b, 106], [recessed, b, 106], [recessed, a, 106], [0, 0, 1]);
        quad([x, a, 146], [x, b, 146], [recessed, b, 146], [recessed, a, 146], [0, 0, -1]);
        quad([x, a, 106], [recessed, a, 106], [recessed, a, 146], [x, a, 146], [0, 1, 0]);
        quad([x, b, 106], [recessed, b, 106], [recessed, b, 146], [x, b, 146], [0, -1, 0]);
      }
    }
    quad([x, -300, 152], [x, 300, 152], [sign * 50, 300, 164], [sign * 50, -300, 164], [sign, 0, 1]);
  }
  quad([-50, -300, 164], [50, -300, 164], [50, 300, 164], [-50, 300, 164], [0, 0, 1]);
  quad([-62.5, -300, 32], [62.5, -300, 32], [62.5, 300, 32], [-62.5, 300, 32], [0, 0, -1]);
  for (const sign of [-1, 1]) {
    const y = sign * 300;
    quad([-62.5, y, 32], [62.5, y, 32], [62.5, y, 100], [-62.5, y, 100], [0, sign, 0]);
    // Broad front/rear screen, inset and bounded by pillars.
    for (const [x0, x1] of [[-62.5, -54], [54, 62.5]]) quad([x0, y, 100], [x1, y, 100], [x1, y, 152], [x0, y, 152], [0, sign, 0]);
    const innerY = y - sign * 3;
    quad([-54, innerY, 100], [54, innerY, 100], [54, innerY, 152], [-54, innerY, 152], [0, sign, 0]);
    quad([-54, y, 100], [54, y, 100], [54, innerY, 100], [-54, innerY, 100], [0, 0, 1]);
    quad([-54, y, 152], [54, y, 152], [54, innerY, 152], [-54, innerY, 152], [0, 0, -1]);
    for (const x of [-54, 54]) quad([x, y, 100], [x, innerY, 100], [x, innerY, 152], [x, y, 152], [-Math.sign(x), 0, 0]);
    quad([-62.5, y, 152], [62.5, y, 152], [50, y, 164], [-50, y, 164], [0, sign, 0]);
    box([-58, y - 3, 34], [58, y + 3, 42]);
    for (const x of [-46, 34]) box([x, y - 4, 62], [x + 12, y + 4, 70]);
  }
  function wheel(x0: number, x1: number, y: number, radius: number) {
    const count = 24, z = 30;
    for (let i = 0; i < count; i++) {
      const a = i * 2 * Math.PI / count, b = (i + 1) * 2 * Math.PI / count;
      const p = (x: number, angle: number): Vec3 => [x, y + radius * Math.cos(angle), z + radius * Math.sin(angle)];
      quad(p(x0, a), p(x1, a), p(x1, b), p(x0, b), [0, Math.cos((a + b) / 2), Math.sin((a + b) / 2)]);
      triangle([x0, y, z], p(x0, a), p(x0, b), [-1, 0, 0]);
      triangle([x1, y, z], p(x1, a), p(x1, b), [1, 0, 0]);
    }
  }
  for (const y of [-205, 205]) for (const sign of [-1, 1]) {
    wheel(sign < 0 ? -70 : 54, sign < 0 ? -54 : 70, y, 30);
    wheel(sign < 0 ? -72 : 70, sign < 0 ? -70 : 72, y, 15);
  }
  // Roof ventilation housing and mirrors complete the coach silhouette.
  box([-34, 35, 164], [34, 105, 170]);
  for (const sign of [-1, 1]) {
    box([sign < 0 ? -73 : 61, -288, 125], [sign < 0 ? -61 : 73, -283, 129]);
    box([sign < 0 ? -77 : 73, -292, 116], [sign < 0 ? -73 : 77, -279, 138]);
  }
  return mesh;
}

export function createBuiltinBus(options: { id?: string; name?: string } = {}): SceneSurface {
  return validateSceneSurface({
    id: options.id ?? crypto.randomUUID(), name: options.name?.trim() || BUILTIN_BUS.name,
    revision: 0, visible: true,
    pose: { position: [...BUILTIN_BUS.position], orientation: [1, 0, 0, 0] },
    source: { name: 'builtin-coach-1-20.obj', format: 'obj', unit: 'mm' }, mesh: busMesh(),
  });
}

/** A stable demonstration point in the centre side panel (world 382.5,0,230). */
export function builtinBusDemoPick(surface: SceneSurface): SurfacePick {
  const anchor = { triangleIndex: 1, barycentric: [30 / 68, .5, .5 - 30 / 68] as Vec3 };
  return { ...anchor, ...evaluateSurfaceAnchor(surface, anchor), surfaceId: surface.id, surfaceRevision: surface.revision };
}
