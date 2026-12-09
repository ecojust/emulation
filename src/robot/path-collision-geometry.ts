import { Box3, BufferAttribute, BufferGeometry, Matrix4, Vector3 } from 'three';
import { ExtendedTriangle } from 'three-mesh-bvh';
import { buildImportedCollisionMesh, CONTACT_EPSILON_MM, loadCollisionModel, type CollisionMesh, type MeshContact } from './collision-mesh';
import { linkTransforms } from './collision-geometry';
import { genericCollisionParts, genericCollisionTransforms, loadGenericCollisionModel } from './generic-collision-geometry';
import { quaternionToMatrix } from './kinematics';
import { isAbbCollisionModel, validatePathCollisionRequest, type PathCollisionRequest, type PathCollisionResult } from './path-collision-types';
import type { JointAngles, Mat4, Pose } from './types';

const DIRECTIONS = [[1, .3713906763541037, .7135814171270493], [-.519697, 1, .291731], [.213127, -.638273, 1]].map(v => new Vector3(...v).normalize());
const matrix = (value: Mat4) => new Matrix4().set(...value as Parameters<Matrix4['set']>);
const poseMatrix = (pose: Pose) => matrix(quaternionToMatrix(pose.orientation)).setPosition(...pose.position);
const noWorkLimit = () => {};
class WorkLimit extends Error {}

function rayBounds(bounds: Box3, origin: Vector3, direction: Vector3): boolean {
  let near = 0, far = Infinity;
  for (let axis = 0; axis < 3; axis++) {
    const d = direction.getComponent(axis), o = origin.getComponent(axis);
    if (Math.abs(d) < 1e-15) { if (o < bounds.min.getComponent(axis) - CONTACT_EPSILON_MM || o > bounds.max.getComponent(axis) + CONTACT_EPSILON_MM) return false; }
    else {
      const a = (bounds.min.getComponent(axis) - CONTACT_EPSILON_MM - o) / d, b = (bounds.max.getComponent(axis) + CONTACT_EPSILON_MM - o) / d;
      near = Math.max(near, Math.min(a, b)); far = Math.min(far, Math.max(a, b)); if (near > far) return false;
    }
  }
  return true;
}
function classifyPoint(mesh: CollisionMesh, origin: Vector3, work: () => void): MeshContact {
  if (!mesh.geometry.boundingBox!.clone().expandByScalar(CONTACT_EPSILON_MM).containsPoint(origin)) return 'clear';
  const edge1 = new Vector3(), edge2 = new Vector3(), normal = new Vector3(), p = new Vector3(), q = new Vector3(), displacement = new Vector3(), bounds = new Box3();
  let classification: boolean | undefined, confirmations = 0;
  for (const direction of DIRECTIONS) {
    let crossings = 0, ambiguous = false;
    mesh.bvh.shapecast({
      intersectsBounds: box => { work(); return rayBounds(box, origin, direction); },
      intersectsTriangle: triangle => {
        work(); bounds.makeEmpty().expandByPoint(triangle.a).expandByPoint(triangle.b).expandByPoint(triangle.c);
        if (!rayBounds(bounds, origin, direction)) return false;
        edge1.subVectors(triangle.b, triangle.a); edge2.subVectors(triangle.c, triangle.a); normal.crossVectors(edge1, edge2);
        const area = normal.length(), determinant = edge1.dot(p.crossVectors(direction, edge2));
        displacement.subVectors(origin, triangle.a);
        if (Math.abs(determinant) <= area * 1e-12) { ambiguous = Math.abs(normal.dot(displacement)) <= area * CONTACT_EPSILON_MM; return ambiguous; }
        const u = displacement.dot(p) / determinant;
        if (u < -1e-10 || u > 1 + 1e-10) return false;
        q.crossVectors(displacement, edge1); const v = direction.dot(q) / determinant;
        if (v < -1e-10 || u + v > 1 + 1e-10) return false;
        const distance = edge2.dot(q) / determinant;
        if (distance < -CONTACT_EPSILON_MM) return false;
        if (distance <= CONTACT_EPSILON_MM || u <= 1e-9 || v <= 1e-9 || 1 - u - v <= 1e-9) { ambiguous = true; return true; }
        crossings++; return false;
      },
    });
    if (ambiguous) continue;
    const inside = crossings % 2 !== 0;
    if (classification !== undefined && classification !== inside) return 'uncertain';
    classification = inside; confirmations++;
  }
  return confirmations < 2 ? 'uncertain' : classification ? 'hit' : 'clear';
}

/** Actual triangle contact plus both containment directions; never infer a solid from an open mesh. */
export function inspectMeshPair(a: CollisionMesh, aWorld: Matrix4, b: CollisionMesh, bWorld: Matrix4, work = noWorkLimit): MeshContact {
  work();
  const worldA = a.geometry.boundingBox!.clone().applyMatrix4(aWorld).expandByScalar(CONTACT_EPSILON_MM);
  const worldB = b.geometry.boundingBox!.clone().applyMatrix4(bWorld).expandByScalar(CONTACT_EPSILON_MM);
  if (!worldA.intersectsBox(worldB)) return 'clear';
  const bToA = aWorld.clone().invert().multiply(bWorld), aToB = bToA.clone().invert();
  const localB = b.geometry.boundingBox!.clone().applyMatrix4(bToA).expandByScalar(CONTACT_EPSILON_MM);
  const triA = new ExtendedTriangle(), triB = new ExtendedTriangle(), queryB = new Box3();
  const edge1 = new Vector3(), edge2 = new Vector3();
  const nondegenerate = (triangle: ExtendedTriangle) => edge1.subVectors(triangle.b, triangle.a).cross(edge2.subVectors(triangle.c, triangle.a)).length() > 1e-12;
  const hit = a.bvh.shapecast({
    intersectsBounds: bounds => { work(); return bounds.intersectsBox(localB); },
    intersectsTriangle: triangle => {
      work(); triA.copy(triangle); triA.needsUpdate = true;
      if (!nondegenerate(triA)) return false;
      queryB.makeEmpty().expandByPoint(triA.a).expandByPoint(triA.b).expandByPoint(triA.c).expandByScalar(CONTACT_EPSILON_MM).applyMatrix4(aToB).expandByScalar(CONTACT_EPSILON_MM);
      return b.bvh.shapecast({
        intersectsBounds: bounds => { work(); return bounds.intersectsBox(queryB); },
        intersectsTriangle: other => {
          work(); triB.copy(other); triB.a.applyMatrix4(bToA); triB.b.applyMatrix4(bToA); triB.c.applyMatrix4(bToA); triB.needsUpdate = true;
          return nondegenerate(triB) && triA.distanceToTriangle(triB) <= CONTACT_EPSILON_MM;
        },
      });
    },
  });
  if (hit) return 'hit';
  let uncertain = !a.closed || !b.closed;
  // A disconnected mesh can have one component inside and another outside.
  // Each connected component has constant parity after surface contact is excluded.
  for (const [subject, container, transform] of [[a, b, aToB], [b, a, bToA]] as const) {
    if (!container.closed) continue;
    for (const point of subject.componentPoints) {
      work(); const contact = classifyPoint(container, point.clone().applyMatrix4(transform), work);
      if (contact === 'hit') return 'hit';
      if (contact === 'uncertain') uncertain = true;
    }
  }
  return uncertain ? 'uncertain' : 'clear';
}

export interface PathCollisionRobot {
  meshes: readonly CollisionMesh[];
  transforms: (joints: JointAngles, basePose: Pose) => Mat4[];
}
export interface PathCollisionOptions {
  loadRobot?: (modelId: string) => Promise<PathCollisionRobot>;
  cancelled?: () => boolean;
  maximumWork?: number;
  /** Persistent workers reuse immutable imported geometry across sample batches. */
  cache?: Map<string, { positions: readonly number[]; mesh: CollisionMesh }>;
}
async function loadRobot(modelId: string): Promise<PathCollisionRobot> {
  if (isAbbCollisionModel(modelId)) {
    const model = await loadCollisionModel(modelId);
    return { meshes: model.links, transforms: (joints, base) => linkTransforms(modelId, joints, base) };
  }
  const model = await loadGenericCollisionModel(modelId);
  return { meshes: model.meshes, transforms: (joints, base) => genericCollisionTransforms(modelId, joints, base) };
}
/** Browser reference; resource exhaustion returns uncertainty rather than an incomplete clear result. */
export async function checkPathCollisionReference(request: PathCollisionRequest, options: PathCollisionOptions = {}): Promise<PathCollisionResult> {
  validatePathCollisionRequest(request);
  const clear: PathCollisionResult = { status: 'clear', sampleIndex: null, surfaceId: null, linkIndex: null, checkedSamples: request.samples.length };
  const cancelled = () => { if (options.cancelled?.()) throw new DOMException('模型碰撞检测已取消。', 'AbortError'); };
  cancelled(); if (!request.surfaces.length) {
    if (options.cache) { for (const entry of options.cache.values()) entry.mesh.geometry.dispose(); options.cache.clear(); }
    return clear;
  }
  let units = 0;
  const deadline = performance.now() + 55_000;
  const work = () => { if (++units % 256 === 0) cancelled(); if (units > (options.maximumWork ?? 2_000_000) || performance.now() > deadline) throw new WorkLimit('模型碰撞检测超出计算预算，未确认后续姿态。'); };
  const cache = options.cache ?? new Map<string, { positions: readonly number[]; mesh: CollisionMesh }>();
  let sampleIndex: number | null = null, surfaceId: string | null = null, linkIndex: number | null = null;
  try {
    for (const [id, entry] of cache) if (!request.surfaces.some(surface => surface.id === id)) { entry.mesh.geometry.dispose(); cache.delete(id); }
    const robot = await (options.loadRobot ?? loadRobot)(request.modelId); cancelled();
    const expectedLinks = isAbbCollisionModel(request.modelId) ? 7 : genericCollisionParts(request.modelId).length;
    if (robot.meshes.length !== expectedLinks) throw new Error('机器人碰撞网格与型号不匹配。');
    const surfaces = request.surfaces.map(surface => {
      let entry = cache.get(surface.id);
      if (!entry || entry.positions.length !== surface.positions.length || entry.positions.some((value, i) => value !== surface.positions[i])) {
        entry?.mesh.geometry.dispose(); cache.delete(surface.id);
        const geometry = new BufferGeometry().setAttribute('position', new BufferAttribute(new Float64Array(surface.positions), 3));
        try { entry = { positions: [...surface.positions], mesh: buildImportedCollisionMesh(geometry) }; } finally { geometry.dispose(); }
        cache.set(surface.id, entry);
      }
      return { id: surface.id, mesh: entry.mesh, world: poseMatrix(surface.pose) };
    });
    for (const [index, joints] of request.samples.entries()) {
      sampleIndex = index; cancelled(); const transforms = robot.transforms(joints, request.basePose);
      if (transforms.length !== robot.meshes.length) throw new Error('机器人碰撞网格缺少完整坐标变换。');
      for (const surface of surfaces) for (const [link, mesh] of robot.meshes.entries()) {
        surfaceId = surface.id; linkIndex = link;
        const contact = inspectMeshPair(mesh, matrix(transforms[link]), surface.mesh, surface.world, work);
        if (contact !== 'clear') return { status: contact === 'hit' ? 'collision' : 'uncertain', sampleIndex, surfaceId, linkIndex, checkedSamples: index,
          ...(contact === 'uncertain' ? { message: '网格未封闭或内部判定有歧义，无法确认该姿态无碰撞。' } : {}) };
      }
    }
    return clear;
  } catch (error) {
    if (error instanceof WorkLimit) return { status: 'uncertain', sampleIndex, surfaceId, linkIndex, checkedSamples: sampleIndex ?? 0, message: error.message };
    throw error;
  } finally { if (!options.cache) for (const entry of cache.values()) entry.mesh.geometry.dispose(); }
}
