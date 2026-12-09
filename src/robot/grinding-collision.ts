import { BufferAttribute, BufferGeometry } from 'three';
import { buildImportedCollisionMesh, inspectMeshZone, type CollisionMesh } from './collision-mesh';
import type { LinkBoundingBox } from './collision-geometry';
import type { Mat4, Vec3 } from './types';

export interface GrindingCollisionMesh {
  id: string;
  /** Nonindexed world-space XYZ triangles, in mm. No triangle-count cap. */
  positions: number[];
}
export function validateGrindingCollisionMeshes(value: unknown): asserts value is GrindingCollisionMesh[] {
  if (!Array.isArray(value)) throw new Error('碰撞模型列表无效。');
  const ids = new Set<string>();
  for (const mesh of value) {
    if (!mesh || typeof mesh.id !== 'string' || !mesh.id.trim() || new TextEncoder().encode(mesh.id).length > 128 || ids.has(mesh.id)) throw new Error('碰撞模型标识无效或重复。');
    ids.add(mesh.id);
    if (!Array.isArray(mesh.positions) || !mesh.positions.length || mesh.positions.length % 9 !== 0) throw new Error('碰撞模型必须包含完整三角面。');
    for (let i = 0; i < mesh.positions.length; i += 9) {
      const p = mesh.positions.slice(i, i + 9) as number[];
      if (p.some(v => typeof v !== 'number' || !Number.isFinite(v) || Math.abs(v) > 1e6) || p.length !== 9 || Array.from(p).some(v => v === undefined)) throw new Error('碰撞模型包含无效世界坐标。');
      const a = [p[3]-p[0], p[4]-p[1], p[5]-p[2]], b = [p[6]-p[0], p[7]-p[1], p[8]-p[2]];
      if (Math.hypot(a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]) <= 1e-12) throw new Error('碰撞模型包含退化三角面。');
    }
  }
}
export class PreparedGrindingCollision {
  private readonly meshes: CollisionMesh[] = [];
  private readonly ids: string[] = [];
  constructor(meshes: GrindingCollisionMesh[], private readonly cancel: () => boolean = () => false) {
    validateGrindingCollisionMeshes(meshes);
    try {
      for (const mesh of meshes) {
        this.check();
        const geometry = new BufferGeometry();
        // Retain world-space f64 coordinates; never quantize imported geometry.
        geometry.setAttribute('position', new BufferAttribute(new Float64Array(mesh.positions), 3));
        try { this.meshes.push(buildImportedCollisionMesh(geometry)); this.ids.push(mesh.id); } finally { geometry.dispose(); }
      }
      this.check();
    } catch (error) { this.dispose(); throw error; }
  }
  private check() { if (this.cancel()) throw new Error('干涉检查已取消。'); }
  clear(boxes: readonly LinkBoundingBox[], padding: number): boolean {
    return this.firstCollision(boxes, padding) === null;
  }
  /** First blocking pair, preserving the kernel's contact/unknown distinction. */
  firstCollision(boxes: readonly LinkBoundingBox[], padding: number): { objectId: string; bodyIndex: number; reason: 'hit' | 'uncertain' } | null {
    if (!Number.isFinite(padding) || padding < 0) throw new Error('碰撞检查间距无效。');
    for (const [bodyIndex, box] of boxes.entries()) {
      const dot = (a: Vec3, b: Vec3) => a.reduce((sum,v,i) => sum+v*b[i],0);
      // Express world triangles in the queried OBB's coordinates, where it is
      // axis aligned. The existing BVH kernel then checks contact and interiors.
      const [a,b,c] = box.axes;
      const worldToBox: Mat4 = [...a,-dot(a,box.centerMm),...b,-dot(b,box.centerMm),...c,-dot(c,box.centerMm),0,0,0,1];
      const zone = {enabled:true,centerMm:[0,0,0] as Vec3,sizeMm:box.halfSizeMm.map(v => 2*(v+padding)) as Vec3};
      for (const [meshIndex, mesh] of this.meshes.entries()) {
        this.check();
        const reason = inspectMeshZone(mesh,worldToBox,zone,this.cancel);
        if (reason !== 'clear') return { objectId: this.ids[meshIndex], bodyIndex, reason };
      }
    }
    this.check();
    return null;
  }
  dispose() { for (const mesh of this.meshes) mesh.geometry.dispose(); this.meshes.length = 0; this.ids.length = 0; }
}
