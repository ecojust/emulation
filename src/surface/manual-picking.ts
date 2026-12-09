import { Quaternion as ThreeQuaternion, Vector3 } from 'three';
import type { Pose, Quaternion, Vec3 } from '../robot/types';
import { surfacePickPose } from './pose';
import { SURFACE_LIMITS, type SceneSurface, type SurfacePick } from './types';
import { validateSurfacePickReference } from './validation';

/** World-space normal of one original triangle, with its winding preserved. */
export function manualSurfaceNormal(surface: SceneSurface, triangleIndex: number): Vec3 {
  if (!Number.isSafeInteger(triangleIndex) || triangleIndex < 0 || triangleIndex >= surface.mesh.positions.length / 9) {
    throw new Error('点击的三角面不存在，请重新点选。');
  }
  const offset = triangleIndex * 9;
  const a = new Vector3().fromArray(surface.mesh.positions, offset);
  const b = new Vector3().fromArray(surface.mesh.positions, offset + 3).sub(a);
  const c = new Vector3().fromArray(surface.mesh.positions, offset + 6).sub(a);
  const normal = b.cross(c);
  const doubleArea = normal.length();
  if (!Number.isFinite(doubleArea) || doubleArea <= SURFACE_LIMITS.minimumDoubleAreaMm2) {
    throw new Error('点击的三角面法向量无效，请重新点选。');
  }
  const [w, x, y, z] = surface.pose.orientation;
  normal.divideScalar(doubleArea).applyQuaternion(new ThreeQuaternion(x, y, z, w)).normalize();
  return normal.toArray() as Vec3;
}

/** A manually added target follows the clicked triangle, independent of shading normals. */
export function manualSurfacePickPose(surface: SceneSurface, pick: SurfacePick, previous?: Quaternion): Pose {
  if (!surface.visible || pick.surfaceId !== surface.id || pick.surfaceRevision !== surface.revision) {
    throw new Error('模型已改变或隐藏，请重新点选。');
  }
  // Keep SurfacePick's interpolated normal unchanged: UV regions and projection
  // paths still use that normal, and its anchor must remain independently valid.
  validateSurfacePickReference(pick, surface);
  return surfacePickPose({ ...pick, normal: manualSurfaceNormal(surface, pick.triangleIndex) }, previous);
}
