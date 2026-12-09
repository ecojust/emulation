import { matrixToQuaternion } from '../robot/kinematics';
import type { Pose, Vec3 } from '../robot/types';
export const add = (a: Vec3, b: Vec3): Vec3 => a.map((v, i) => v + b[i]) as Vec3;
export const sub = (a: Vec3, b: Vec3): Vec3 => a.map((v, i) => v - b[i]) as Vec3;
export const scale = (a: Vec3, s: number): Vec3 => a.map(v => v * s) as Vec3;
export const dot = (a: Vec3, b: Vec3) => a.reduce((v, n, i) => v + n * b[i], 0);
export const cross = (a: Vec3, b: Vec3): Vec3 => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
export const norm = (a: Vec3) => Math.hypot(...a);
export function unit(a: Vec3): Vec3 { const length = norm(a); if (!Number.isFinite(length) || length < 1e-10) throw new Error('表面方向退化。'); return scale(a, 1 / length); }
export const angle = (a: Vec3, b: Vec3) => Math.acos(Math.max(-1, Math.min(1, dot(a, b)))) * 180 / Math.PI;
export const vertex = (values: number[], triangle: number, corner: number): Vec3 => values.slice(triangle * 9 + corner * 3, triangle * 9 + corner * 3 + 3) as Vec3;
export function tangentFrame(normal: Vec3, preferred: Vec3 = [1, 0, 0]) {
  const z = unit(normal); let x = sub(preferred, scale(z, dot(preferred, z)));
  if (norm(x) < 1e-8) x = sub([0, 1, 0], scale(z, z[1]));
  x = unit(x); const y = unit(cross(z, x)); return { x, y, z };
}
export function framePose(position: Vec3, normal: Vec3, preferred?: Vec3): Pose {
  if (preferred && norm(sub(preferred, scale(unit(normal), dot(preferred, unit(normal))))) < 1e-10) throw new Error('法向与平面横向重合，无法保持连续姿态。');
  const { x, y, z } = tangentFrame(normal, preferred);
  return { position: [...position], orientation: matrixToQuaternion([x[0],y[0],z[0],0,x[1],y[1],z[1],0,x[2],y[2],z[2],0,0,0,0,1]) };
}
/** Shared convention for the rectangle preview: +Z is the picked outward normal. */
export function projectionPlanePose(position: Vec3, normal: Vec3, offsetMm: number): Pose {
  return framePose(add(position, scale(unit(normal), offsetMm)), normal);
}
export function projectionSteps(length: number, spacing: number): number[] {
  const count = Math.max(1, Math.ceil(length / spacing - 1e-10));
  if (!Number.isFinite(count) || count > 255 || count < 1) throw new Error('矩形网格超过256点，请增大间距或缩小平面。');
  return Array.from({ length: count + 1 }, (_, index) => index === count ? length : Math.min(index * spacing, length));
}
