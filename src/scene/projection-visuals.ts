import * as THREE from 'three';
import type { Pose } from '../robot/types';

/** Rectangle and projected target poses in world millimetres; local +Z is the projection normal. */
export interface SceneSurfaceProjection {
  pose: Pose;
  widthMm: number;
  heightMm: number;
  uSpacingMm?: number;
  vSpacingMm?: number;
  points?: readonly Pose[];
}

export interface SurfaceProjectionVisual {
  root: THREE.Group;
  plane: THREE.Group;
  fill: THREE.Mesh<THREE.PlaneGeometry, THREE.MeshBasicMaterial>;
  grid: THREE.LineSegments<THREE.BufferGeometry, THREE.LineBasicMaterial>;
  frames: THREE.LineSegments<THREE.BufferGeometry, THREE.LineBasicMaterial>;
  source: SceneSurfaceProjection | null;
}

const MM = .001;
const AXIS_COLORS = [0xe35454, 0x35a77d, 0x557bd1];

/** One bounded draw call for all RGB coordinate frames, including every target orientation. */
export function poseAxesGeometry(poses: readonly Pose[], lengthMm = 12): THREE.BufferGeometry {
  const positions: number[] = [], colors: number[] = [];
  for (const pose of poses) {
    const origin = new THREE.Vector3(...pose.position).multiplyScalar(MM);
    const [w, x, y, z] = pose.orientation;
    const rotation = new THREE.Quaternion(x, y, z, w).normalize();
    for (let axis = 0; axis < 3; axis++) {
      const direction = new THREE.Vector3().setComponent(axis, lengthMm * MM).applyQuaternion(rotation);
      positions.push(...origin.toArray(), ...origin.clone().add(direction).toArray());
      const color = new THREE.Color(AXIS_COLORS[axis]);
      colors.push(color.r, color.g, color.b, color.r, color.g, color.b);
    }
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geometry.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
  return geometry;
}

/** Include the short boundary interval while bounding previews for invalid density input. */
function gridCoordinates(size: number, spacing: number): number[] {
  if (!Number.isFinite(spacing) || spacing <= 0 || size / spacing > 256) return [-size / 2, size / 2];
  const values = [-size / 2];
  for (let n = 1; n * spacing < size - 1e-8; n++) values.push(-size / 2 + n * spacing);
  values.push(size / 2);
  return values;
}

export function createSurfaceProjectionVisual(): SurfaceProjectionVisual {
  const root = new THREE.Group(), plane = new THREE.Group();
  root.name = 'Surface projection rectangle';
  const fill = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({
    color: 0x36b49b, transparent: true, opacity: .16, side: THREE.DoubleSide,
    depthWrite: false, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1,
  }));
  const grid = new THREE.LineSegments(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({
    color: 0x31a98e, transparent: true, opacity: .9, depthWrite: false,
  }));
  const frames = new THREE.LineSegments(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({
    vertexColors: true, depthTest: false, depthWrite: false,
  }));
  fill.renderOrder = 6; grid.renderOrder = 7; frames.renderOrder = 9;
  plane.add(fill, grid); root.add(plane, frames); root.visible = false;
  return { root, plane, fill, grid, frames, source: null };
}

export function updateSurfaceProjectionVisual(visual: SurfaceProjectionVisual, projection?: SceneSurfaceProjection | null): void {
  visual.source = projection ?? null;
  visual.root.visible = Boolean(projection && projection.widthMm > 0 && Number.isFinite(projection.widthMm)
    && projection.heightMm > 0 && Number.isFinite(projection.heightMm));
  if (!visual.root.visible || !projection) return;
  visual.plane.position.fromArray(projection.pose.position).multiplyScalar(MM);
  const [w, x, y, z] = projection.pose.orientation;
  visual.plane.quaternion.set(x, y, z, w).normalize();
  visual.fill.scale.set(projection.widthMm * MM, projection.heightMm * MM, 1);
  const positions: number[] = [];
  for (const u of gridCoordinates(projection.widthMm, projection.uSpacingMm ?? projection.widthMm / 4)) {
    positions.push(u * MM, -projection.heightMm * MM / 2, 0, u * MM, projection.heightMm * MM / 2, 0);
  }
  for (const v of gridCoordinates(projection.heightMm, projection.vSpacingMm ?? projection.heightMm / 4)) {
    positions.push(-projection.widthMm * MM / 2, v * MM, 0, projection.widthMm * MM / 2, v * MM, 0);
  }
  visual.grid.geometry.dispose();
  visual.grid.geometry = new THREE.BufferGeometry();
  visual.grid.geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  visual.frames.geometry.dispose();
  const axisLengthMm = Math.min(20, Math.max(4, Math.min(projection.uSpacingMm ?? 40, projection.vSpacingMm ?? 40) * .4));
  visual.frames.geometry = poseAxesGeometry(projection.points ?? [], axisLengthMm);
}
