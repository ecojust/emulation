import { normalizeQuaternion } from '../robot/kinematics';
import type { Pose, Quaternion } from '../robot/types';

/** Numeric entry is bounded; this is a target orientation edit, not an axis turn command. */
export const TARGET_ROLL_LIMIT_DEG = 3600;
const POSITION_DRIFT_MM = 1e-6;
const QUATERNION_TILT_DRIFT = 1e-8;

function checkedOrientation(pose: Pose): Quaternion {
  if (!pose || !Array.isArray(pose.position) || pose.position.length !== 3 || !Array.from(pose.position).every(Number.isFinite)
    || !Array.isArray(pose.orientation) || pose.orientation.length !== 4 || !Array.from(pose.orientation).every(Number.isFinite)
    || Math.abs(Math.hypot(...pose.orientation) - 1) > 1e-6) throw new Error('旋转目标点需要有效的位置和单位四元数。');
  return normalizeQuaternion(pose.orientation);
}

/** Right multiplication rotates about the target's own Z, preserving its position and tool direction. */
export function rotateTargetLocalZ(pose: Pose, angleDeg: number): Pose {
  const [w, x, y, z] = checkedOrientation(pose);
  if (!Number.isFinite(angleDeg) || Math.abs(angleDeg) > TARGET_ROLL_LIMIT_DEG) throw new Error(`局部 Z 旋转角须在 ±${TARGET_ROLL_LIMIT_DEG}° 内。`);
  const half = angleDeg * Math.PI / 360, c = Math.cos(half), s = Math.sin(half);
  return { position: [...pose.position], orientation: normalizeQuaternion([w * c - z * s, x * c + y * s, y * c - x * s, z * c + w * s]) };
}

/**
 * Reject translation/tilt from stale or incompatible gizmos. Remove only arithmetic
 * drift introduced by world↔Path transforms, then restore the exact saved position.
 * q and -q are the same physical rotation; neither changes the permitted direction.
 */
export function constrainTargetLocalZRotation(original: Pose, candidate: Pose): Pose {
  const [w, x, y, z] = checkedOrientation(original), [v, i, j, k] = checkedOrientation(candidate);
  if (Math.hypot(...candidate.position.map((value, axis) => value - original.position[axis])) > POSITION_DRIFT_MM) throw new Error('局部 Z 旋转不能改变目标点的位置。');
  // inverse(original) * candidate must have only scalar/Z components.
  const dx = w * i - x * v - y * k + z * j;
  const dy = w * j + x * k - y * v - z * i;
  if (Math.hypot(dx, dy) > QUATERNION_TILT_DRIFT) throw new Error('只能绕目标点的局部 Z 轴旋转，不能改变工具 Z 轴方向。');
  const dw = w * v + x * i + y * j + z * k, dz = w * k - x * j + y * i - z * v;
  return rotateTargetLocalZ(original, 2 * Math.atan2(dz, dw) * 180 / Math.PI);
}
