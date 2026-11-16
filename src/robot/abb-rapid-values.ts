import { normalizeOrientation } from './rapid';
import type { JointAngles, Pose, Quaternion, Vec3 } from './types';

/** Keep emitted RAPID decimals and their controller-side num interpretation together. */
export function formatAbbNumber(value: number, digits: number): string {
  if (!Number.isFinite(value)) throw new Error('RAPID 数据包含非有限数值。');
  return String(Number(value.toFixed(digits)));
}

function checkedTuple(value: unknown, length: number, label: string): number[] {
  if (!Array.isArray(value) || value.length !== length
    || Array.from(value).some(item => typeof item !== 'number' || !Number.isFinite(item))) {
    throw new Error(`${label}需要 ${length} 个有限数值。`);
  }
  return Array.from(value);
}

function controllerNumbers(tokens: readonly string[]): number[] {
  const values = tokens.map(token => Math.fround(Number(token)));
  if (values.some(value => !Number.isFinite(value))) throw new Error('RAPID 数值超出控制器 num 的有限范围。');
  return values;
}

/** Targets use XYZ3; tool/frame pose literals use XYZ6. All orientations use q9. */
export function serializeAbbPose(pose: Pose, positionDigits: 3 | 6): { literal: string; controllerPose: Pose } {
  const position = checkedTuple(pose?.position, 3, 'RAPID 位置').map(value => formatAbbNumber(value, positionDigits));
  const orientation = normalizeOrientation(checkedTuple(pose?.orientation, 4, 'RAPID 四元数') as Quaternion)
    .map(value => formatAbbNumber(value, 9));
  return {
    literal: `[[${position.join(',')}],[${orientation.join(',')}]]`,
    controllerPose: {
      position: controllerNumbers(position) as Vec3,
      // Normalize only for geometric operations; the literal retains the emitted q9 tokens.
      orientation: normalizeOrientation(controllerNumbers(orientation) as Quaternion),
    },
  };
}

/** Joint data retains full turns and is interpreted after the six-decimal export step. */
export function serializeAbbJoints(joints: JointAngles): { literal: string; controllerJoints: JointAngles } {
  const tokens = checkedTuple(joints, 6, 'RAPID 关节角').map(value => formatAbbNumber(value, 6));
  return { literal: `[${tokens.join(',')}]`, controllerJoints: controllerNumbers(tokens) as JointAngles };
}
