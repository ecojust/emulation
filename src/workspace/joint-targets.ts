import { serializeAbbJoints } from '../robot/abb-rapid-values';
import type { JointAngles } from '../robot/types';
import { getProgramProfile, type ProgramBrand } from './program-templates';

export interface JointTargetPoint {
  readonly pointName: string;
  readonly joints: JointAngles;
}
export interface JointTargetExport {
  readonly brand: ProgramBrand;
  readonly formatLabel: string;
  readonly text: string;
  readonly notice: string;
  readonly points: readonly JointTargetPoint[];
}

const MAX_POINTS = 4096;
const numberText = (value: number) => String(Number(value.toFixed(6)));

/** Format a verified snapshot; callers must resolve ABB RAPID values or verify generic cached joints first. */
export function formatJointTargets(modelId: string, input: readonly JointTargetPoint[]): JointTargetExport {
  const { brand, modelName } = getProgramProfile(modelId);
  if (!Array.isArray(input) || !input.length || input.length > MAX_POINTS) throw new Error(`Joint Target 需要 1 至 ${MAX_POINTS} 个已求解路径点。`);
  const identifiers = new Set<number>();
  const points = Object.freeze(Array.from(input).map(point => {
    const ordinal = typeof point?.pointName === 'string' && /^P\d{3,5}$/.test(point.pointName) ? Number(point.pointName.slice(1)) : 0;
    if (!Number.isSafeInteger(ordinal) || ordinal < 1 || ordinal > 99999 || point.pointName !== `P${String(ordinal).padStart(3, '0')}`) throw new Error('Joint Target 点名称需要 P001 至 P99999 范围内的稳定编号。');
    if (identifiers.has(ordinal)) throw new Error(`Joint Target 点编号重复：${point.pointName}。`);
    identifiers.add(ordinal);
    if (!Array.isArray(point.joints) || point.joints.length !== 6 || Array.from(point.joints).some(angle => typeof angle !== 'number' || !Number.isFinite(angle))) throw new Error(`${point.pointName} 缺少有效的六轴关节角，请重新求解此 Path。`);
    const joints = [...point.joints] as JointAngles;
    Object.freeze(joints);
    return Object.freeze({ pointName: point.pointName, joints });
  }));
  if (brand === 'ABB') return Object.freeze({
    brand, points, formatLabel: 'ABB RAPID · jointtarget',
    text: `! Robot model: ${modelName} (${modelId})\n` + points.map(point => `CONST jointtarget J_${point.pointName} := [${serializeAbbJoints(point.joints).literal},[9E9,9E9,9E9,9E9,9E9,9E9]];`).join('\n'),
    notice: `按 ${modelName} 的标称几何、Path 的 RAPID 目标数值及当前工具／参考坐标重新求解，保留原 robconf。请与 RobotStudio 的完整型号及臂展核对。六轴角度单位为度，未配置外轴。这里只生成 jointtarget 数据；未执行 MoveAbsJ 路径或控制器验收。`,
  });
  if (brand === 'FANUC') return Object.freeze({
    brand, points, formatLabel: 'FANUC LS · 关节位置记录',
    text: '/POS\n' + points.map(point => `P[${Number(point.pointName.slice(1))}]{\n   GP1:\n    UF : {{UF}}, UT : {{UT}},\n    ${point.joints.slice(0, 3).map((angle, index) => `J${index + 1}=${numberText(angle)} deg`).join(', ')},\n    ${point.joints.slice(3).map((angle, index) => `J${index + 4}=${numberText(angle)} deg`).join(', ')}\n};`).join('\n'),
    notice: '当前显示仿真模型的六轴角度。UF／UT、控制器关节零位及耦合映射仍待配置；这是位置区片段，不能直接作为完整控制器程序。',
  });
  return Object.freeze({
    brand, points, formatLabel: 'Yaskawa · 仿真关节角 JSON',
    text: JSON.stringify({ format: 'emulation-joint-targets', version: 1, modelId, units: 'deg', axisConvention: 'simulation-model',
      axisOrder: ['J1', 'J2', 'J3', 'J4', 'J5', 'J6'], controllerReady: false,
      points: points.map(point => ({ name: point.pointName, joints: point.joints.map(angle => Number(numberText(angle))) })),
    }, null, 2),
    notice: '当前显示仿真模型的六轴角度 JSON。Yaskawa 控制器关节目标需要已标定的脉冲比例和轴映射；这里未生成 PULSE 数据，也不是可导入控制器的 JBI 文件。',
  });
}
