import type { Pose } from '../robot/types';
import type { ProgramBrand } from '../workspace/program-templates';
import { SOURCE_TARGET_LIMIT, type SourceTargetExtraction, type SourceTargetSelection } from './target-extraction-types';

export interface SourceTargetRequest { readonly brand: ProgramBrand; readonly selection: SourceTargetSelection }
export interface SourceTargetMessage extends SourceTargetRequest { readonly requestId: string }
export interface SourceTargetReply { readonly requestId: string; readonly result?: SourceTargetExtraction; readonly error?: string }
const record = (v: unknown): v is Record<string, unknown> => v !== null && typeof v === 'object' && !Array.isArray(v);
const text = (v: unknown, limit = 1024): v is string => typeof v === 'string' && v.length > 0 && v.length <= limit;
const tuple = (v: unknown, size: number): v is number[] => Array.isArray(v) && v.length === size && Array.from(v).every(n => typeof n === 'number' && Number.isFinite(n));
const pose = (v: unknown): v is Pose => record(v) && tuple(v.position, 3) && v.position.every(n => Math.abs(n) <= 1e6)
  && tuple(v.orientation, 4) && Math.abs(Math.hypot(...v.orientation) - 1) < 1e-6;
const transform = (v: unknown) => record(v) && text(v.name, 256) && (v.pose === null || pose(v.pose));

export function snapshotSourceTargetRequest(value: unknown): SourceTargetRequest {
  if (!record(value) || !['ABB', 'FANUC', 'Yaskawa'].includes(value.brand as string) || !record(value.selection)) throw new Error('目标点提取请求无效。');
  const selection = value.selection;
  if (typeof selection.source !== 'string' || !selection.source.trim() || selection.source.length > 1_048_576 || new TextEncoder().encode(selection.source).length > 1_048_576
    || !Number.isSafeInteger(selection.from) || !Number.isSafeInteger(selection.to) || (selection.from as number) < 0 || (selection.to as number) <= (selection.from as number) || (selection.to as number) > selection.source.length
    || typeof selection.defaultSpeedMmPerSecond !== 'number' || !Number.isFinite(selection.defaultSpeedMmPerSecond) || selection.defaultSpeedMmPerSecond < 1 || selection.defaultSpeedMmPerSecond > 2000) throw new Error('请选中完整的目标定义或运动指令，源码最多1 MiB，速度须在1至2000 mm/s内。');
  return { brand: value.brand as ProgramBrand, selection: { source: selection.source, from: selection.from as number, to: selection.to as number, defaultSpeedMmPerSecond: selection.defaultSpeedMmPerSecond } };
}

/** Validate worker data before any model lookup, frame operation or scene mutation. */
export function validateSourceTargetExtraction(value: unknown, request: SourceTargetRequest): SourceTargetExtraction {
  if (!record(value) || value.brand !== request.brand || !Array.isArray(value.targets) || !value.targets.length || value.targets.length > SOURCE_TARGET_LIMIT
    || typeof value.requiresJointMapping !== 'boolean' || !Array.isArray(value.notices) || value.notices.length > 32 || Array.from(value.notices).some(v => !text(v, 2048))) throw new Error('目标提取结果无效或超出256点限制。');
  let previousEnd = request.selection.from;
  for (const target of value.targets) {
    if (!record(target) || !text(target.name, 256) || !Number.isSafeInteger(target.from) || !Number.isSafeInteger(target.to) || (target.from as number) < request.selection.from || (target.to as number) <= (target.from as number) || (target.to as number) > request.selection.to
      || (target.pose === null) === (target.joints === null) || target.pose !== null && !pose(target.pose) || target.joints !== null && (!tuple(target.joints, 6) || target.joints.some(n => Math.abs(n) > 1e6))
      || (target.from as number) < previousEnd || request.brand === 'ABB' && target.pose !== null && target.configuration === null
      || target.configuration !== null && (request.brand !== 'ABB' || !tuple(target.configuration, 4) || !target.configuration.every(Number.isSafeInteger) || target.configuration[3] < 0 || target.configuration[3] > 7)
      || !transform(target.reference) || !transform(target.tool) || typeof target.speedMmPerSecond !== 'number' || !Number.isFinite(target.speedMmPerSecond) || target.speedMmPerSecond < 1 || target.speedMmPerSecond > 2000) throw new Error('目标提取返回了无效的位置、关节、配置或源码范围。');
    previousEnd = target.to as number;
  }
  return structuredClone(value) as unknown as SourceTargetExtraction;
}
