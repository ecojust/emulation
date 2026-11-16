import { eulerZYXToQuaternion } from '../robot/rapid';
import type { JointAngles, Vec3 } from '../robot/types';
import { identityPose } from '../workspace/frame-graph';
import { parseFanucLs, type FanucPosition, type FanucStatement } from './languages/fanuc-parser';
import { analyzeInform } from './languages/inform-parser';
import { isGeneratedProgramTemplate } from './template-analysis';
import { SOURCE_TARGET_LIMIT, type ExtractedSourceTarget, type SourceTargetExtraction, type SourceTargetSelection } from './target-extraction-types';
import type { SourceDiagnostic } from './types';

const NUMBER = '[+-]?(?:\\d+(?:\\.\\d*)?|\\.\\d+)(?:[Ee][+-]?\\d+)?';
interface Range { from: number; to: number }
interface SourceLine extends Range { text: string }

function checkedSelection(input: SourceTargetSelection): SourceTargetSelection {
  if (!input || typeof input.source !== 'string' || input.source.length > 1_048_576 || new TextEncoder().encode(input.source).length > 1_048_576) throw new Error('提取目标点的源文件不能超过 1 MiB。');
  if (!Number.isSafeInteger(input.from) || !Number.isSafeInteger(input.to) || input.from < 0 || input.to > input.source.length || input.to <= input.from || !input.source.slice(input.from, input.to).trim()) throw new Error('请先选择完整的运动指令或目标点定义。');
  checkedSpeed(input.defaultSpeedMmPerSecond);
  return input;
}
function checkedSpeed(value: number): number {
  if (!Number.isFinite(value) || value < 1 || value > 2000) throw new Error('提取后的 Path 速度须在 1 至 2000 mm/s 内；百分比速度不能直接作为线速度。');
  return value;
}
const overlaps = (selection: Range, item: Range) => selection.from < item.to && selection.to > item.from;
function containsComplete(selection: Range, item: Range, label: string): boolean {
  if (!overlaps(selection, item)) return false;
  if (selection.from > item.from || selection.to < item.to) throw new Error(`请完整选择 ${label}，不要截断目标定义或运动指令。`);
  return true;
}
function endSemicolon(source: string, end: number): number {
  const tail = /^\s*;/.exec(source.slice(end));
  if (!tail) throw new Error('目标或运动指令缺少完整的结束分号。');
  return end + tail[0].length;
}
function ensureAnalysis(diagnostics: readonly SourceDiagnostic[]): void {
  const error = diagnostics.find(item => item.severity === 'error');
  if (error) throw new Error(`源程序存在语法错误，无法可靠提取目标点：${error.message}`);
}
function bounded<T>(items: readonly T[]): readonly T[] {
  if (!items.length) throw new Error('选区中没有可提取的静态目标点；请选择运动指令或完整的位置定义。');
  if (items.length > SOURCE_TARGET_LIMIT) throw new Error(`一次最多提取 ${SOURCE_TARGET_LIMIT} 个目标点，请缩小选区。`);
  return items;
}
function linesOf(source: string): SourceLine[] {
  const lines: SourceLine[] = [];
  let offset = 0;
  for (const raw of source.split(/\r\n|\n|\r/)) {
    const start = raw.search(/\S/), text = raw.trim();
    if (start >= 0) lines.push({ text, from: offset + start, to: offset + raw.trimEnd().length });
    offset += raw.length + (source.slice(offset + raw.length, offset + raw.length + 2) === '\r\n' ? 2 : 1);
  }
  return lines;
}
function frameValue(source: string, position: FanucPosition, field: 'UF' | 'UT'): string {
  const group = position.groups[0];
  const value = new RegExp(`\\b${field}\\s*:\\s*(\\{\\{${field}\\}\\}|\\d+|F)`, 'i').exec(source.slice(group.from, group.to))?.[1];
  if (!value) throw new Error(`P[${position.index}] 缺少可识别的 ${field}，请先配置或明确映射该坐标／工具。`);
  return value.toUpperCase();
}
function fanucPositionTarget(source: string, position: FanucPosition, span: Range, speed: number): ExtractedSourceTarget {
  const name = `P[${position.index}]`;
  if (position.groups.length !== 1 || position.groups[0].number !== 1) throw new Error(`${name} 含多个运动组或不是 GP1，当前不能映射到单台六轴机器人。`);
  const { axes, representation } = position.groups[0];
  const names = representation === 'joint' ? ['J1', 'J2', 'J3', 'J4', 'J5', 'J6'] : ['X', 'Y', 'Z', 'W', 'P', 'R'];
  if (Object.keys(axes).length !== 6 || names.some(axis => !Object.hasOwn(axes, axis))) throw new Error(`${name} 必须恰好包含六个机器人关节或六个笛卡尔分量；外轴暂不支持。`);
  const values = names.map((axis, index) => {
    const field = axes[axis];
    if (field.value === null || !Number.isFinite(field.value) || field.unit !== (representation === 'joint' || index >= 3 ? 'deg' : 'mm')) throw new Error(`${name} 的 ${axis} 未初始化或单位不正确。`);
    return field.value;
  });
  return {
    name, ...span, speedMmPerSecond: checkedSpeed(speed), configuration: null,
    joints: representation === 'joint' ? values as JointAngles : null,
    pose: representation === 'joint' ? null : { position: values.slice(0, 3) as Vec3, orientation: eulerZYXToQuaternion([values[5], values[4], values[3]]) },
    reference: representation === 'joint' ? { name: '机器人基座（关节目标）', pose: identityPose() } : { name: `UF ${frameValue(source, position, 'UF')}`, pose: null },
    tool: { name: `UT ${frameValue(source, position, 'UT')}`, pose: null },
  };
}
function fanucMotion(statement: FanucStatement, input: SourceTargetSelection): { index: number; speed: number; jointMove: boolean } {
  const tokens = statement.tokens;
  let at = 1;
  const take = (text: string) => { if (tokens[at++]?.upper !== text) throw new Error('仅支持直接引用固定 P[n] 的 L/J 指令；PR、变量和表达式不能静态提取。'); };
  take('P'); take('[');
  const index = tokens[at++];
  if (index?.kind !== 'number' || !Number.isSafeInteger(Number(index.text)) || Number(index.text) < 1) throw new Error('FANUC 运动目标必须是固定正整数 P[n]。');
  if (tokens[at]?.upper === ':') { at++; while (at < tokens.length && tokens[at].upper !== ']') at++; }
  take(']');
  const speed = tokens[at++];
  if (speed?.kind !== 'number' || !Number.isFinite(Number(speed.text))) throw new Error('运动速度必须是明确数值，不能从寄存器或表达式推测。');
  const jointMove = statement.kind === 'J';
  let speedMmPerSecond = input.defaultSpeedMmPerSecond;
  if (jointMove) take('%');
  else { take('MM'); take('/'); take('SEC'); speedMmPerSecond = checkedSpeed(Number(speed.text)); }
  const ending = tokens[at++];
  if (!ending || ending.upper !== 'FINE' && !/^CNT(?:\d|[1-9]\d|100)$/.test(ending.upper)) throw new Error('只支持 FINE 或字面量 CNT 终止方式。');
  if (at !== tokens.length) throw new Error('选中的运动含 Offset、Skip、工具偏移或其他附加参数，无法直接还原目标点。');
  return { index: Number(index.text), speed: speedMmPerSecond, jointMove };
}

/** Recognize actual LS section tokens, skipping the same quotes and semicolon comments as the parser. */
function hasFanucEndSection(source: string): boolean {
  let at = 0, lineStart = true, squareDepth = 0, previous = '';
  while (at < source.length) {
    const char = source[at];
    if (/\s/.test(char)) { if (char === '\n') lineStart = true; at++; continue; }
    if (lineStart && char === '/') {
      const section = /^\/[A-Za-z]+\b/.exec(source.slice(at, at + 30))?.[0];
      if (section) {
        if (section.toUpperCase() === '/END') return true;
        at += section.length; previous = section; lineStart = false; continue;
      }
    }
    if (squareDepth === 0 && (lineStart || previous === ':' || previous === ';') && (char === '!' || source.startsWith('//', at) || source.startsWith('--', at))) {
      while (at < source.length && source[at] !== ';') at++;
      previous = 'comment'; lineStart = false; continue;
    }
    if (char === '"' || char === "'") {
      const quote = char; at++;
      while (at < source.length && source[at] !== quote) at++;
      if (at < source.length) at++;
      previous = 'string'; lineStart = false; continue;
    }
    if (char === '[') squareDepth++;
    else if (char === ']') squareDepth = Math.max(0, squareDepth - 1);
    previous = char; lineStart = false; at++;
  }
  return false;
}

/** Only assignments at statement or conditional-action starts; reads in IF expressions are not setters. */
function changesFanucFrameOrTool(statement: FanucStatement): boolean {
  const tokens = statement.tokens;
  return tokens.some((token, index) => {
    if (!['UFRAME_NUM', 'UTOOL_NUM', 'UFRAME', 'UTOOL'].includes(token.upper) || index > 0 && tokens[index - 1].upper !== ',') return false;
    let at = index + 1;
    if (tokens[at]?.upper === '[') {
      let depth = 0;
      do { if (tokens[at].upper === '[') depth++; if (tokens[at].upper === ']') depth--; at++; } while (at < tokens.length && depth > 0);
    }
    return tokens[at]?.upper === '=';
  });
}

/** Read fixed target values from the selected LS text; never execute TP control flow. */
export function extractFanucTargets(value: SourceTargetSelection): SourceTargetExtraction {
  const input = checkedSelection(value), source = input.source;
  const generated = isGeneratedProgramTemplate('fanuc-ls', source);
  const document = parseFanucLs(source, { templateParameters: generated });
  ensureAnalysis(document.diagnostics);
  if (!hasFanucEndSection(source)) throw new Error('请提供包含 /END 的完整 LS 模块，以便查找目标定义。');
  const positions = new Map(document.positions.map(position => [position.index, position]));
  const selectedPositions = document.positions.filter(position => containsComplete(input, { from: position.from, to: endSemicolon(source, position.to) }, `P[${position.index}] 定义`));
  const selectedMotions: ExtractedSourceTarget[] = [];
  let usesJointSpeed = false, frameOrToolChanged = false;
  for (const statement of document.statements) {
    if (statement.kind === 'comment') continue;
    if (changesFanucFrameOrTool(statement)) frameOrToolChanged = true;
    const span = { from: statement.from, to: endSemicolon(source, statement.to) };
    if (!containsComplete(input, span, 'FANUC 运动指令')) continue;
    if (statement.kind === 'END') continue;
    if (!['L', 'J'].includes(statement.kind)) throw new Error(`选区包含 ${statement.tokens[0]?.text ?? '未知'} 指令；目前只能提取静态 L/J 目标，不执行控制流或其他指令。`);
    if (frameOrToolChanged) throw new Error('选中运动之前存在 UFRAME／UTOOL 坐标或工具赋值，无法确认运行时变换；请改选静态 /POS 位置记录并明确映射。');
    const motion = fanucMotion(statement, input), position = positions.get(motion.index);
    if (!position) throw new Error(`当前模块没有 P[${motion.index}] 的完整定义；暂不跨模块解析目标。`);
    usesJointSpeed ||= motion.jointMove;
    selectedMotions.push(fanucPositionTarget(source, position, span, motion.speed));
  }
  const targets = bounded(selectedMotions.length ? selectedMotions : selectedPositions.map(position => fanucPositionTarget(source, position, { from: position.from, to: endSemicolon(source, position.to) }, input.defaultSpeedMmPerSecond)));
  const jointTargets = targets.some(target => target.joints !== null);
  return {
    brand: 'FANUC', targets, requiresJointMapping: jointTargets && !generated,
    notices: [
      '按选区文字顺序提取静态目标；不执行原程序控制流，生成的 Path 使用直线目标段。',
      ...(!selectedMotions.length ? ['选取的是静态 /POS 定义，不包含原程序运行时的坐标／工具切换或其他状态。'] : []),
      '笛卡尔 UF／UT 编号不含坐标变换，请在导入弹窗明确映射；关节目标本身不依赖 UF。',
      ...(jointTargets ? [generated ? '带本应用仿真模板标记的关节值按当前仿真模型轴角读取；尚未验证控制器零位与耦合映射。' : '外部 FANUC 关节值尚未标定到仿真模型，需明确确认轴角约定。'] : ['笛卡尔目标保留位置和方向；FANUC CONFIG 不会被伪造为 ABB robconf，关节解由当前模型重新求解。']),
      ...(usesJointSpeed ? [`J 指令的百分比速度不能换算为线速度；新 Path 使用 ${input.defaultSpeedMmPerSecond} mm/s。`] : []),
    ],
  };
}

interface InformPosition { line: SourceLine; values: number[]; postype: string; rectan: boolean; tool: string | null; rconf: string | null }
/** Expanded JBI Cartesian records only: pulse calibration and controller RCONF are never guessed. */
export function extractInformTargets(value: SourceTargetSelection): SourceTargetExtraction {
  const input = checkedSelection(value), source = input.source, generated = isGeneratedProgramTemplate('inform', source);
  ensureAnalysis(analyzeInform(source, undefined, { templateParameters: generated }).diagnostics);
  const lines = linesOf(source), positions = new Map<string, InformPosition>(), selectedDefinitions: string[] = [];
  const motions: { name: string; line: SourceLine; speed: number }[] = [];
  let section = '', postype = '', rectan = false, tool: string | null = null, rconf: string | null = null, usesJointSpeed = false;
  let shiftSeen = false;
  const motionPattern = new RegExp(`^(MOVL|MOVJ)\\s+(C\\d{5})\\s+(V|VJ)\\s*=\\s*(${NUMBER})(?:\\s+PL\\s*=\\s*([0-8]))?$`, 'i');
  for (const line of lines) {
    const text = line.text;
    if (text.startsWith("'")) continue;
    if (/^\/\/POS$/i.test(text)) { section = 'position'; continue; }
    if (/^\/\/INST$/i.test(text)) { section = 'instruction'; continue; }
    if (text.startsWith('/')) {
      const header = /^\/\/\/([A-Z0-9]+)(?:\s+(.+))?$/i.exec(text), key = header?.[1].toUpperCase(), rest = header?.[2] ?? '';
      if (section === 'position') {
        if (key === 'POSTYPE') postype = rest.toUpperCase();
        if (key === 'RECTAN' || key === 'PULSE') rectan = key === 'RECTAN';
        if (key === 'TOOL') tool = rest;
        if (key === 'RCONF') rconf = rest;
        if (key === 'NPOS' && rest.split(',').slice(1).some(n => Number(n) !== 0)) throw new Error('包含外轴或其他位置组的 JBI 暂不能映射到单台六轴机器人。');
      }
      if (section === 'instruction' && key?.startsWith('GROUP') && (key !== 'GROUP1' || rest.toUpperCase() !== 'RB1')) throw new Error('当前只支持 GROUP1 RB1 的单机器人 JBI 目标。');
      continue;
    }
    if (section === 'position') {
      const record = /^(C\d{5})\s*=\s*(.+)$/i.exec(text);
      if (!record) throw new Error('当前仅支持六轴机器人 Cnnnnn 笛卡尔位置定义。');
      const name = record[1].toUpperCase();
      const entry = { line, values: record[2].split(',').map(Number), postype, rectan, tool, rconf };
      if (positions.has(name)) throw new Error(`${name} 定义重复，无法唯一解析。`);
      positions.set(name, entry);
      if (containsComplete(input, line, `${name} 定义`)) selectedDefinitions.push(name);
      continue;
    }
    if (section !== 'instruction') continue;
    // A text-only importer cannot reproduce an active runtime shift even if
    // the selected MOVL itself has no +SFT option.
    if (/^SFTON(?:3D)?\b/i.test(text)) shiftSeen = true;
    if (!containsComplete(input, line, 'INFORM 指令')) continue;
    if (/^(?:NOP|END)$/i.test(text)) continue;
    const match = motionPattern.exec(text);
    if (!match) throw new Error('选区仅支持静态 MOVL Cnnnnn V=数值 或 MOVJ Cnnnnn VJ=百分比；偏移、变量、条件或其他指令不能直接提取。');
    if (shiftSeen) throw new Error('选中运动之前存在 SFTON 偏移设置，当前不解释控制流或运行时偏移，请先整理成明确的静态目标。');
    const joint = match[1].toUpperCase() === 'MOVJ';
    if ((joint ? 'VJ' : 'V') !== match[3].toUpperCase()) throw new Error('MOVL 和 MOVJ 的速度类型不匹配。');
    usesJointSpeed ||= joint;
    motions.push({ name: match[2].toUpperCase(), line, speed: joint ? input.defaultSpeedMmPerSecond : checkedSpeed(Number(match[4])) });
  }
  const selected = bounded(motions.length ? motions : selectedDefinitions.map(name => ({ name, line: positions.get(name)!.line, speed: input.defaultSpeedMmPerSecond })));
  const targets = selected.map(({ name, line, speed }): ExtractedSourceTarget => {
    const position = positions.get(name);
    if (!position) throw new Error(`当前模块没有 ${name} 的完整位置定义；暂不跨作业解析目标。`);
    if (position.postype !== 'BASE' || !position.rectan) throw new Error(`${name} 需要 POSTYPE BASE／RECTAN；PULSE 需要真实脉冲标定，不能猜测换算比例。`);
    if (position.values.length !== 6 || !position.values.every(Number.isFinite)) throw new Error(`${name} 必须包含恰好六个有限笛卡尔分量，外轴暂不支持。`);
    if (position.tool === null || position.rconf === null) throw new Error(`${name} 缺少明确的 TOOL／RCONF 位置元数据，请先补齐。`);
    const [x, y, z, rx, ry, rz] = position.values;
    return { name, from: line.from, to: line.to, pose: { position: [x, y, z], orientation: eulerZYXToQuaternion([rz, ry, rx]) }, joints: null,
      configuration: null, speedMmPerSecond: checkedSpeed(speed), reference: { name: 'BASE', pose: identityPose() }, tool: { name: `TOOL ${position.tool}`, pose: null } };
  });
  return { brand: 'Yaskawa', targets, requiresJointMapping: false, notices: [
    '仅提取 BASE 笛卡尔目标的位置和方向，并由当前模型重新求解关节；不执行 JBI 源码。',
    'Yaskawa RCONF 的控制器分支映射尚未适配；不会将其伪造为 ABB robconf 或脉冲值。',
    'TOOL 编号（包括 0）不包含实际 TCP 偏置，请在导入弹窗明确映射工具。',
    ...(usesJointSpeed ? [`MOVJ 的百分比速度不能换算为线速度；新 Path 使用 ${input.defaultSpeedMmPerSecond} mm/s。`] : []),
  ] };
}
