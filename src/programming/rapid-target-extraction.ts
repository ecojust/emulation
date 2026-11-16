import { analyzeRapid, tokenizeRapid, type RapidToken } from './languages/rapid-parser';
import { normalizeOrientation, parseRobtarget } from '../robot/rapid';
import { composePose, identityPose } from '../workspace/frame-graph';
import type { JointAngles, Pose, Quaternion, Vec3 } from '../robot/types';
import { SOURCE_TARGET_LIMIT, type ExtractedSourceTarget, type SourceTargetExtraction, type SourceTargetSelection, type SourceTransform } from './target-extraction-types';

type Scope = { module: number; routine: number; parameters: ReadonlySet<string> };
type Unit = { tokens: RapidToken[]; scope: Scope; controls: readonly string[]; declaration: boolean; controlHeader?: boolean };
type Definition = { unit: Unit; name: string; type: string; value: RapidToken[]; array: boolean };
const motions = new Set(['MOVEL', 'MOVEJ', 'MOVEABSJ']);
const declarationWords = new Set(['LOCAL', 'TASK', 'CONST', 'VAR', 'PERS']);
const controlWords = new Set(['IF', 'WHILE', 'FOR', 'TEST', 'CONNECT', 'ERROR', 'UNDO', 'BACKWARD']);
const controlEnds = new Set(['ENDIF', 'ENDWHILE', 'ENDFOR', 'ENDTEST']);
// ABB 3HAC065038-001 rev W §3.69 pp1738–1739 / 3HAC050917-001 rev AC §3.75.
// vmax is controller/model dependent; a name such as v123 is not predefined.
// Recognized values above the Path speed limit are rejected by speed().
const predefinedSpeeds = new Map([5, 10, 20, 30, 40, 50, 60, 80, 100, 150, 200, 300, 400, 500, 600, 800, 1000, 1500, 2000, 2500, 3000, 4000, 5000, 6000, 7000].map(value => [`V${value}`, value]));
const coordinateStateInstructions = new Set(['PDISPSET', 'PDISPON', 'EOFFSON', 'EOFFSSET', 'CORRCON', 'CORRWRITE', 'ACTUNIT', 'DEACTUNIT']);
// These simple built-ins do not write target/frame/tool data. Their operands
// may not contain a function call: such a call can still mutate global state.
const transparentPrefixInstructions = new Set(['CONFL', 'CONFJ', 'WAITTIME', 'WAITROB', 'WAITDI', 'WAITDO', 'WAITAI', 'WAITAO', 'WAITGI', 'WAITGO', 'WAITUNTIL', 'SETDO', 'SETAO', 'SETGO', 'PULSDO', 'SET', 'RESET', 'TPWRITE', 'TPERASE']);
const text = (tokens: readonly RapidToken[]) => tokens.map(token => token.text).join('');
const range = (unit: Unit) => ({ from: unit.tokens[0].from, to: unit.tokens.at(-1)!.to });
function fail(message: string): never { throw new Error(message); }

function checkedInput(input: SourceTargetSelection): RapidToken[] {
  if (typeof input.source !== 'string' || new TextEncoder().encode(input.source).length > 1_048_576) fail('源码超过 1 MiB，不能提取目标点。');
  if (!Number.isInteger(input.from) || !Number.isInteger(input.to) || input.from < 0 || input.to > input.source.length || input.to <= input.from) fail('请先选择完整的目标点定义或运动指令。');
  if (!Number.isFinite(input.defaultSpeedMmPerSecond) || input.defaultSpeedMmPerSecond < 1 || input.defaultSpeedMmPerSecond > 2000) fail('默认速度必须在 1 至 2000 mm/s 内。');
  const result = tokenizeRapid(input.source);
  if (result.diagnostics.some(item => item.severity === 'error')) fail('源码含词法错误，请先修正后提取目标点。');
  const tokens = result.tokens.filter(token => token.kind !== 'eof');
  if (tokens.some(token => token.from < input.from && token.to > input.from || token.from < input.to && token.to > input.to)) fail('选区截断了语法标记，请选择完整语句。');
  if (tokens[0]?.upper === 'MODULE' && analyzeRapid(input.source).diagnostics.some(item => item.severity === 'error')) fail('源码存在语法错误，请先修正后提取目标点。');
  return tokens;
}

/** Split using actual lexer tokens; strings and comments can never introduce scopes or statements. */
function unitsOf(tokens: RapidToken[]): Unit[] {
  const units: Unit[] = [];
  let module = 0, nextModule = 0, routine = 0, nextRoutine = 0;
  let parameters = new Set<string>(), controls: string[] = [];
  const scope = (): Scope => ({ module, routine, parameters });
  for (let at = 0; at < tokens.length;) {
    const first = tokens[at];
    if (first.upper === 'MODULE') {
      module = ++nextModule; routine = 0; parameters = new Set(); controls = []; at += 2;
      if (tokens[at]?.upper === '(') { while (at < tokens.length && tokens[at].upper !== ')') at++; at++; }
      continue;
    }
    if (first.upper === 'ENDMODULE') { module = 0; routine = 0; parameters = new Set(); controls = []; at++; continue; }
    const header = first.upper === 'LOCAL' && ['PROC', 'FUNC', 'TRAP'].includes(tokens[at + 1]?.upper) ? at + 1 : at;
    if (['PROC', 'FUNC', 'TRAP'].includes(tokens[header]?.upper)) {
      const kind = tokens[header].upper;
      routine = ++nextRoutine; parameters = new Set(); controls = [];
      at = header + (kind === 'FUNC' ? 3 : 2);
      if (kind !== 'TRAP') {
        if (tokens[at]?.upper !== '(') fail('例程声明不完整，无法确定目标点作用域。');
        let depth = 0;
        do {
          const token = tokens[at++];
          if (!token) fail('例程参数未闭合。');
          if (token.upper === '(') depth++;
          if (token.upper === ')') depth--;
          if (token.kind === 'word') parameters.add(token.upper);
        } while (depth > 0);
      }
      continue;
    }
    if (['ENDPROC', 'ENDFUNC', 'ENDTRAP'].includes(first.upper)) { routine = 0; parameters = new Set(); controls = []; at++; continue; }
    if (controlEnds.has(first.upper)) { controls.pop(); at++; continue; }
    if (['ELSE', 'ELSEIF', 'CASE', 'DEFAULT'].includes(first.upper)) {
      // Branch headers are not runnable target records. Track them until the next statement.
      if (first.upper === 'ELSE') { at++; continue; }
      const terminator = first.upper === 'ELSEIF' ? 'THEN' : ':';
      while (at < tokens.length && tokens[at].upper !== terminator) at++;
      at++; continue;
    }
    if (controlWords.has(first.upper)) {
      // Preserve a scoped marker before skipping a compound header. A function
      // in IF/WHILE/FOR conditions may mutate globals even when the body does
      // not execute; later selected motions must not silently ignore it.
      units.push({ tokens: [first], scope: scope(), controls: [...controls], declaration: false, controlHeader: true });
      controls.push(first.upper);
      if (['ERROR', 'UNDO', 'BACKWARD'].includes(first.upper)) { at++; continue; }
      const terminator = first.upper === 'IF' ? 'THEN' : ['WHILE', 'FOR'].includes(first.upper) ? 'DO' : null;
      if (terminator) {
        let end = at + 1;
        while (end < tokens.length && tokens[end].upper !== terminator && tokens[end].upper !== ';') end++;
        if (tokens[end]?.upper === terminator) { at = end + 1; continue; }
      }
      // Compact IF and other unsupported constructs stay in a unit and are rejected if selected.
    }
    if (first.upper === 'RECORD') {
      while (at < tokens.length && tokens[at].upper !== 'ENDRECORD') at++;
      at++; continue;
    }
    const start = at;
    while (at < tokens.length && tokens[at].upper !== ';' && !['ENDMODULE', 'ENDPROC', 'ENDFUNC', 'ENDTRAP'].includes(tokens[at].upper)) at++;
    if (tokens[at]?.upper === ';') at++;
    if (at === start) { at++; continue; }
    units.push({ tokens: tokens.slice(start, at), scope: scope(), controls: [...controls], declaration: declarationWords.has(first.upper) });
  }
  return units;
}

function definitionOf(unit: Unit): Definition | null {
  if (!unit.declaration) return null;
  const tokens = unit.tokens;
  let at = 0;
  while (['LOCAL', 'TASK'].includes(tokens[at]?.upper)) at++;
  if (!['CONST', 'VAR', 'PERS'].includes(tokens[at]?.upper)) return null;
  const type = tokens[++at], name = tokens[++at];
  if (type?.kind !== 'word' || name?.kind !== 'word') return null;
  const assign = tokens.findIndex(token => token.upper === ':=');
  return { unit, name: name.upper, type: type.upper, array: tokens[at + 1]?.upper === '{', value: assign < 0 ? [] : tokens.slice(assign + 1, -1) };
}

function numberValue(value: unknown, count: number, label: string): number[] {
  if (!Array.isArray(value) || value.length !== count || value.some(item => typeof item !== 'number' || !Number.isFinite(item))) fail(`${label}需要 ${count} 个有限数值。`);
  return value as number[];
}
function poseValue(value: unknown): Pose {
  if (!Array.isArray(value) || value.length !== 2) fail('坐标系或工具位姿需要位置与四元数。');
  return { position: numberValue(value[0], 3, '位置') as Vec3, orientation: normalizeOrientation(numberValue(value[1], 4, '四元数') as Quaternion) };
}
function literal(tokens: readonly RapidToken[]): unknown {
  let at = 0;
  function read(depth = 0): unknown {
    if (depth > 5) fail('字面量嵌套过深。');
    const token = tokens[at++];
    if (!token) fail('字面量不完整。');
    if (token.upper === '[') {
      const values: unknown[] = [];
      if (tokens[at]?.upper === ']') { at++; return values; }
      while (at < tokens.length) {
        if (values.length >= 16) fail('字面量数组超出支持范围。');
        values.push(read(depth + 1));
        if (tokens[at]?.upper === ']') { at++; return values; }
        if (tokens[at++]?.upper !== ',') fail('字面量数组格式错误。');
      }
      fail('字面量数组没有闭合。');
    }
    if (token.upper === 'TRUE') return true;
    if (token.upper === 'FALSE') return false;
    if (token.kind === 'string') {
      if (token.text !== '""') fail('仅支持没有机械单元关联的静态坐标系。');
      return '';
    }
    const sign = ['+', '-'].includes(token.upper) ? (token.upper === '-' ? -1 : 1) : 1;
    const number = ['+', '-'].includes(token.upper) ? tokens[at++] : token;
    if (number?.kind !== 'number' || !Number.isFinite(Number(number.text))) fail('只支持有限数值字面量，不执行变量或表达式。');
    return sign * Number(number.text);
  }
  const value = read();
  if (at !== tokens.length) fail('字面量包含变量、表达式或额外内容。');
  return value;
}

function splitArguments(tokens: RapidToken[]): RapidToken[][] {
  const parts: RapidToken[][] = [[]];
  let square = 0, round = 0, brace = 0;
  for (const token of tokens) {
    if (token.upper === ',' && !square && !round && !brace) { parts.push([]); continue; }
    parts.at(-1)!.push(token);
    if (token.upper === '[') square++; else if (token.upper === ']') square--;
    if (token.upper === '(') round++; else if (token.upper === ')') round--;
    if (token.upper === '{') brace++; else if (token.upper === '}') brace--;
    if (Math.min(square, round, brace) < 0) fail('运动参数括号不匹配。');
  }
  if (square || round || brace) fail('运动参数括号不完整。');
  return parts;
}

/** Static source-to-target extraction only; this does not execute RAPID or certify a trajectory. */
export function extractRapidTargets(input: SourceTargetSelection): SourceTargetExtraction {
  const tokens = checkedInput(input), units = unitsOf(tokens);
  const userRoutines = new Set<string>();
  for (let i = 0; i < tokens.length; i++) {
    if (['PROC', 'TRAP', 'FUNC'].includes(tokens[i].upper)) {
      const name = tokens[i + (tokens[i].upper === 'FUNC' ? 2 : 1)];
      if (name?.kind === 'word') userRoutines.add(name.upper);
    }
  }
  const definitions = units.map(definitionOf).filter((value): value is Definition => value !== null);
  const selected = units.filter(unit => { const r = range(unit); return !unit.controlHeader && r.from < input.to && r.to > input.from; });
  if (selected.some(unit => { const r = range(unit); return r.from < input.from || r.to > input.to || unit.tokens.at(-1)?.upper !== ';'; })) fail('请完整选择目标点定义或运动指令，包含结束分号。');
  const hasMotion = selected.some(unit => motions.has(unit.tokens[0].upper));
  const selectedTargets = selected.filter(unit => hasMotion ? motions.has(unit.tokens[0].upper) : ['ROBTARGET', 'JOINTTARGET'].includes(definitionOf(unit)?.type ?? ''));
  if (!selectedTargets.length) fail('选区中没有可提取的 MoveL、MoveJ、MoveAbsJ 或目标点定义。');
  if (selectedTargets.length > SOURCE_TARGET_LIMIT) fail(`一次最多提取 ${SOURCE_TARGET_LIMIT} 个目标点，请缩小选区。`);
  for (const unit of selected) {
    if (unit.controls.length) fail('选区位于条件、循环或错误处理结构中；请先展开为明确的静态运动列表。');
    if (unit.declaration || motions.has(unit.tokens[0].upper) || text(unit.tokens).toUpperCase() === 'CONFL\\ON;') continue;
    fail(`选区包含不支持的语句 ${unit.tokens[0].text}；请只选择目标定义或静态运动指令。`);
  }

  function lookup(name: string, scope: Scope): Definition | null {
    const key = name.toUpperCase();
    const local = definitions.filter(def => def.name === key && def.unit.scope.module === scope.module && def.unit.scope.routine === scope.routine);
    const candidates = local.length ? local : definitions.filter(def => def.name === key && def.unit.scope.module === scope.module && def.unit.scope.routine === 0);
    if (!local.length && scope.parameters.has(key)) fail(`${name} 是例程参数，不能从源码确定其运行时目标。`);
    if (candidates.length > 1) fail(`${name} 在当前作用域中有重复定义，不能确定目标点。`);
    return candidates[0] ?? null;
  }
  function ensureUnchanged(definition: Definition | null, name: string, scope: Scope): void {
    const key = name.toUpperCase();
    for (const unit of units) {
      if (unit.declaration || unit.scope.module !== scope.module) continue;
      const body = unit.tokens;
      for (let i = 0; i < body.length; i++) {
        if (body[i].kind !== 'word' || body[i].upper !== key || body[i - 1]?.upper === '\\') continue;
        // A routine parameter shadows the module name; references to it do not
        // refer to an unrelated module-level target with the same spelling.
        if (unit.scope.parameters.has(key) && !definitions.some(item => item.name === key && item.unit.scope.module === unit.scope.module && item.unit.scope.routine === unit.scope.routine)) continue;
        if (lookup(name, unit.scope) !== definition) continue;
        let end = i + 1;
        while (body[end]?.upper === '.' || body[end]?.upper === '{') {
          if (body[end]?.upper === '.') { end += 2; continue; }
          let depth = 0;
          do { if (body[end]?.upper === '{') depth++; if (body[end]?.upper === '}') depth--; end++; } while (end < body.length && depth > 0);
        }
        if (body[end]?.upper === ':=') fail(`${name} 在程序中有赋值，不能把初始值当作执行时目标；请改选明确的静态目标。`);
        // Do not try to execute a procedure or infer whether it writes a VAR/
        // PERS/INOUT argument, including a field passed to Add/Incr or a call
        // nested in another expression. Read-only calls are conservatively
        // rejected too; standard target motions are the sole read-only use
        // understood by this importer.
        if (i > 0 && !motions.has(body[0].upper)) fail(`${name} 被用作其他语句或例程的参数，可能通过引用改变；当前不解释调用，请整理为明确的静态目标。`);
      }
    }
  }
  function resolve(tokens: RapidToken[], scope: Scope, type: string, optional = false): { value: RapidToken[] | null; name: string } {
    if (tokens.length === 1 && tokens[0].kind === 'word') {
      const name = tokens[0].text, found = lookup(name, scope);
      ensureUnchanged(found, name, scope);
      if (!found) { if (optional) return { value: null, name }; return fail(`找不到 ${name} 的同作用域 ${type.toLowerCase()} 定义。`); }
      if (found.type !== type || found.array || !found.value.length) fail(`${name} 需要单个、带完整初值的 ${type.toLowerCase()} 字面量。`);
      return { name, value: found.value };
    }
    if (tokens[0]?.upper !== '[') fail('目标、速度或坐标参数含表达式／索引；仅支持静态字面量和同作用域名称。');
    return { name: '内联', value: tokens };
  }
  function transform(value: RapidToken[], scope: Scope, kind: 'tool' | 'reference'): SourceTransform {
    const type = kind === 'tool' ? 'TOOLDATA' : 'WOBJDATA';
    const resolved = resolve(value, scope, type, true);
    if (!resolved.value) return { name: resolved.name, pose: resolved.name.toUpperCase() === (kind === 'tool' ? 'TOOL0' : 'WOBJ0') ? identityPose() : null };
    const data = literal(resolved.value);
    if (!Array.isArray(data)) fail(`${resolved.name} 不是完整 ${type.toLowerCase()}。`);
    if (kind === 'tool') {
      if (data.length !== 3 || data[0] !== true) fail('只支持机器人持有的静态工具（robhold=TRUE）。');
      const load = data[2];
      if (!Array.isArray(load) || load.length !== 6 || typeof load[0] !== 'number' || load[0] < 0 || load.slice(3).some(item => typeof item !== 'number' || !Number.isFinite(item))) fail('工具负载字面量不完整。');
      numberValue(load[1], 3, '工具重心'); normalizeOrientation(numberValue(load[2], 4, '负载姿态') as Quaternion);
      return { name: resolved.name, pose: poseValue(data[1]) };
    }
    if (data.length !== 5 || data[0] !== false || data[1] !== true || data[2] !== '') fail('只支持固定工件坐标系（robhold=FALSE、ufprog=TRUE、无机械单元）。');
    return { name: resolved.name, pose: composePose(poseValue(data[3]), poseValue(data[4])) };
  }
  function speed(tokens: RapidToken[], scope: Scope): number {
    const name = tokens.length === 1 && tokens[0].kind === 'word' ? tokens[0].text : '';
    const builtin = predefinedSpeeds.get(name.toUpperCase());
    let result: number;
    if (builtin !== undefined && !lookup(name, scope)) { ensureUnchanged(null, name, scope); result = builtin; }
    else result = numberValue(literal(resolve(tokens, scope, 'SPEEDDATA').value!), 4, 'speeddata')[0];
    if (result < 1 || result > 2000) fail('提取的目标速度必须在 1 至 2000 mm/s 内。');
    return result;
  }
  const targets = selectedTargets.map((unit, index): ExtractedSourceTarget => {
    const definition = definitionOf(unit), joint = definition?.type === 'JOINTTARGET' || unit.tokens[0].upper === 'MOVEABSJ';
    let value: RapidToken[], name: string, speedMmPerSecond = input.defaultSpeedMmPerSecond;
    let reference: SourceTransform = { name: '目标定义参考坐标系', pose: null }, tool: SourceTransform = { name: '目标定义工具', pose: null };
    if (definition) {
      // A selected declaration explicitly requests its source initializer,
      // independent of later runtime writes or calls. Motion references below
      // retain the stricter static-use and call-state checks.
      if (definition.array || !definition.value.length) fail('只能提取单个带初值的目标点定义，暂不支持数组。');
      value = definition.value; name = unit.tokens.find(token => token.upper === definition.name)!.text;
    } else {
      const stateInstruction = (previous: Unit) => previous.tokens.find((token, i) => token.kind === 'word' && coordinateStateInstructions.has(token.upper) && (i === 0 || previous.tokens[i - 1].upper === ':'));
      const changedState = units.find(previous => !previous.declaration && previous.scope.module === unit.scope.module && previous.scope.routine === unit.scope.routine
        && previous.tokens[0].from < unit.tokens[0].from && stateInstruction(previous));
      if (changedState) fail(`选中运动之前存在 ${stateInstruction(changedState)!.text} 坐标／外轴状态设置；当前不执行运行时偏移，请改选静态目标定义或先整理源程序。`);
      const opaqueCall = units.find(previous => {
        if (previous.declaration || previous.scope.module !== unit.scope.module || previous.scope.routine !== unit.scope.routine || previous.tokens[0].from >= unit.tokens[0].from) return false;
        const body = previous.tokens, command = body[0].upper;
        if (userRoutines.has(command) || body.some((token, i) => token.kind === 'word' && body[i + 1]?.upper === '(')) return true;
        if (motions.has(command) || transparentPrefixInstructions.has(command)) return false;
        // Only a leading lvalue followed by := is an assignment. Optional
        // procedure arguments such as external \Arg:=1 remain opaque calls.
        if (body[0].kind === 'word') {
          let at = 1;
          while (body[at]?.upper === '.' || body[at]?.upper === '{') {
            if (body[at].upper === '.') { at += 2; continue; }
            let depth = 0;
            do { if (body[at]?.upper === '{') depth++; if (body[at]?.upper === '}') depth--; at++; } while (at < body.length && depth > 0);
          }
          if (body[at]?.upper === ':=') return false;
        }
        return body[0].kind === 'word' || command === '%';
      });
      if (opaqueCall) fail(`选中运动之前存在不透明的例程调用或语句 ${opaqueCall.tokens[0].text}；它可能修改全局目标或坐标偏移。当前不解释调用，请改选静态目标定义。`);
      const parts = splitArguments(unit.tokens.slice(1, -1));
      if (parts.length !== 4 || parts.some(part => !part.length)) fail('运动指令需要目标、速度、区域和工具四个完整参数；可选运动修饰暂不支持。');
      const target = resolve(parts[0], unit.scope, joint ? 'JOINTTARGET' : 'ROBTARGET');
      value = target.value!; name = target.name === '内联' ? `Target ${index + 1}` : target.name;
      speedMmPerSecond = speed(parts[1], unit.scope);
      if (parts[2].some(token => token.upper === '\\') || !(parts[2].length === 1 && parts[2][0].kind === 'word' || parts[2][0].upper === '[')) fail('不支持带动态区域或可选参数的运动语句。');
      const suffix = parts[3].findIndex(token => token.upper === '\\');
      const toolTokens = suffix < 0 ? parts[3] : parts[3].slice(0, suffix);
      const workObject = suffix < 0 ? null : parts[3].slice(suffix);
      if (workObject && (workObject[1]?.upper !== 'WOBJ' || workObject[2]?.upper !== ':=' || workObject.slice(3).some(token => token.upper === '\\'))) fail('只支持明确的 \\WObj 参数，其他运动修饰暂不支持。');
      tool = transform(toolTokens, unit.scope, 'tool');
      reference = workObject ? transform(workObject.slice(3), unit.scope, 'reference') : { name: 'wobj0', pose: identityPose() };
    }
    if (joint) {
      const fields = literal(value);
      if (!Array.isArray(fields) || fields.length !== 2) fail('jointtarget 需要六个机器人轴角和六个外轴值。');
      const joints = numberValue(fields[0], 6, '机器人轴角') as JointAngles;
      if (numberValue(fields[1], 6, '外轴').some(axis => axis !== 9e9)) fail('当前场景没有外轴，jointtarget 外轴必须全部为 9E9。');
      return { name, ...range(unit), pose: null, joints, configuration: null, speedMmPerSecond, reference: { name: '机器人基座', pose: identityPose() }, tool };
    }
    const parsed = parseRobtarget(text(value));
    return { name, ...range(unit), pose: parsed.pose, joints: null, configuration: parsed.configuration, speedMmPerSecond, reference, tool };
  });
  return { brand: 'ABB', targets, requiresJointMapping: false, notices: ['仅提取静态目标点；不执行源码，不保留程序控制流、运动类型及过渡区语义。VAR／PERS 使用源码初值，无法读取控制器运行时状态；直接提取定义不包含程序运行时的坐标或外轴偏移。'] };
}
