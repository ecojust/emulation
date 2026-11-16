import { describe, expect, it } from 'vitest';
import { extractRapidTargets } from '../src/programming/rapid-target-extraction';
import { composePose, identityPose } from '../src/workspace/frame-graph';
import { renderProgramTemplate } from '../src/workspace/program-templates';

const literal = (x = 350, configuration = '0,0,0,0') => `[[${x},-15,620],[1,0,0,0],[${configuration}],[9E9,9E9,9E9,9E9,9E9,9E9]]`;
const definition = (name: string, x = 350, kind = 'CONST') => `${kind} robtarget ${name}:=${literal(x)};`;
const move = (name = 'P001', tool = 'tool0', frame = 'wobj0') => `MoveL ${name},v100,fine,${tool}\\WObj:=${frame};`;
const module = (body: string, data = definition('P001')) => `MODULE Main\n${data}\nPROC main()\n${body}\nENDPROC\nENDMODULE`;
function extract(source: string, selected?: string) {
  const from = selected === undefined ? 0 : source.indexOf(selected);
  if (from < 0) throw new Error('test selection missing');
  return extractRapidTargets({ source, from, to: selected === undefined ? source.length : from + selected.length, defaultSpeedMmPerSecond: 50 });
}

describe('RAPID selected source target extraction', () => {
  it('extracts ordered motion references including repeated targets without changing source', () => {
    const selection = [move('P002'), move('P001'), move('P002')].join('\n');
    const source = module(selection, definition('P001', 100) + '\n' + definition('P002', 200));
    const result = extract(source, selection);
    expect(result.brand).toBe('ABB'); expect(result.requiresJointMapping).toBe(false);
    expect(result.targets.map(point => point.name)).toEqual(['P002', 'P001', 'P002']);
    expect(result.targets.map(point => point.pose!.position[0])).toEqual([200, 100, 200]);
    for (const point of result.targets) {
      expect(source.slice(point.from, point.to)).toBe(move(point.name));
      expect(point.configuration).toEqual([0, 0, 0, 0]);
      expect(point.speedMmPerSecond).toBe(100);
      expect(point.reference.pose).toEqual(identityPose()); expect(point.tool.pose).toEqual(identityPose());
    }
  });

  it('handles multiline inline targets, BOM, CRLF and fake instructions in comments/strings', () => {
    const motion = `MoveL ${literal(15, '-1,2,-3,4').replaceAll(',', ',\r\n')}, [125,500,5000,1000], fine, tool0;`;
    const source = '\uFEFF' + module('! MoveL fake; MODULE Wrong\r\nTPWrite "MoveL P999;";\r\n' + motion).replaceAll('\n', '\r\n');
    const selected = source.slice(source.indexOf('MoveL [['), source.indexOf('ENDPROC')).trim();
    const result = extract(source, selected);
    expect(result.targets).toHaveLength(1);
    expect(result.targets[0].pose!.position).toEqual([15, -15, 620]);
    expect(result.targets[0].configuration).toEqual([-1, 2, -3, 4]);
    expect(result.targets[0].speedMmPerSecond).toBe(125);
    expect(source.slice(result.targets[0].from, result.targets[0].to)).toBe(selected);
  });

  it('extracts direct definitions and leaves missing tool/frame mapping explicit', () => {
    const selected = definition('P002', 200, 'PERS') + '\n' + definition('P001', 100, 'VAR');
    const result = extract(module('', selected), selected);
    expect(result.targets.map(point => point.pose!.position[0])).toEqual([200, 100]);
    expect(result.targets.every(point => point.reference.pose === null && point.tool.pose === null && point.speedMmPerSecond === 50)).toBe(true);
  });

  it('selects motions rather than duplicating accompanying target definitions for a complete generated module', () => {
    const code = renderProgramTemplate('irb1100-4-0.58', [1, 2].map(n => ({ pointName: `P00${n}`, pose: { position: [n, 0, 300], orientation: [1, 0, 0, 0] }, joints: [0, 20, 30, 0, 30, 0], configuration: [0, 0, 0, 0], speedMmPerSecond: 125 }))).code;
    const result = extract(code);
    expect(result.targets).toHaveLength(2);
    expect(result.targets.map(point => point.name)).toEqual(['P001', 'P002']);
  });

  it('resolves literal tool and composed user/object frames', () => {
    const tool = 'PERS tooldata ToolA:=[TRUE,[[10,20,30],[1,0,0,0]],[0,[0,0,0],[1,0,0,0],0,0,0]];';
    const frame = 'PERS wobjdata FrameA:=[FALSE,TRUE,"",[[100,0,0],[0.7071067811865476,0,0,0.7071067811865476]],[[0,50,0],[1,0,0,0]]];';
    const line = move('P001', 'ToolA', 'FrameA');
    const point = extract(module(line, definition('P001') + tool + frame), line).targets[0];
    expect(point.tool.pose).toEqual({ position: [10, 20, 30], orientation: [1, 0, 0, 0] });
    const expected = composePose({ position: [100, 0, 0], orientation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2] }, { position: [0, 50, 0], orientation: [1, 0, 0, 0] });
    point.reference.pose!.position.forEach((value, i) => expect(value).toBeCloseTo(expected.position[i], 8));
    point.reference.pose!.orientation.forEach((value, i) => expect(value).toBeCloseTo(expected.orientation[i], 8));
  });

  it('returns unresolved named tool/frame without inventing identities', () => {
    const line = move('P001', 'MissingTool', 'MissingFrame');
    const point = extract(module(line), line).targets[0];
    expect(point.tool).toEqual({ name: 'MissingTool', pose: null });
    expect(point.reference).toEqual({ name: 'MissingFrame', pose: null });
  });

  it('resolves routine-local and module-local same-named targets without crossing scopes', () => {
    const source = `MODULE One ${definition('P001', 10)} PROC other() ${definition('P001', 20)} ${move()} ENDPROC PROC main() ${move()} ENDPROC ENDMODULE MODULE Two ${definition('P001', 30)} PROC main() ${move()} ENDPROC ENDMODULE`;
    const start = source.lastIndexOf(move());
    const point = extractRapidTargets({ source, from: start, to: start + move().length, defaultSpeedMmPerSecond: 50 }).targets[0];
    expect(point.pose!.position[0]).toBe(30);
    expect(extract(source, move()).targets[0].pose!.position[0]).toBe(20);
    const main = source.indexOf('PROC main() ' + move()) + 'PROC main() '.length;
    expect(extractRapidTargets({ source, from: main, to: main + move().length, defaultSpeedMmPerSecond: 50 }).targets[0].pose!.position[0]).toBe(10);
  });

  it('does not resolve another module target or a shadowing parameter to a global initial value', () => {
    const missing = `MODULE One ${definition('P001')} ENDMODULE MODULE Two PROC main() ${move()} ENDPROC ENDMODULE`;
    expect(() => extract(missing, move())).toThrow('找不到');
    expect(() => extract(module(move()).replace('PROC main()', 'PROC main(robtarget P001)'), move())).toThrow('例程参数');
  });

  it('extracts explicit joint targets and MoveAbsJ without fabricating Cartesian pose/configuration', () => {
    const value = '[[10,20,-30,40,-50,60],[9E9,9E9,9E9,9E9,9E9,9E9]]';
    const data = `CONST jointtarget J001:=${value};`;
    const line = 'MoveAbsJ J001,v200,fine,tool0;';
    const point = extract(module(line, data), line).targets[0];
    expect(point.joints).toEqual([10, 20, -30, 40, -50, 60]);
    expect(point.pose).toBeNull(); expect(point.configuration).toBeNull(); expect(point.speedMmPerSecond).toBe(200);
    expect(extract(data).targets[0].joints).toEqual(point.joints);
  });

  it('accepts MoveJ endpoints and declared literal speeddata while retaining static-extraction notice', () => {
    const line = move().replace('MoveL', 'MoveJ').replace('v100', 'Slow');
    const result = extract(module(line, definition('P001') + 'CONST speeddata Slow:=[75,500,5000,1000];'), line);
    expect(result.targets[0].speedMmPerSecond).toBe(75);
    expect(result.notices.join()).toContain('不执行源码');
  });

  it.each([
    ['P001:=' + literal(99) + ';', 'P001'],
    ['P001.trans.x:=99;', 'P001'],
    ['tool0.tframe:=[[0,0,99],[1,0,0,0]];', 'tool0'],
    ['wobj0.oframe:=[[0,0,99],[1,0,0,0]];', 'wobj0'],
  ])('rejects runtime assignments before using an initial literal: %s', (assignment, name) => {
    expect(() => extract(module(assignment + move(), definition('P001', 350, 'VAR')), move())).toThrow(name);
  });

  it.each([
    `MoveL Offs(P001,1,2,3),v100,fine,tool0;`,
    `MoveL P001{1},v100,fine,tool0;`,
    `MoveL P001,v100\\T:=1,fine,tool0;`,
    `MoveL P001,v100,fine,tool0\\TLoad:=load0;`,
  ])('rejects dynamic or unsupported motion modifiers: %s', line => {
    expect(() => extract(module(line), line)).toThrow();
  });

  it.each([
    `IF TRUE THEN\n${move()}\nENDIF`,
    `WHILE TRUE DO\n${move()}\nENDWHILE`,
    `FOR i FROM 1 TO 3 DO\n${move()}\nENDFOR`,
  ])('rejects targets whose execution depends on control flow', body => {
    expect(() => extract(module(body), move())).toThrow('条件');
  });

  it('rejects ambiguous duplicate definitions, target arrays, aliases and missing values', () => {
    for (const data of [definition('P001') + definition('P001', 99), `CONST robtarget P001{1}:=[${literal()}];`, `CONST robtarget P001:=Other;`, 'VAR robtarget P001;']) {
      expect(() => extract(module(move(), data), move())).toThrow();
    }
  });

  it('rejects unsupported external axes and moving reference/tool data', () => {
    expect(() => extract(definition('P001').replace('9E9', '0'))).toThrow('外轴');
    expect(() => extract('CONST jointtarget J:=[[1,2,3,4,5,6],[0,9E9,9E9,9E9,9E9,9E9]];')).toThrow('外轴');
    const badTool = 'PERS tooldata T:=[FALSE,[[0,0,0],[1,0,0,0]],[0,[0,0,0],[1,0,0,0],0,0,0]];';
    expect(() => extract(module(move('P001', 'T'), definition('P001') + badTool), move('P001', 'T'))).toThrow('机器人持有');
    const badFrame = 'PERS wobjdata W:=[FALSE,FALSE,"",[[0,0,0],[1,0,0,0]],[[0,0,0],[1,0,0,0]]];';
    expect(() => extract(module(move('P001', 'tool0', 'W'), definition('P001') + badFrame), move('P001', 'tool0', 'W'))).toThrow('固定工件');
  });

  it('rejects partial, empty and oversized selections and unsupported selected statements', () => {
    const source = module(move());
    const from = source.indexOf(move());
    for (const [start, end] of [[from + 1, from + move().length], [from, from + move().length - 1], [from, from], [-1, 5]]) {
      expect(() => extractRapidTargets({ source, from: start, to: end, defaultSpeedMmPerSecond: 50 })).toThrow();
    }
    expect(() => extract(module(move() + 'WaitTime 1;'))).toThrow('不支持');
    expect(() => extract(module(Array(257).fill(move()).join('\n')))).toThrow('256');
    expect(() => extract('!'.repeat(1_048_577))).toThrow('1 MiB');
  });

  it.each([
    'PDispSet [[10,0,0],[1,0,0,0]];',
    'PDispOn P001,P001,tool0;',
    'EOffsOn J1,J2;',
    'EOffsSet [0,0,0,0,0,0];',
    'CorrCon corr_id;',
    'CorrWrite corr_id,[1,2,3];',
    'ActUnit ext_unit;',
    'DeactUnit ext_unit;',
  ])('rejects selected movements after unresolved runtime coordinates or external-axis state: %s', state => {
    const source = module(state + '\n' + move());
    expect(() => extract(source, move())).toThrow('运行时偏移');
    const staticPoint = extract(source, definition('P001'));
    expect(staticPoint.targets[0].pose!.position[0]).toBe(350);
    expect(staticPoint.notices.join()).toContain('不包含程序运行时');
  });

  it('does not infer that an offset off instruction has made arbitrary prior state safe', () => {
    const source = module('PDispSet [[10,0,0],[1,0,0,0]];\nPDispOff;\n' + move());
    expect(() => extract(source, move())).toThrow('运行时偏移');
  });

  it('does not confuse later, unrelated-scope, commented or quoted state names with a preceding setting', () => {
    const source = module(move() + '\n! PDispSet [[1,0,0],[1,0,0,0]];\nTPWrite "EOffsOn";\nPDispSet [[10,0,0],[1,0,0,0]];');
    expect(extract(source, move()).targets).toHaveLength(1);
    const other = `MODULE Main ${definition('P001')} PROC other() PDispSet [[10,0,0],[1,0,0,0]]; ENDPROC PROC main() ${move()} ENDPROC ENDMODULE`;
    expect(extract(other, move()).targets).toHaveLength(1);
  });

  it('rejects a target passed by reference to a procedure before the selected movement', () => {
    const source = `MODULE Main ${definition('P001', 350, 'VAR')} PROC change(VAR robtarget p) p.trans.x:=999; ENDPROC PROC main() change P001; ${move()} ENDPROC ENDMODULE`;
    expect(() => extract(source, move())).toThrow('不透明');
    const after = source.replace(`change P001; ${move()}`, `${move()} change P001;`);
    expect(() => extract(after, move())).toThrow('可能通过引用改变');
  });

  it.each([
    { data: definition('P001', 350, 'VAR'), name: 'P001', instruction: move(), field: 'trans.x' },
    { data: definition('P001') + 'PERS tooldata Grip:=[TRUE,[[0,0,0],[1,0,0,0]],[0,[0,0,0],[1,0,0,0],0,0,0]];', name: 'Grip', instruction: move('P001', 'Grip'), field: 'tframe.trans.x' },
    { data: definition('P001') + 'PERS wobjdata Work:=[FALSE,TRUE,"",[[0,0,0],[1,0,0,0]],[[0,0,0],[1,0,0,0]]];', name: 'Work', instruction: move('P001', 'tool0', 'Work'), field: 'oframe.trans.x' },
    { data: definition('P001') + 'VAR speeddata Slow:=[100,500,5000,1000];', name: 'Slow', instruction: move().replace('v100', 'Slow'), field: 'v_tcp' },
  ])('rejects potentially mutable argument and component uses of $name', ({ data, name, instruction, field }) => {
    for (const call of [`change ${name};`, `Incr ${name}.${field};`]) {
      expect(() => extract(module(`${call}\n${instruction}`, data), instruction)).toThrow('不透明');
      // Without a preceding opaque call, the per-symbol escape/write guard
      // must still reject a mutable reference elsewhere in the module.
      expect(() => extract(module(`${instruction}\n${call}`, data), instruction)).toThrow('可能通过引用改变');
    }
  });

  it('conservatively rejects a by-value custom call rather than guessing whether it mutates data', () => {
    const source = `MODULE Main ${definition('P001')} PROC inspect(robtarget p) TPWrite "read only"; ENDPROC PROC main() inspect P001; ${move()} ENDPROC ENDMODULE`;
    expect(() => extract(source, move())).toThrow('当前不解释调用');
  });

  it('does not confuse a shadowing local parameter or another local target with the module target', () => {
    const source = `MODULE Main ${definition('P001')} PROC other(VAR robtarget P001) Incr P001.trans.x; ENDPROC PROC inspect() ${definition('P001', 999, 'VAR')} mutate P001; ENDPROC PROC main() ${move()} ENDPROC ENDMODULE`;
    expect(extract(source, move()).targets[0].pose!.position[0]).toBe(350);
  });

  it('accepts actual predefined speeddata and explicitly declared v123 without guessing other names', () => {
    for (const value of [5, 10, 20, 30, 40, 50, 60, 80, 100, 150, 200, 300, 400, 500, 600, 800, 1000, 1500, 2000]) {
      const line = move().replace('v100', `v${value}`);
      expect(extract(module(line), line).targets[0].speedMmPerSecond).toBe(value);
    }
    const line = move().replace('v100', 'v123');
    expect(() => extract(module(line), line)).toThrow('找不到 v123');
    expect(extract(module(line, definition('P001') + 'CONST speeddata v123:=[77,500,5000,1000];'), line).targets[0].speedMmPerSecond).toBe(77);
    for (const name of ['v1', 'v75', 'v125', 'v0100', 'vmax']) {
      const bad = move().replace('v100', name);
      expect(() => extract(module(bad), bad)).toThrow('找不到');
    }
    const fast = move().replace('v100', 'v2500');
    expect(() => extract(module(fast), fast)).toThrow('1 至 2000');
  });

  it.each([
    'PDispSet [[10,0,0],[1,0,0,0]];',
    'P001.trans.x:=999;',
  ])('rejects a preceding no-argument user routine which can change global data: %s', effect => {
    const data = definition('P001', 350, 'VAR');
    const source = `MODULE Main ${data} PROC change() ${effect} ENDPROC PROC main() change; ${move()} ENDPROC ENDMODULE`;
    expect(() => extract(source, move())).toThrow('不透明');
    expect(extract(source, data).targets[0].pose!.position[0]).toBe(350);
    expect(extract(source, data).notices.join()).toContain('源码初值');
  });

  it('rejects unresolved or late-bound preceding routines without trying to execute them', () => {
    for (const call of ['unknown_library;', '%"change"%;', 'WaitTime change();', 'external\\Arg:=1;', '%"change"%\\Arg:=1;']) {
      expect(() => extract(module(call + '\n' + move()), move())).toThrow('不透明');
    }
  });

  it.each([
    'IF change() THEN\nTPWrite "body";\nENDIF',
    'WHILE change() DO\nTPWrite "body";\nENDWHILE',
    'FOR i FROM change() TO 2 DO\nTPWrite "body";\nENDFOR',
  ])('rejects preceding control structures whose condition may have side effects', control => {
    const source = module(control + '\n' + move());
    expect(() => extract(source, move())).toThrow('不透明');
    expect(extract(source, definition('P001')).targets[0].pose!.position[0]).toBe(350);
  });

  it('preserves unrelated scalar assignments without treating optional arguments as assignments', () => {
    const source = module('n:=1;\nvalues{1}:=2;\n' + move(), definition('P001') + 'VAR num n; VAR num values{2};');
    expect(extract(source, move()).targets[0].pose!.position[0]).toBe(350);
  });

  it('keeps simple standard prefix instructions and ignores later or unrelated calls', () => {
    const source = module('ConfL\\On;\nWaitTime 1;\nTPWrite "ready";\nSetDO output1,1;\n' + move() + '\nchange;');
    expect(extract(source, move()).targets).toHaveLength(1);
    const other = `MODULE Main ${definition('P001')} PROC other() change; ENDPROC PROC main() ${move()} ENDPROC ENDMODULE`;
    expect(extract(other, move()).targets).toHaveLength(1);
  });
});
