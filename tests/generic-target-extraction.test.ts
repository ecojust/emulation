import { describe, expect, it } from 'vitest';
import { extractFanucTargets, extractInformTargets } from '../src/programming/generic-target-extraction';
import type { SourceTargetSelection } from '../src/programming/target-extraction-types';
import { quaternionDistanceDeg } from '../src/robot/kinematics';
import { eulerZYXToQuaternion } from '../src/robot/rapid';
import { renderProgramTemplate, type ProgramTemplatePoint } from '../src/workspace/program-templates';

const point = (number = 1): ProgramTemplatePoint => ({ pointName: `P${String(number).padStart(3, '0')}`, pose: { position: [100 + number, -20, 300], orientation: eulerZYXToQuaternion([30, 20, 10]) }, joints: [number, 20, -30, 40, -50, 60], configuration: null, speedMmPerSecond: 125 });
const fanuc = (count = 2) => renderProgramTemplate('fanuc-crx10ia-l', Array.from({ length: count }, (_, i) => point(i + 1))).code;
const inform = (count = 2) => renderProgramTemplate('yaskawa-gp7', Array.from({ length: count }, (_, i) => point(i + 1))).code;
const whole = (source: string): SourceTargetSelection => ({ source, from: 0, to: source.length, defaultSpeedMmPerSecond: 80 });
function select(source: string, text: string): SourceTargetSelection {
  const from = source.indexOf(text);
  expect(from).toBeGreaterThanOrEqual(0);
  return { ...whole(source), from, to: from + text.length };
}
const externalFanuc = () => fanuc().replace('"SIM TEMPLATE"', '"EXTERNAL"').replaceAll('{{UF}}', '2').replaceAll('{{UT}}', '3');
const externalInform = () => inform().replace('///COMM SIMULATION TEMPLATE', '///COMM EXTERNAL').replaceAll('{{TOOL}}', '0').replace(/\{\{RCONF_P\d+\}\}/g, Array(24).fill(0).join(','));
const cartesianPosition = (index = 1) => `P[${index}]{\nGP1:\nUF:2, UT:3, CONFIG:'N U T, 0, 0, 0',\nX=101mm,Y=-20mm,Z=300mm,W=10deg,P=20deg,R=30deg\n};`;

describe('FANUC source selection target extraction', () => {
  it('reads real generated LS in motion order without duplicating selected POS definitions', () => {
    const source = fanuc(), before = source;
    const result = extractFanucTargets(whole(source));
    expect(result.brand).toBe('FANUC');
    expect(result.targets.map(target => target.name)).toEqual(['P[1]', 'P[2]']);
    expect(result.targets[0].joints).toEqual(point().joints);
    expect(result.targets[0].pose).toBeNull();
    expect(result.targets[0].configuration).toBeNull();
    expect(result.targets[0].speedMmPerSecond).toBe(125);
    expect(result.targets[0].reference.pose).toEqual({ position: [0, 0, 0], orientation: [1, 0, 0, 0] });
    expect(result.targets[0].tool).toEqual({ name: 'UT {{UT}}', pose: null });
    expect(result.requiresJointMapping).toBe(false);
    expect(source).toBe(before);
  });

  it('resolves selected references from the complete module and preserves repeated motion order', () => {
    const source = fanuc().replace(/\s+5:L P\[1\] 125mm\/sec FINE ;\n\s+6:L P\[2\] 125mm\/sec FINE ;/, '\n : L P[2] 90mm/sec FINE;\n : J P[1] 25% CNT20;\n : L P[2] 100mm/sec CNT50;');
    const text = 'L P[2] 90mm/sec FINE;\n : J P[1] 25% CNT20;\n : L P[2] 100mm/sec CNT50;';
    const result = extractFanucTargets(select(source, text));
    expect(result.targets.map(target => target.name)).toEqual(['P[2]', 'P[1]', 'P[2]']);
    expect(result.targets.map(target => target.speedMmPerSecond)).toEqual([90, 80, 100]);
    expect(result.notices.some(notice => notice.includes('百分比'))).toBe(true);
    expect(source.slice(result.targets[0].from, result.targets[0].to)).toBe('L P[2] 90mm/sec FINE;');
  });

  it('extracts complete joint POS records with default Path speed and checks external mapping explicitly', () => {
    const source = externalFanuc(), start = source.indexOf('P[2]{'), end = source.indexOf('};', start) + 2;
    const result = extractFanucTargets({ ...whole(source), from: start, to: end });
    expect(result.targets).toHaveLength(1);
    expect(result.targets[0].name).toBe('P[2]');
    expect(result.targets[0].joints).toEqual(point(2).joints);
    expect(result.targets[0].speedMmPerSecond).toBe(80);
    expect(result.requiresJointMapping).toBe(true);
    expect(result.targets[0].tool).toEqual({ name: 'UT 3', pose: null });
  });

  it('extracts Cartesian W/P/R through the real position parser without fabricating CONFIG', () => {
    const source = externalFanuc().replace(/P\[1\]\{[\s\S]*?\};/, cartesianPosition());
    const result = extractFanucTargets(select(source, 'L P[1] 125mm/sec FINE ;'));
    expect(result.targets[0].pose?.position).toEqual([101, -20, 300]);
    expect(quaternionDistanceDeg(result.targets[0].pose!.orientation, point().pose.orientation)).toBeLessThan(1e-7);
    expect(result.targets[0].reference).toEqual({ name: 'UF 2', pose: null });
    expect(result.targets[0].configuration).toBeNull();
    expect(result.targets[0].joints).toBeNull();
    expect(result.requiresJointMapping).toBe(false);
    expect(result.notices.some(notice => notice.includes('CONFIG'))).toBe(true);
  });

  it('does not mistake comments or quoted MESSAGE text for a selected movement', () => {
    const source = fanuc().replace('/MN\n', '/MN\n : ! L P[1] 100mm/sec FINE;\n : MESSAGE["L P[2]"];\n');
    expect(() => extractFanucTargets(select(source, '! L P[1] 100mm/sec FINE;'))).toThrow('没有可提取');
    expect(() => extractFanucTargets(select(source, 'MESSAGE["L P[2]"];'))).toThrow('只能提取');
  });

  it('keeps UTF-16 ranges in BOM/CRLF source following Unicode comments', () => {
    const source = ('\uFEFF' + fanuc().replace('/MN\n', '/MN\n : ! 🦾示教;\n')).replaceAll('\n', '\r\n');
    const result = extractFanucTargets(select(source, 'L P[2] 125mm/sec FINE ;'));
    expect(result.targets[0].from).toBe(source.indexOf('L P[2]'));
    expect(source.slice(result.targets[0].from, result.targets[0].to)).toBe('L P[2] 125mm/sec FINE ;');
    expect(source.charCodeAt(0)).toBe(0xfeff);
  });

  it.each([
    ['L P[1] 125mm/sec FINE ;', 'L PR[1] 125mm/sec FINE ;'],
    ['L P[1] 125mm/sec FINE ;', 'L P[R[1]] 125mm/sec FINE ;'],
    ['L P[1] 125mm/sec FINE ;', 'L P[1] R[1]mm/sec FINE ;'],
    ['L P[1] 125mm/sec FINE ;', 'L P[1] 125mm/sec FINE Offset,PR[1] ;'],
    ['L P[1] 125mm/sec FINE ;', 'L P[1] 125mm/sec FINE Tool_Offset,PR[1] ;'],
    ['L P[1] 125mm/sec FINE ;', 'CALL OTHER ;'],
    ['L P[1] 125mm/sec FINE ;', 'L P[1] 2500mm/sec FINE ;'],
    ['J6=60 deg', 'J6=*** deg'],
    ['J6=60 deg', 'J6=60 mm'],
    ['J6=60 deg', 'J6=60 deg,E1=10 mm'],
    ['GP1:', 'GP2:'],
    ['J6=60 deg', 'J6=60 deg\n GP2: UF:0,UT:0,J1=0deg'],
  ])('rejects unsupported/dynamic target semantics %s → %s', (before, after) => {
    const source = fanuc().replace(before, after);
    expect(source).not.toBe(fanuc());
    expect(() => extractFanucTargets(whole(source))).toThrow();
  });

  it('rejects incomplete selections rather than broadening them to unselected statements or targets', () => {
    const source = fanuc();
    for (const text of ['L P[1] 125mm/sec FINE', 'P[1] 125mm/sec FINE ;', 'J2=20 deg, J3=-30 deg']) expect(() => extractFanucTargets(select(source, text))).toThrow('完整选择');
  });

  it('rejects missing and duplicate point definitions, unmarked placeholders and missing module termination', () => {
    expect(() => extractFanucTargets(whole(fanuc().replace('L P[1]', 'L P[99]')))).toThrow('没有 P[99]');
    expect(() => extractFanucTargets(whole(fanuc().replaceAll('P[2]', 'P[1]')))).toThrow('重复');
    expect(() => extractFanucTargets(whole(fanuc().replace('"SIM TEMPLATE"', '"EXTERNAL"')))).toThrow('语法错误');
    expect(() => extractFanucTargets(whole(fanuc().replace('/END', '')))).toThrow('/END');
  });

  it.each([' : !note\n/END\n;', ' : MESSAGE["\n/END\n"];'])('does not accept a fake END section inside a comment or string: %s', fake => {
    const source = fanuc().replace('/MN\n', `/MN\n${fake}\n`).replace(/\n\/END$/, '');
    expect(() => extractFanucTargets(select(source, 'L P[1] 125mm/sec FINE ;'))).toThrow('/END');
    expect(extractFanucTargets(select(source + '\n/END', 'L P[1] 125mm/sec FINE ;')).targets).toHaveLength(1);
  });

  it.each(['UFRAME_NUM=2', 'UTOOL_NUM=3', 'UFRAME_NUM[GP1]=R[1]', 'IF (DI[1]=ON),UTOOL_NUM=3', 'UFRAME[2]=PR[1]', 'UTOOL[3]=PR[1]'])('rejects a selected motion after runtime frame/tool assignment %s while allowing static POS extraction', setter => {
    const source = externalFanuc().replace('/MN\n', `/MN\n : ${setter};\n`);
    expect(() => extractFanucTargets(select(source, 'L P[1] 125mm/sec FINE ;'))).toThrow('静态 /POS');
    const start = source.indexOf('P[1]{'), end = source.indexOf('};', start) + 2;
    const result = extractFanucTargets({ ...whole(source), from: start, to: end });
    expect(result.targets).toHaveLength(1);
    expect(result.notices.some(notice => notice.includes('静态 /POS'))).toBe(true);
  });

  it('does not reject independent PR assignments, setter names in comments, or later frame setters', () => {
    const source = externalFanuc().replace('/MN\n', '/MN\n : PR[1]=LPOS;\n : ! UTOOL_NUM=3;\n')
      .replace('L P[2] 125mm/sec FINE ;', 'L P[2] 125mm/sec FINE ;\n : UTOOL_NUM=3;');
    expect(extractFanucTargets(select(source, 'L P[1] 125mm/sec FINE ;')).targets).toHaveLength(1);
    expect(extractFanucTargets(select(source, 'L P[2] 125mm/sec FINE ;')).targets).toHaveLength(1);
  });

  it('enforces a bounded 256-target extraction without modifying or deduplicating source', () => {
    expect(extractFanucTargets(whole(fanuc(256))).targets).toHaveLength(256);
    expect(() => extractFanucTargets(whole(fanuc(257)))).toThrow('最多提取 256');
  });
});

describe('Yaskawa source selection target extraction', () => {
  it('reads generated Cartesian target motions in order and exposes unresolved tool mapping', () => {
    const source = inform(), result = extractInformTargets(whole(source));
    expect(result.brand).toBe('Yaskawa');
    expect(result.targets.map(target => target.name)).toEqual(['C00000', 'C00001']);
    expect(result.targets[0].pose?.position).toEqual(point().pose.position);
    expect(quaternionDistanceDeg(result.targets[0].pose!.orientation, point().pose.orientation)).toBeLessThan(1e-7);
    expect(result.targets[0].tool).toEqual({ name: 'TOOL {{TOOL}}', pose: null });
    expect(result.targets[0].reference.pose).toEqual({ position: [0, 0, 0], orientation: [1, 0, 0, 0] });
    expect(result.targets[0].configuration).toBeNull();
    expect(result.targets[0].joints).toBeNull();
    expect(result.requiresJointMapping).toBe(false);
    expect(result.notices.some(notice => notice.includes('RCONF'))).toBe(true);
  });

  it('uses complete module records for selected MOVL/MOVJ and preserves duplicates', () => {
    const source = inform().replace('MOVL C00000 V=125\nMOVL C00001 V=125', 'MOVL C00001 V=120 PL=1\nMOVJ C00000 VJ=20\nMOVL C00001 V=130');
    const result = extractInformTargets(select(source, 'MOVL C00001 V=120 PL=1\nMOVJ C00000 VJ=20\nMOVL C00001 V=130'));
    expect(result.targets.map(target => target.name)).toEqual(['C00001', 'C00000', 'C00001']);
    expect(result.targets.map(target => target.speedMmPerSecond)).toEqual([120, 80, 130]);
    expect(result.notices.some(notice => notice.includes('百分比'))).toBe(true);
  });

  it('extracts selected definitions and associates per-record TOOL metadata including unknown slot zero', () => {
    const source = externalInform().replace('///RCONF 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0\nC00001', '///TOOL 2\n///RCONF 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0\nC00001');
    const definitions = source.slice(source.indexOf('C00000='), source.indexOf('//INST'));
    const result = extractInformTargets(select(source, definitions));
    expect(result.targets.map(target => target.tool)).toEqual([{ name: 'TOOL 0', pose: null }, { name: 'TOOL 2', pose: null }]);
    expect(result.targets.every(target => target.speedMmPerSecond === 80)).toBe(true);
  });

  it('ignores commented fake records and preserves BOM/CRLF Unicode source offsets', () => {
    const source = ('\uFEFF' + inform().replace('NOP\n', "'🦾 MOVL C99999 V=10\nNOP\n")).replaceAll('\n', '\r\n');
    const result = extractInformTargets(select(source, 'MOVL C00001 V=125'));
    expect(result.targets[0].from).toBe(source.indexOf('MOVL C00001 V=125'));
    expect(source.slice(result.targets[0].from, result.targets[0].to)).toBe('MOVL C00001 V=125');
    expect(() => extractInformTargets(select(source, "'🦾 MOVL C99999 V=10"))).toThrow('没有可提取');
  });

  it.each([
    ['///POSTYPE BASE', '///POSTYPE USER'],
    ['///RECTAN', '///PULSE'],
    ['101,-20,300,10,20,30', '101,-20,300,10,20,30,40'],
    ['MOVL C00000 V=125', 'MOVL P001 V=125'],
    ['MOVL C00000 V=125', 'MOVL C00000 V=I001'],
    ['MOVL C00000 V=125', 'MOVL C00000 V=125 +SFT P001'],
    ['MOVL C00000 V=125', 'MOVL C00000 V=2500'],
    ['MOVL C00000 V=125', 'CALL JOB:OTHER'],
    ['///GROUP1 RB1', '///GROUP1 RB1,ST1'],
    ['///GROUP1 RB1', '///GROUP1 RB2'],
    ['C00000=101,-20,300,10,20,30', 'C00000=1e999,-20,300,10,20,30'],
  ])('rejects unsupported/dynamic JBI semantics %s → %s', (before, after) => {
    const source = inform().replace(before, after);
    expect(source).not.toBe(inform());
    expect(() => extractInformTargets(whole(source))).toThrow();
  });

  it('rejects preceding runtime shifts even when only the following movement is selected', () => {
    const source = inform().replace('NOP\n', 'NOP\nSFTON P001 BF\n');
    expect(() => extractInformTargets(select(source, 'MOVL C00000 V=125'))).toThrow('SFTON');
  });

  it('rejects a partial selected line and missing, duplicate or unconfigured external metadata', () => {
    expect(() => extractInformTargets(select(inform(), 'MOVL C00000 V=12'))).toThrow('完整选择');
    expect(() => extractInformTargets(whole(inform().replace('MOVL C00000', 'MOVL C00099')))).toThrow();
    expect(() => extractInformTargets(whole(inform().replaceAll('C00001', 'C00000')))).toThrow('重复');
    expect(() => extractInformTargets(whole(inform().replace('///COMM SIMULATION TEMPLATE', '///COMM EXTERNAL')))).toThrow('语法错误');
    expect(() => extractInformTargets(whole(externalInform().replace('///TOOL 0\n', '')))).toThrow('TOOL');
    expect(() => extractInformTargets(whole(externalInform().replace(/\/\/\/RCONF[^\n]*\n/g, '')))).toThrow('RCONF');
  });

  it('enforces a bounded 256-target extraction through actual JBI syntax analysis', () => {
    expect(extractInformTargets(whole(inform(256))).targets).toHaveLength(256);
    expect(() => extractInformTargets(whole(inform(257)))).toThrow('最多提取 256');
  });
});

describe('selection extraction input boundaries', () => {
  it.each([extractFanucTargets, extractInformTargets])('rejects invalid ranges, source size and default speeds', extract => {
    const source = extract === extractFanucTargets ? fanuc() : inform();
    for (const patch of [{ from: -1 }, { from: 0.5 }, { from: 5, to: 1 }, { to: source.length + 1 }, { to: 0 }, { defaultSpeedMmPerSecond: 0 }, { defaultSpeedMmPerSecond: NaN }, { defaultSpeedMmPerSecond: 2001 }]) expect(() => extract({ ...whole(source), ...patch })).toThrow();
    const oversized = '中'.repeat(350_000);
    expect(() => extract(whole(oversized))).toThrow('1 MiB');
  });
});
