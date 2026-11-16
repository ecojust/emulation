import { describe, expect, it } from 'vitest';
import { analyzeRapid } from '../src/programming/languages/rapid-parser';
import { parseFanucLs } from '../src/programming/languages/fanuc-parser';
import { formatJointTargets, type JointTargetPoint } from '../src/workspace/joint-targets';
import type { JointAngles } from '../src/robot/types';

const points = (): JointTargetPoint[] => [
  { pointName: 'P004', joints: [10.12345678, -20.25, 30.5, 40, -50, -0] },
  { pointName: 'P001', joints: [-80, 70, -60, 50, -40, 30] },
];

describe('Path Joint Target snapshots', () => {
  it.each(['irb1100-4-0.475', 'irb1100-4-0.58'])('formats %s as real RAPID jointtarget data in Path order', modelId => {
    const input = points(), result = formatJointTargets(modelId, input);
    const reach = modelId.endsWith('0.475') ? '0.475' : '0.58';
    expect(result.text).toBe(`! Robot model: ABB IRB 1100-4/${reach} (${modelId})\nCONST jointtarget J_P004 := [[10.123457,-20.25,30.5,40,-50,0],[9E9,9E9,9E9,9E9,9E9,9E9]];\nCONST jointtarget J_P001 := [[-80,70,-60,50,-40,30],[9E9,9E9,9E9,9E9,9E9,9E9]];`);
    const source = `MODULE JOINTS\n${result.text}\nENDMODULE`;
    expect(analyzeRapid(source, '7.21').diagnostics.filter(item => item.severity === 'error')).toEqual([]);
    const declarations = [...result.text.matchAll(/CONST jointtarget (\w+) := (.+);/g)];
    expect(declarations.map(match => match[1])).toEqual(['J_P004', 'J_P001']);
    for (const [index, match] of declarations.entries()) {
      const [joints, external] = JSON.parse(match[2]) as number[][];
      joints.forEach((value, joint) => expect(value).toBeCloseTo(input[index].joints[joint], 6));
      expect(external).toEqual(Array(6).fill(9e9));
    }
    expect(result.notice).toContain('未执行 MoveAbsJ');
    expect(result.notice).toContain(`ABB IRB 1100-4/${reach}`);
    expect(result.text).not.toContain('MoveL');
  });

  it.each(['fanuc-crx10ia-l', 'fanuc-r2000ib-165f'])('formats %s joint positions without inventing controller frame numbers', modelId => {
    const result = formatJointTargets(modelId, points());
    expect(result.text).toContain('UF : {{UF}}, UT : {{UT}}');
    expect(result.text).not.toMatch(/CONFIG|robconf/);
    const source = `/PROG JOINTS\n/ATTR\nOWNER = MNEDITOR;\n/MN\n: END;\n${result.text}\n/END`;
    const template = parseFanucLs(source, { templateParameters: true });
    expect(template.diagnostics.filter(item => item.severity === 'error')).toEqual([]);
    expect(template.positions.map(position => position.index)).toEqual([4, 1]);
    for (const [index, position] of template.positions.entries()) {
      expect(position.groups[0].representation).toBe('joint');
      Object.entries(position.groups[0].axes).forEach(([axis, value]) => {
        expect(value.unit).toBe('deg');
        expect(value.value).toBeCloseTo(points()[index].joints[Number(axis.slice(1)) - 1], 6);
      });
    }
    expect(parseFanucLs(source).diagnostics.some(item => item.severity === 'error')).toBe(true);
    // Syntax fixture values only, never substitutes in the generated product.
    const configured = source.replaceAll('{{UF}}', '1').replaceAll('{{UT}}', '2');
    expect(parseFanucLs(configured).diagnostics.filter(item => item.severity === 'error')).toEqual([]);
    expect(result.notice).toContain('关节零位及耦合映射仍待配置');
  });

  it.each(['yaskawa-gp7', 'yaskawa-gp110'])('exports %s simulation degrees rather than fabricated pulse/JBI data', modelId => {
    const result = formatJointTargets(modelId, points());
    const value = JSON.parse(result.text);
    expect(value).toMatchObject({ format: 'emulation-joint-targets', modelId, units: 'deg', axisConvention: 'simulation-model', controllerReady: false, axisOrder: ['J1', 'J2', 'J3', 'J4', 'J5', 'J6'] });
    expect(value.points.map((point: { name: string }) => point.name)).toEqual(['P004', 'P001']);
    expect(value.points[0].joints).toEqual([10.123457, -20.25, 30.5, 40, -50, 0]);
    expect(result.text).not.toMatch(/PULSE|RCONF|\/JOB/);
    expect(result.notice).toContain('不是可导入控制器的 JBI');
  });

  it('copies and freezes snapshots without changing the source Path data', () => {
    const input = points(), before = structuredClone(input), result = formatJointTargets('irb1100-4-0.58', input);
    expect(input).toEqual(before);
    input[0].joints[0] = 99;
    expect(result.points[0].joints[0]).toBe(before[0].joints[0]);
    expect(result.text).toContain('10.123457');
    expect(Object.isFrozen(result)).toBe(true);
    expect(Object.isFrozen(result.points)).toBe(true);
    expect(Object.isFrozen(result.points[0])).toBe(true);
    expect(Object.isFrozen(result.points[0].joints)).toBe(true);
  });

  it('rejects empty, oversized, duplicate or unsafe target identifiers', () => {
    expect(() => formatJointTargets('irb1100-4-0.58', [])).toThrow('1 至 4096');
    expect(() => formatJointTargets('fanuc-crx10ia-l', Array(4097).fill(points()[0]))).toThrow('1 至 4096');
    expect(() => formatJointTargets('fanuc-crx10ia-l', Array(1))).toThrow('稳定编号');
    expect(() => formatJointTargets('irb1100-4-0.58', [points()[0], points()[0]])).toThrow('重复');
    for (const pointName of ['P000', 'P1', 'P0001', 'P100000', 'P001;Stop;', 'A001', 'P-01']) expect(() => formatJointTargets('yaskawa-gp7', [{ ...points()[0], pointName }])).toThrow('稳定编号');
  });

  it('rejects missing, sparse, nonnumeric or nonfinite joint arrays instead of filling zeroes', () => {
    for (const joints of [null, [1, 2, 3, 4, 5], [1, 2, 3, 4, 5, 6, 7], [1, 2, 3, 4, 5, NaN], [1, 2, 3, 4, 5, Infinity], [1, 2, 3, 4, 5, '6'], Array(6)]) {
      expect(() => formatJointTargets('fanuc-crx10ia-l', [{ pointName: 'P001', joints: joints as unknown as JointAngles }])).toThrow('有效的六轴');
    }
    expect(() => formatJointTargets('kuka-kr6', points())).toThrow('型号');
  });
});
