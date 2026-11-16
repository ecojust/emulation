import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import { formatAbbNumber, serializeAbbJoints, serializeAbbPose } from '../src/robot/abb-rapid-values';
import type { JointAngles, Pose } from '../src/robot/types';
import { formatJointTargets } from '../src/workspace/joint-targets';
import { formatProgramPoint, renderProgramTemplate, type ProgramTemplatePoint } from '../src/workspace/program-templates';

const p007: Pose = { position: [399.047, 104.44, 450.658], orientation: [0.5, 0, 0.866025404, 0] };
const emulationJoints: JointAngles = [16.906127, 16.777565, 7.127164, -64.273431, 16.233631, 71.99145];

describe('ABB emitted numbers and controller interpretation', () => {
  it('reproduces the stored input values in the external RobotStudio P007 report', () => {
    const source = readFileSync(new URL('./fixtures/robotstudio-roundtrip-p007.txt', import.meta.url), 'utf8');
    const fields = new Map(source.trim().split(/\r?\n/).map(line => {
      const offset = line.indexOf('=');
      return [line.slice(0, offset), line.slice(offset + 1)];
    }));
    const field = (name: string) => Number(fields.get(name));
    const { literal, controllerPose } = serializeAbbPose(p007, 3);
    expect(literal).toBe('[[399.047,104.44,450.658],[0.5,0,0.866025404,0]]');
    for (const [index, axis] of ['x', 'y', 'z'].entries()) {
      expect(controllerPose.position[index]).toBeCloseTo(field(`DiagInput.trans.${axis}`), 10);
    }
    const controllerQuaternion = [1, 2, 3, 4].map(axis => field(`DiagInput.rot.q${axis}`));
    const length = Math.hypot(...controllerQuaternion);
    controllerPose.orientation.forEach((value, index) => expect(value).toBeCloseTo(controllerQuaternion[index] / length, 14));
    const { controllerJoints } = serializeAbbJoints(emulationJoints);
    controllerJoints.forEach((value, index) => expect(value).toBeCloseTo(field(`DiagEmuJoints.robax.rax_${index + 1}`), 10));
  });

  it('interprets the emitted decimal precision before converting to controller num', () => {
    const input: Pose = { position: [1.234499999, -0.0000004, 345.678912345], orientation: [0.5, 0.5, 0.5, 0.5] };
    const original = structuredClone(input), target = serializeAbbPose(input, 3), frame = serializeAbbPose(input, 6);
    expect(target.literal).toBe('[[1.234,0,345.679],[0.5,0.5,0.5,0.5]]');
    expect(frame.literal).toBe('[[1.2345,0,345.678912],[0.5,0.5,0.5,0.5]]');
    expect(target.controllerPose.position[0]).toBe(Math.fround(1.234));
    expect(target.controllerPose.position[0]).not.toBe(Math.fround(input.position[0]));
    expect(frame.controllerPose.position[0]).toBe(Math.fround(1.2345));
    expect(input).toEqual(original);
    target.controllerPose.position[0] = 99;
    expect(input).toEqual(original);
    expect(formatAbbNumber(-0, 6)).toBe('0');
  });

  it('uses the same pose and joint literals in actual ABB templates without changing configurations or turns', () => {
    const point: ProgramTemplatePoint = { pointName: 'P007', pose: p007, joints: emulationJoints, configuration: [0, -1, 0, 0], speedMmPerSecond: 100 };
    const frame: Pose = { position: [12.3456789, -23.4567891, 34.5678912], orientation: [0.5, 0.5, 0.5, 0.5] };
    const frameLiteral = serializeAbbPose(frame, 6).literal;
    const output = renderProgramTemplate('irb1100-4-0.58', [point], 'EMULATE', { toolPose: frame, referencePose: frame });
    expect(formatProgramPoint('irb1100-4-0.58', point).declaration).toBe('CONST robtarget P007 := [[399.047,104.44,450.658],[0.5,0,0.866025404,0],[0,-1,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];');
    expect(output.code).toContain(`PERS tooldata SimTool := [TRUE,${frameLiteral},`);
    expect(output.code).toContain(`PERS wobjdata SimFrame := [FALSE,TRUE,"",${frameLiteral},`);
    const joints: JointAngles = [-360, 90, 0, -0, 180, 340.1234567], original = [...joints];
    const serialized = serializeAbbJoints(joints);
    expect(serialized.literal).toBe('[-360,90,0,0,180,340.123457]');
    expect(serialized.controllerJoints[0]).toBe(-360);
    expect(serialized.controllerJoints[5]).toBe(Math.fround(340.123457));
    expect(formatJointTargets('irb1100-4-0.58', [{ pointName: 'P007', joints }]).text)
      .toContain(`CONST jointtarget J_P007 := [${serialized.literal},[9E9,9E9,9E9,9E9,9E9,9E9]];`);
    expect(joints).toEqual(original);
  });

  it('rejects invalid numeric data and controller num overflow', () => {
    expect(() => formatAbbNumber(NaN, 3)).toThrow('有限');
    expect(() => serializeAbbPose({ ...p007, position: Array(3) as Pose['position'] }, 3)).toThrow('有限');
    expect(() => serializeAbbPose({ ...p007, orientation: [2, 0, 0, 0] }, 3)).toThrow('四元数');
    expect(() => serializeAbbPose({ ...p007, position: [1e40, 0, 0] }, 3)).toThrow('num');
    expect(() => serializeAbbJoints(Array(6) as JointAngles)).toThrow('有限');
    expect(() => serializeAbbJoints([0, 0, 0, 0, 0, Infinity])).toThrow('有限');
    expect(() => serializeAbbJoints([0, 0, 0, 0, 0, 1e40])).toThrow('num');
  });
});
