import { execFileSync } from 'node:child_process';
import { existsSync, readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { describe, expect, it } from 'vitest';
import { getConfiguration } from '../src/robot/configuration';
import { forwardKinematics, inverseKinematics, jointsWithinLimits, quaternionDistanceDeg } from '../src/robot/kinematics';
import { getRobotModel } from '../src/robot/model';
import type { FKResult, IKSolution, JointAngles, Pose, RobConf, RobotId } from '../src/robot/types';

interface ComparisonSample {
  name: string;
  pose: Pose;
  configuration: RobConf;
  emulationJoints: JointAngles;
  robotStudioJoints: JointAngles;
}

// Preserve and read the actual report, rather than regenerate a golden using our solver.
// These samples do not establish a controller calibration or continuous MoveL acceptance.
function readSamples(): ComparisonSample[] {
  const text = readFileSync(new URL('./fixtures/robotstudio-path-sample.txt', import.meta.url), 'utf8');
  const sections = text.trim().split(/^# /m);
  if (sections.length !== 4 || sections[0] !== '') throw new Error('Expected all three comparison sections');
  const headings = ['origin robtarget', 'emulation jointtarget', 'robot studio jointtarget'];
  const declarations = sections.slice(1).map((section, sectionIndex) => {
    const [heading, ...lines] = section.trim().split(/\r?\n/);
    if (heading !== headings[sectionIndex]) throw new Error(`Unexpected section ${heading}`);
    const rows = lines.filter(line => line.trim() !== '').map((line, index) => {
      const match = /^CONST (robtarget|jointtarget) (\w+) := (\[.*\]);$/.exec(line);
      const number = String(index + 1).padStart(3, '0');
      const expectedName = sectionIndex === 0 ? `P${number}` : sectionIndex === 1 ? `J_P${number}` : `J${number}`;
      const expectedType = sectionIndex === 0 ? 'robtarget' : 'jointtarget';
      if (!match || match[1] !== expectedType || match[2] !== expectedName) throw new Error(`Incomplete or reordered fixture: ${line}`);
      const value: unknown = JSON.parse(match[3]);
      const lengths = sectionIndex === 0 ? [3, 4, 4, 6] : [6, 6];
      if (!Array.isArray(value) || value.length !== lengths.length
        || value.some((row, i) => !Array.isArray(row) || row.length !== lengths[i]
          || row.some(number => typeof number !== 'number' || !Number.isFinite(number)))) {
        throw new Error(`Invalid numeric data for ${expectedName}`);
      }
      const numeric = value as number[][];
      if (numeric.at(-1)!.some(number => number !== 9e9)) throw new Error(`Unexpected external axes in ${expectedName}`);
      return numeric;
    });
    if (rows.length !== 26) throw new Error(`${heading} must contain exactly 26 declarations`);
    return rows;
  });
  return declarations[0].map((rows, i) => ({
    name: `P${String(i + 1).padStart(3, '0')}`,
    pose: { position: rows[0] as Pose['position'], orientation: rows[1] as Pose['orientation'] },
    configuration: rows[2] as RobConf,
    emulationJoints: declarations[1][i][0] as JointAngles,
    robotStudioJoints: declarations[2][i][0] as JointAngles,
  }));
}

const samples = readSamples();
const nativePath = process.env.EMULATION_NATIVE_CORE || resolve(
  process.env.CARGO_TARGET_DIR || 'target', 'debug', process.platform === 'win32' ? 'core-cli.exe' : 'core-cli',
);

function native<T>(commands: unknown[]): T[] {
  if (!existsSync(nativePath)) throw new Error(`Comparison requires the actual Rust executable: ${nativePath}. Build core-cli first.`);
  const output = execFileSync(nativePath, {
    input: commands.map(command => JSON.stringify(command)).join('\n') + '\n',
    encoding: 'utf8', maxBuffer: 24 * 1024 * 1024, timeout: 30_000,
  });
  const responses = output.trim().split('\n').map(line => JSON.parse(line));
  expect(responses).toHaveLength(commands.length);
  return responses.map(response => {
    expect(response.error).toBeUndefined();
    return response.result as T;
  });
}

function positionError(actual: Pose, expected: Pose): number {
  return Math.hypot(...actual.position.map((value, i) => value - expected.position[i]));
}

function sameConfiguration(actual: RobConf, expected: RobConf): boolean {
  return actual.every((value, i) => value === expected[i]);
}

const variants: RobotId[] = ['irb1100-4-0.58', 'irb1100-4-0.475'];

describe('reported RobotStudio comparison — distinct IRB1100 variants', () => {
  it('keeps all 26 complete, ordered input targets and both joint arrays', () => {
    expect(samples).toHaveLength(26);
    expect(samples[0].name).toBe('P001');
    expect(samples[25].name).toBe('P026');
    expect(samples.every(sample => sample.pose.orientation.join(',') === '0.5,0,0.866025404,0')).toBe(true);
  });

  it.each(variants)('%s reproduces the variant-specific FK residuals in native and reference engines', modelId => {
    const model = getRobotModel(modelId);
    const commands = samples.flatMap(sample => [sample.emulationJoints, sample.robotStudioJoints]
      .map(joints => ({ op: 'fk', modelId, joints })));
    const results = native<FKResult>(commands);
    samples.forEach((sample, i) => {
      const emulation = results[i * 2];
      const robotStudio = results[i * 2 + 1];
      [sample.emulationJoints, sample.robotStudioJoints].forEach((joints, j) => {
        const reference = forwardKinematics(model, joints);
        const actual = results[i * 2 + j];
        expect(positionError(actual.pose, reference.pose), sample.name).toBeLessThan(1e-8);
        expect(quaternionDistanceDeg(actual.pose.orientation, reference.pose.orientation), sample.name).toBeLessThan(1e-5);
      });
      if (modelId === 'irb1100-4-0.58') {
        // Positions in the report are rounded to three decimal places.
        expect(positionError(emulation.pose, sample.pose), sample.name).toBeLessThan(0.001);
        expect(quaternionDistanceDeg(emulation.pose.orientation, sample.pose.orientation), sample.name).toBeLessThan(1e-5);
        expect(positionError(robotStudio.pose, sample.pose), sample.name).toBeGreaterThan(75);
      } else {
        expect(positionError(emulation.pose, sample.pose), sample.name).toBeGreaterThan(60);
        // Observed report residuals: max 0.569421 mm / 0.015567 degrees on the short arm.
        // These bounds identify the closer variant; they are NOT solver tolerances or
        // calibrated controller goldens. Acquisition settings were not supplied.
        expect(positionError(robotStudio.pose, sample.pose), sample.name).toBeLessThan(0.6);
        expect(positionError(robotStudio.pose, sample.pose), sample.name).toBeGreaterThan(0.01);
        expect(quaternionDistanceDeg(robotStudio.pose.orientation, sample.pose.orientation), sample.name).toBeLessThan(0.02);
      }
    });
  });

  it.each(variants)('%s solves the exact target pose without accepting another variant’s configuration', modelId => {
    const model = getRobotModel(modelId);
    const seedFor = (sample: ComparisonSample) => modelId === 'irb1100-4-0.58' ? sample.emulationJoints : sample.robotStudioJoints;
    const candidates = native<IKSolution[]>(samples.map(sample => ({ op: 'ik', modelId, pose: sample.pose, seed: seedFor(sample) })));
    candidates.forEach((solutions, i) => expect(solutions.length, samples[i].name).toBeGreaterThan(0));
    const verified = native<FKResult>(candidates.map(solutions => ({ op: 'fk', modelId, joints: solutions[0].joints })));
    const unavailable: string[] = [];
    samples.forEach((sample, i) => {
      const reference = inverseKinematics(model, sample.pose, seedFor(sample));
      const solutions = candidates[i];
      expect(solutions.length, sample.name).toBe(reference.length);
      for (const solution of solutions) {
        const match = reference.find(candidate => candidate.joints.every((value, axis) => Math.abs(value - solution.joints[axis]) < 1e-5));
        expect(match, sample.name).toBeDefined();
        expect(solution.configuration, sample.name).toEqual(match!.configuration);
        expect(jointsWithinLimits(model, solution.joints), sample.name).toBe(true);
      }
      // Exact IK remains much stricter than the observational RobotStudio residuals above.
      expect(positionError(verified[i].pose, sample.pose), sample.name).toBeLessThan(1e-6);
      expect(quaternionDistanceDeg(verified[i].pose.orientation, sample.pose.orientation), sample.name).toBeLessThan(1e-4);
      expect(getConfiguration(model, solutions[0].joints, verified[i]).configuration).toEqual(solutions[0].configuration);
      if (!solutions.some(solution => sameConfiguration(solution.configuration, sample.configuration))) unavailable.push(sample.name);
    });
    expect(unavailable).toEqual(modelId === 'irb1100-4-0.58' ? [] : ['P024', 'P025']);
  });
});
