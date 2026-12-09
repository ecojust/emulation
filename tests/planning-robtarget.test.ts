import { describe, expect, it } from 'vitest';
import { quaternionDistanceDeg } from '../src/robot/kinematics';
import { parseRobtarget } from '../src/robot/rapid';
import type { GrindingDiagnosticCandidate, GrindingDiagnostics } from '../src/robot/grinding-types';
import type { Pose } from '../src/robot/types';
import { composePose, identityPose } from '../src/workspace/frame-graph';
import { diagnosticRobtarget, diagnosticsWithRobtargets } from '../src/workspace/planning-robtarget';

function candidate(pose: Pose, targetIndex = 0): GrindingDiagnosticCandidate {
  return { targetIndex, candidateIndex: 3, rollDeg: 15, pose, joints: [10, 20, -30, 40, 50, 370], configuration: [0, 0, 4, 0] };
}
function closePose(actual: Pose, expected: Pose) {
  actual.position.forEach((value, i) => expect(value).toBeCloseTo(expected.position[i], 5));
  expect(quaternionDistanceDeg(actual.orientation, expected.orientation)).toBeLessThan(0.00001);
}

describe('planning diagnostic robtargets', () => {
  it('converts world TCP to the translated and rotated robot base exactly once', () => {
    const base: Pose = { position: [1000, -300, 200], orientation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2] };
    const flange: Pose = { position: [312.345678, -21.456789, 455.567891], orientation: [.5, .5, .5, .5] };
    const tool: Pose = { position: [18, -9, 77], orientation: [Math.SQRT1_2, Math.SQRT1_2, 0, 0] };
    const baseTcp = composePose(flange, tool), worldTcp = composePose(base, baseTcp);
    const point = candidate(worldTcp), original = structuredClone(point);
    const literal = diagnosticRobtarget(point, base), parsed = parseRobtarget(literal);
    closePose(parsed.pose, baseTcp);
    expect(Math.hypot(...parsed.pose.position.map((v, i) => v - flange.position[i]))).toBeGreaterThan(50);
    expect(parsed.configuration).toEqual(point.configuration);
    expect(parsed.externalAxes).toEqual(Array(6).fill(9e9));
    expect(point).toEqual(original);
  });

  it('keeps both full-precision endpoint snapshots and adds readable literals to exported movement logs', () => {
    const base: Pose = { position: [-200, 300, 100], orientation: [.5, .5, .5, .5] };
    const from = candidate(composePose(base, { position: [400.123456789, -8, 500], orientation: [1, 0, 0, 0] }));
    const to = candidate(composePose(base, { position: [401.987654321, -7, 500], orientation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2] }), 1);
    const trace: GrindingDiagnostics = { version: 1, mode: 'auto', autoStrategy: 'backtracking', basePose: base,
      clearanceMm: 2, checkedIntervals: 12, ikCalls: 2, droppedEvents: 0,
      targets: [from, to].map(point => ({ targetIndex: point.targetIndex, position: point.pose.position, attempts: 1, ikSolutions: 1, accepted: 1, rejected: 0 })),
      events: [{ stage: 'connection', outcome: 'rejected', code: 'collision', message: '连接失败', targetIndex: 1, fromTargetIndex: 0, fromCandidate: from, toCandidate: to }] };
    const original = structuredClone(trace), exported = JSON.parse(JSON.stringify(diagnosticsWithRobtargets(trace)));
    expect(trace).toEqual(original);
    expect(exported.events[0].fromCandidate).toEqual(from);
    expect(exported.events[0].toCandidate).toEqual(to);
    expect(parseRobtarget(exported.events[0].fromRobtarget).pose.position).toEqual([400.123457, -8, 500]);
    expect(parseRobtarget(exported.events[0].toRobtarget).pose.position).toEqual([401.987654, -7, 500]);
    expect(exported.events[0].outcome).toBe('rejected');
  });

  it('does not invent a base transform for old reports and preserves single candidate selection events', () => {
    const point = candidate({ position: [1, 2, 3], orientation: [1, 0, 0, 0] });
    const trace: GrindingDiagnostics = { version: 1, mode: 'auto', clearanceMm: 0, checkedIntervals: 1, ikCalls: 1, droppedEvents: 0,
      targets: [{ targetIndex: 0, position: point.pose.position, attempts: 1, ikSolutions: 1, accepted: 1, rejected: 0 }],
      events: [{ stage: 'search', outcome: 'info', code: 'select_first', message: '选择首点', targetIndex: 0, toCandidate: point }] };
    expect(diagnosticsWithRobtargets(trace)).toBe(trace);
    const exported = JSON.parse(JSON.stringify(diagnosticsWithRobtargets({ ...trace, basePose: identityPose() })));
    expect(exported.events[0]).not.toHaveProperty('fromRobtarget');
    expect(parseRobtarget(exported.events[0].toRobtarget).pose).toEqual(point.pose);
  });
});
