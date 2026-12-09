import { describe, expect, it } from 'vitest';
import { validateGrindingDiagnostics, validateGrindingRequest } from '../src/robot/grinding-validation';
import type { GrindingDiagnosticCandidate, GrindingDiagnostics, GrindingRequest } from '../src/robot/grinding-types';
import { identityPose } from '../src/workspace/frame-graph';

function fixture() {
  const candidate = (targetIndex: number): GrindingDiagnosticCandidate => ({ targetIndex, candidateIndex: targetIndex + 2, rollDeg: 0,
    pose: { position: [400 + targetIndex, 0, 500], orientation: [1, 0, 0, 0] }, joints: [0, 20, -30, 0, 40, 0], configuration: [0, 0, 0, 0] });
  const from = candidate(0), to = candidate(1);
  const request: GrindingRequest = { robot: { kind: 'abb', modelId: 'irb1100-4-0.58' }, basePose: identityPose(), toolPose: identityPose(),
    startJoints: from.joints, toolRadiusMm: 0, clearanceMm: 0, speedMmPerSecond: 50, zones: [],
    targets: [from.pose, to.pose], autoAdjust: true, autoStrategy: 'backtracking' };
  const trace: GrindingDiagnostics = { version: 1, mode: 'auto', autoStrategy: 'backtracking', basePose: identityPose(), clearanceMm: 0,
    checkedIntervals: 2, ikCalls: 2, droppedEvents: 0,
    targets: [from, to].map(point => ({ targetIndex: point.targetIndex, position: point.pose.position, attempts: 1, ikSolutions: 1, accepted: 1, rejected: 0 })),
    events: [{ stage: 'connection', outcome: 'info', code: 'connection_attempt', message: '尝试连接', targetIndex: 1, fromTargetIndex: 0, fromCandidate: from, toCandidate: to }] };
  return { request: structuredClone(request), trace: structuredClone(trace) };
}

describe('planning strategy and endpoint log validation', () => {
  it('accepts both explicit automatic strategies and the old default', () => {
    const { request, trace } = fixture();
    expect(validateGrindingRequest(request).autoStrategy).toBe('backtracking');
    expect(() => validateGrindingDiagnostics(trace, request)).not.toThrow();
    request.autoStrategy = 'global'; trace.autoStrategy = 'global';
    expect(validateGrindingRequest(request).autoStrategy).toBe('global');
    expect(() => validateGrindingDiagnostics(trace, request)).not.toThrow();
    delete request.autoStrategy;
    expect(validateGrindingRequest(request).autoStrategy).toBeUndefined();
    expect(() => validateGrindingDiagnostics(trace, request)).not.toThrow();
  });

  it('rejects unknown or fixed-mode strategy choices', () => {
    const { request } = fixture();
    expect(() => validateGrindingRequest({ ...request, autoStrategy: 'greedy' as 'global' })).toThrow('方案无效');
    for (const autoStrategy of ['global', 'backtracking'] as const) expect(() => validateGrindingRequest({ ...request, autoAdjust: false, autoStrategy })).toThrow('方案无效');
  });

  it.each([
    ['wrong strategy', (trace: GrindingDiagnostics) => { trace.autoStrategy = 'global'; }],
    ['missing explicit strategy', (trace: GrindingDiagnostics) => { delete trace.autoStrategy; }],
    ['missing base for candidates', (trace: GrindingDiagnostics) => { delete trace.basePose; }],
    ['wrong base', (trace: GrindingDiagnostics) => { trace.basePose!.position[0] += 1; }],
    ['nonunit candidate orientation', (trace: GrindingDiagnostics) => { trace.events[0].toCandidate!.pose.orientation = [2, 0, 0, 0]; }],
    ['wrong target reference', (trace: GrindingDiagnostics) => { trace.events[0].toCandidate!.targetIndex = 0; }],
    ['out of range source', (trace: GrindingDiagnostics) => { trace.events[0].fromCandidate!.targetIndex = 2; }],
    ['wrong world position', (trace: GrindingDiagnostics) => { trace.events[0].toCandidate!.pose.position[0] += .1; }],
    ['negative candidate', (trace: GrindingDiagnostics) => { trace.events[0].toCandidate!.candidateIndex = -1; }],
    ['fractional candidate', (trace: GrindingDiagnostics) => { trace.events[0].toCandidate!.candidateIndex = .5; }],
    ['invalid joints', (trace: GrindingDiagnostics) => { trace.events[0].fromCandidate!.joints[0] = NaN; }],
    ['invalid configuration', (trace: GrindingDiagnostics) => { trace.events[0].toCandidate!.configuration[3] = .5; }],
    ['out of range roll', (trace: GrindingDiagnostics) => { trace.events[0].toCandidate!.rollDeg = 181; }],
    ['null candidate', (trace: GrindingDiagnostics) => { trace.events[0].toCandidate = null as unknown as GrindingDiagnosticCandidate; }],
  ])('rejects %s before displaying its robtarget', (_, mutate) => {
    const { request, trace } = fixture(); mutate(trace);
    expect(() => validateGrindingDiagnostics(trace, request)).toThrow();
  });
});
