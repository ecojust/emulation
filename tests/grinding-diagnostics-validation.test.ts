import { describe, expect, it } from 'vitest';
import type { GrindingDiagnostics, GrindingFailure, GrindingRequest } from '../src/robot/grinding-types';
import { validateGrindingDiagnostics, validateGrindingResult } from '../src/robot/grinding-validation';

function fixture(): { request: GrindingRequest; result: GrindingFailure } {
  const request: GrindingRequest = {
    robot: { kind: 'abb', modelId: 'irb1100-4-0.58' },
    basePose: { position: [0, 0, 0], orientation: [1, 0, 0, 0] },
    toolPose: { position: [0, 0, 0], orientation: [1, 0, 0, 0] },
    startJoints: [0, 20, -30, 0, 40, 0], toolRadiusMm: 1,
    targets: [{ position: [400, 0, 500], orientation: [1, 0, 0, 0] }],
    clearanceMm: 5, speedMmPerSecond: 100, autoAdjust: true,
    zones: [{ id: 'fixture-zone', enabled: true, centerMm: [0, 0, 0], sizeMm: [1, 1, 1] }],
    checkRobot: false, checkTool: true,
    collisionMeshes: [{ id: 'fixture-model', positions: [0, 0, 0, 1, 0, 0, 0, 1, 0] }],
  };
  const diagnostics: GrindingDiagnostics = {
    version: 1, mode: 'auto', clearanceMm: 5, checkedIntervals: 1, ikCalls: 1, droppedEvents: 0,
    targets: [{ targetIndex: 0, position: [400, 0, 500], attempts: 1, ikSolutions: 1, accepted: 0, rejected: 1 }],
    events: [{ stage: 'candidate', outcome: 'rejected', code: 'collision', message: '工具包络与模型相交。',
      targetIndex: 0, candidateIndex: 0, rollDeg: 0, joints: [0, 20, -30, 0, 40, 0], configuration: [0, 0, 0, 0],
      collision: { kind: 'model', objectId: 'fixture-model', bodyIndex: 7, bodyKind: 'tool', reason: 'hit', paddingMm: 5 } }],
  };
  return { request, result: { status: 'failure', code: 'collision', message: '筛选失败。', failedTarget: 0, diagnostics } };
}

describe('planning diagnostic transport validation', () => {
  it('accepts a trace linked to the submitted target and selected collision pair without changing it', () => {
    const { request, result } = fixture(), before = structuredClone(result);
    expect(validateGrindingResult(result, request)).toBe(result);
    expect(result).toEqual(before);
  });

  it.each([
    ['version', (d: GrindingDiagnostics) => { d.version = 2 as 1; }],
    ['mode', (d: GrindingDiagnostics) => { d.mode = 'fixed'; }],
    ['clearance', (d: GrindingDiagnostics) => { d.clearanceMm = 0; }],
    ['target count', (d: GrindingDiagnostics) => { d.targets = []; }],
    ['target ordering', (d: GrindingDiagnostics) => { d.targets[0].targetIndex = 1; }],
    ['target coordinates', (d: GrindingDiagnostics) => { d.targets[0].position[0] += 1; }],
    ['negative counters', (d: GrindingDiagnostics) => { d.targets[0].rejected = -1; }],
    ['noninteger counters', (d: GrindingDiagnostics) => { d.ikCalls = 0.5; }],
    ['unsafe counters', (d: GrindingDiagnostics) => { d.droppedEvents = Number.MAX_SAFE_INTEGER + 1; }],
    ['selected joint NaN', (d: GrindingDiagnostics) => { d.targets[0].selected = { joints: [0, 0, 0, NaN, 0, 0], configuration: null, rollDeg: 0 }; }],
    ['event target', (d: GrindingDiagnostics) => { d.events[0].targetIndex = 1; }],
    ['event source', (d: GrindingDiagnostics) => { d.events[0].fromTargetIndex = -1; }],
    ['event outcome', (d: GrindingDiagnostics) => { d.events[0].outcome = 'safe' as 'passed'; }],
    ['event stage', (d: GrindingDiagnostics) => { d.events[0].stage = 'unknown' as 'ik'; }],
    ['sample fraction', (d: GrindingDiagnostics) => { d.events[0].sampleT = 1.01; }],
    ['candidate index', (d: GrindingDiagnostics) => { d.events[0].candidateIndex = -1; }],
    ['roll NaN', (d: GrindingDiagnostics) => { d.events[0].rollDeg = NaN; }],
    ['configuration', (d: GrindingDiagnostics) => { d.events[0].configuration = [0, 0, 0, 0.5]; }],
    ['negative padding', (d: GrindingDiagnostics) => { d.events[0].collision!.paddingMm = -1; }],
    ['unknown mesh', (d: GrindingDiagnostics) => { d.events[0].collision!.objectId = 'not-submitted'; }],
    ['unselected body', (d: GrindingDiagnostics) => { d.events[0].collision!.bodyKind = 'robot'; }],
  ])('rejects forged %s before rendering the report', (_, mutate) => {
    const { request, result } = fixture(); mutate(result.diagnostics!);
    expect(() => validateGrindingResult(result, request)).toThrow('过程记录无效');
  });

  it('allows zone evidence only for an enabled zone, regardless of imported-model body switches', () => {
    const { request, result } = fixture();
    result.diagnostics!.events[0].collision = { kind: 'zone', objectId: 'fixture-zone', bodyIndex: 0, bodyKind: 'robot', reason: 'hit', paddingMm: 5 };
    expect(() => validateGrindingResult(result, request)).not.toThrow();
    request.zones[0].enabled = false;
    expect(() => validateGrindingResult(result, request)).toThrow('过程记录无效');
  });

  it('accepts declared truncation with complete target counters but refuses oversized event payloads', () => {
    const { request, result } = fixture(), diagnostics = result.diagnostics!;
    diagnostics.droppedEvents = 100;
    expect(() => validateGrindingDiagnostics(diagnostics, request)).not.toThrow();
    diagnostics.events = Array.from({ length: 20001 }, () => diagnostics.events[0]);
    expect(() => validateGrindingResult(result, request)).toThrow('过程记录无效');
  });

  it('rejects malformed arrays and invalid failure-point indexes while retaining old failures without a trace', () => {
    const { request, result } = fixture();
    for (const targets of [null, {}, [null]]) {
      const bad = { ...result, diagnostics: { ...result.diagnostics, targets } };
      expect(() => validateGrindingResult(bad, request)).toThrow();
    }
    for (const failedTarget of [-1, 1, 0.5, NaN]) {
      expect(() => validateGrindingResult({ ...result, failedTarget }, request)).toThrow('失败点编号无效');
    }
    delete result.diagnostics;
    expect(validateGrindingResult(result, request)).toEqual(result);
    expect(() => validateGrindingResult({ ...result, path: [] }, request)).toThrow('失败信息无效');
  });
});
