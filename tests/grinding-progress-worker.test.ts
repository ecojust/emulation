import { afterAll, beforeAll, beforeEach, expect, it, vi } from 'vitest';
import { forwardKinematics } from '../src/robot/kinematics';
import { getRobotModel } from '../src/robot/model';
import { validateGrindingDiagnostics, validateGrindingResult } from '../src/robot/grinding-validation';
import type { GrindingDiagnosticEvent, GrindingProgress, GrindingRequest, GrindingResult } from '../src/robot/grinding-types';

interface Reply { requestId: string; progress?: GrindingProgress; result?: GrindingResult; error?: string }
const port = { onmessage: null as null | ((event: MessageEvent) => void), replies: [] as Reply[], postMessage(reply: Reply) { this.replies.push(structuredClone(reply)); } };
beforeAll(async () => { vi.stubGlobal('self', port); await import('../src/robot/grinding.worker'); });
beforeEach(() => { port.replies.length = 0; });
afterAll(() => { vi.unstubAllGlobals(); });

function request(): GrindingRequest {
  const model = getRobotModel('irb1100-4-0.58');
  return { robot: { kind: 'abb', modelId: model.id }, basePose: { position: [0, 0, 0], orientation: [1, 0, 0, 0] },
    toolPose: { position: [0, 0, 0], orientation: [1, 0, 0, 0] }, toolRadiusMm: 1, startJoints: [0, 20, -30, 0, 40, 0],
    targets: [0, 1].map(j1 => forwardKinematics(model, [j1, 20, -30, 0, 40, 0]).pose), autoAdjust: true,
    clearanceMm: 0, speedMmPerSecond: 100, zones: [] };
}

it.each(['global', 'backtracking'] as const)('actual worker streams %s decisions in order before the final path', autoStrategy => {
  const input = { ...request(), autoStrategy }, requestId = `worker-${autoStrategy}`;
  port.onmessage!({ data: { requestId, request: input, enableProgress: true } } as MessageEvent);
  expect(port.replies.length).toBeGreaterThan(1);
  expect(port.replies.every(reply => reply.requestId === requestId && !reply.error)).toBe(true);
  const final = port.replies.at(-1)!;
  expect(final.result?.status).toBe('success');
  validateGrindingResult(final.result, input);
  const events: GrindingDiagnosticEvent[] = [];
  for (const reply of port.replies.slice(0, -1)) {
    expect(reply.result).toBeUndefined();
    const progress = reply.progress!;
    expect(progress.eventOffset).toBe(events.length);
    events.push(...progress.diagnostics.events);
    validateGrindingDiagnostics({ ...progress.diagnostics, events }, input);
  }
  expect(events).toEqual(final.result!.diagnostics!.events);
  expect(events.some(event => event.stage === 'connection')).toBe(true);
  expect(port.replies[0].progress!.diagnostics.targets.every(target => target.selected === undefined)).toBe(true);
});

it('actual worker keeps the single-reply protocol when no progress callback was requested', () => {
  port.onmessage!({ data: { requestId: 'no-progress', request: request() } } as MessageEvent);
  expect(port.replies).toHaveLength(1);
  expect(port.replies[0].progress).toBeUndefined();
  expect(port.replies[0].result?.status).toBe('success');
});
