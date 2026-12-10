import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import type { GrindingDiagnostics, GrindingProgress, GrindingRequest } from '../src/robot/grinding-types';
import * as validation from '../src/robot/grinding-validation';
const native = vi.hoisted(() => ({ invoke: vi.fn(), isTauri: vi.fn(() => true), channels: [] as { onmessage: (value: unknown) => void }[] }));
vi.mock('@tauri-apps/api/core', () => ({ ...native,
  Channel: class { onmessage = (_value: unknown) => {}; constructor() { native.channels.push(this); } },
}));
import { planGrindingPath } from '../src/robot/grinding';

function request(): GrindingRequest {
  return { robot: { kind: 'abb', modelId: 'irb1100-4-0.58' }, basePose: { position: [0, 0, 0], orientation: [1, 0, 0, 0] },
    toolPose: { position: [0, 0, 0], orientation: [1, 0, 0, 0] }, toolRadiusMm: 1, startJoints: [0, 20, -30, 0, 40, 0],
    targets: [{ position: [400, 0, 500], orientation: [1, 0, 0, 0] }], autoAdjust: true, autoStrategy: 'backtracking',
    clearanceMm: 0, speedMmPerSecond: 100, zones: [] };
}
function update(eventOffset: number, code = 'trial'): GrindingProgress {
  return { eventOffset, diagnostics: { version: 1, mode: 'auto', autoStrategy: 'backtracking', clearanceMm: 0,
    checkedIntervals: eventOffset, ikCalls: eventOffset, droppedEvents: 0,
    targets: [{ targetIndex: 0, position: [400, 0, 500], attempts: eventOffset, ikSolutions: 0, accepted: 0, rejected: 0 }],
    events: [{ stage: 'search', outcome: 'info', code, message: code }] } };
}
const finalFailure = { status: 'failure', code: 'unreachable', message: '未找到完整路径。', failedTarget: 0 };
function failureWithDiagnostics(...chunks: GrindingProgress[]) {
  return { ...finalFailure, diagnostics: { ...structuredClone(chunks.at(-1)!.diagnostics),
    events: chunks.flatMap(chunk => structuredClone(chunk.diagnostics.events)) } };
}
let worker: { onmessage: null | ((event: MessageEvent) => void); onerror: null | (() => void); postMessage: ReturnType<typeof vi.fn>; terminate: ReturnType<typeof vi.fn> };
let WorkerMock: ReturnType<typeof vi.fn>;
beforeEach(() => {
  native.invoke.mockReset(); native.isTauri.mockReturnValue(true); native.channels.length = 0;
  worker = { onmessage: null, onerror: null, postMessage: vi.fn(), terminate: vi.fn() };
  WorkerMock = vi.fn(function () { return worker; }); vi.stubGlobal('Worker', WorkerMock);
});
afterEach(() => { vi.restoreAllMocks(); vi.unstubAllGlobals(); vi.useRealTimers(); });

describe('incremental planning progress transport', () => {
  it('creates an ordered native channel only when requested and preserves the final result', async () => {
    vi.useFakeTimers();
    let finish: (result: unknown) => void = () => {};
    native.invoke.mockImplementation(command => command === 'plan_grinding_path' ? new Promise(resolve => { finish = resolve; }) : Promise.resolve());
    const snapshots: GrindingDiagnostics[] = [], callback = vi.fn((value: GrindingDiagnostics) => {
      snapshots.push(value);
      expect(Object.isFrozen(value)).toBe(true);
      expect(Object.isFrozen(value.events)).toBe(true);
      expect(Reflect.set(value.events[0], 'code', 'consumer mutation')).toBe(false);
      expect(Reflect.set(value.targets[0], 'attempts', 999)).toBe(false);
      expect(Reflect.set(value.events, '0', { code: 'replacement' })).toBe(false);
    });
    const pending = planGrindingPath(request(), undefined, callback);
    expect(native.channels).toHaveLength(1);
    expect(native.invoke).toHaveBeenCalledWith('plan_grinding_path', expect.objectContaining({ onProgress: native.channels[0] }));
    const deliver = native.channels[0].onmessage;
    const first = update(0, 'first'); deliver(first);
    first.diagnostics.events[0].code = 'wire mutation'; first.diagnostics.targets[0].attempts = 999;
    deliver(update(1, 'second'));
    const metadata = update(2); metadata.diagnostics.events = []; metadata.diagnostics.droppedEvents = 7; deliver(metadata);
    expect(snapshots.map(snapshot => snapshot.events.map(event => event.code))).toEqual([['first']]);
    await vi.advanceTimersByTimeAsync(100);
    expect(snapshots.map(snapshot => snapshot.events.map(event => event.code))).toEqual([['first'], ['first', 'second']]);
    expect(snapshots[1].droppedEvents).toBe(7);
    expect(snapshots[1].targets[0].attempts).toBe(2);
    expect(snapshots[0].targets[0].attempts).toBe(0);
    expect(snapshots[1].events[0]).toBe(snapshots[0].events[0]);
    expect(snapshots[1].events).not.toBe(snapshots[0].events);
    finish(finalFailure); await expect(pending).resolves.toEqual(finalFailure);
    deliver(update(2, 'late')); native.channels[0].onmessage(update(2, 'late'));
    expect(callback).toHaveBeenCalledTimes(2); expect(WorkerMock).not.toHaveBeenCalled();
  });

  it('validates each delta once, coalesces a burst and flushes all pending events before completion', async () => {
    vi.useFakeTimers();
    const validate = vi.spyOn(validation, 'validateGrindingDiagnostics');
    let finish: (result: unknown) => void = () => {};
    native.invoke.mockImplementation(command => command === 'plan_grinding_path' ? new Promise(resolve => { finish = resolve; }) : Promise.resolve());
    const callback = vi.fn(), pending = planGrindingPath(request(), undefined, callback), deliver = native.channels[0].onmessage;
    for (let index = 0; index < 100; index++) deliver(update(index, `event-${index}`));
    expect(callback).toHaveBeenCalledTimes(1);
    expect(validate).toHaveBeenCalledTimes(100);
    expect(validate.mock.calls.every(([diagnostics]) => diagnostics.events.length === 1)).toBe(true);
    expect(vi.getTimerCount()).toBe(2); // job deadline and one coalescing timer
    await vi.advanceTimersByTimeAsync(99); expect(callback).toHaveBeenCalledTimes(1);
    await vi.advanceTimersByTimeAsync(1); expect(callback).toHaveBeenCalledTimes(2);
    expect(callback.mock.calls[1][0].events).toHaveLength(100);
    expect(callback.mock.calls[1][0].targets[0].attempts).toBe(99);
    deliver(update(100, 'last-pending'));
    expect(callback).toHaveBeenCalledTimes(2);
    finish(finalFailure); await expect(pending).resolves.toEqual(finalFailure);
    expect(callback).toHaveBeenCalledTimes(3);
    expect(callback.mock.calls[2][0].events.map((event: { code: string }) => event.code)).toEqual([
      ...Array.from({ length: 100 }, (_, i) => `event-${i}`), 'last-pending',
    ]);
    expect(vi.getTimerCount()).toBe(0);
    deliver({ eventOffset: -1, diagnostics: null });
    await vi.advanceTimersByTimeAsync(200);
    expect(callback).toHaveBeenCalledTimes(3);
  });

  it('shares frozen nested events without recloning prior history for metadata-only updates', async () => {
    vi.useFakeTimers();
    let finish: (result: unknown) => void = () => {};
    native.invoke.mockImplementation(command => command === 'plan_grinding_path' ? new Promise(resolve => { finish = resolve; }) : Promise.resolve());
    const callback = vi.fn(), input = request(), pending = planGrindingPath(input, undefined, callback);
    const clone = vi.spyOn(globalThis, 'structuredClone'), deliver = native.channels[0].onmessage;
    const first = update(0); first.diagnostics.basePose = input.basePose;
    first.diagnostics.events[0].toCandidate = { targetIndex: 0, candidateIndex: 0, rollDeg: 0,
      pose: input.targets[0], joints: input.startJoints, configuration: [0, 0, 0, 0] };
    deliver(first);
    const original = callback.mock.calls[0][0] as GrindingDiagnostics;
    expect(Reflect.set(original.events[0].toCandidate!.pose.position, '0', 900)).toBe(false);
    first.diagnostics.events[0].toCandidate!.pose.position[0] = 900;
    const metadata = update(1); metadata.diagnostics.events = []; metadata.diagnostics.droppedEvents = 10;
    metadata.diagnostics.basePose = input.basePose;
    deliver(metadata); await vi.advanceTimersByTimeAsync(100);
    const latest = callback.mock.calls[1][0] as GrindingDiagnostics;
    expect(latest.events[0]).toBe(original.events[0]);
    expect(latest.events[0].toCandidate!.pose.position[0]).toBe(400);
    expect(latest.droppedEvents).toBe(10); expect(original.droppedEvents).toBe(0);
    expect(clone.mock.calls.map(([value]) => (value as GrindingDiagnostics).events.length)).toEqual([1, 0]);
    finish(finalFailure); await pending;
  });

  it('rejects a metadata-only chunk that removes the coordinate frame of earlier evidence', async () => {
    vi.useFakeTimers();
    native.invoke.mockImplementation(command => command === 'plan_grinding_path' ? new Promise(() => {}) : Promise.resolve());
    const callback = vi.fn(), pending = planGrindingPath(request(), undefined, callback), rejected = expect(pending).rejects.toThrow('上下文缺失');
    const deliver = native.channels[0].onmessage, first = update(0); first.diagnostics.basePose = request().basePose;
    deliver(first);
    const metadata = update(1); metadata.diagnostics.events = []; deliver(metadata);
    await rejected; await vi.advanceTimersByTimeAsync(100);
    expect(callback).toHaveBeenCalledTimes(1);
  });

  it('yields through a timer and gives a quiet interval after a slow consumer returns', async () => {
    vi.useFakeTimers();
    const epoch = Date.now();
    let finish: (result: unknown) => void = () => {};
    native.invoke.mockImplementation(command => command === 'plan_grinding_path' ? new Promise(resolve => { finish = resolve; }) : Promise.resolve());
    const callback = vi.fn(() => { if (callback.mock.calls.length === 1) vi.setSystemTime(epoch + 350); });
    const pending = planGrindingPath(request(), undefined, callback), deliver = native.channels[0].onmessage;
    deliver(update(0)); deliver(update(1));
    expect(callback).toHaveBeenCalledTimes(1);
    await vi.advanceTimersByTimeAsync(99); expect(callback).toHaveBeenCalledTimes(1);
    await vi.advanceTimersByTimeAsync(1); expect(callback).toHaveBeenCalledTimes(2);
    vi.setSystemTime(epoch + 1000); deliver(update(2));
    expect(callback).toHaveBeenCalledTimes(2); // no synchronous delivery in a message handler
    await vi.advanceTimersByTimeAsync(0); expect(callback).toHaveBeenCalledTimes(3);
    finish(finalFailure); await pending;
  });

  it('keeps existing native invocations unchanged when no progress is requested', async () => {
    native.invoke.mockResolvedValue(finalFailure);
    await planGrindingPath(request());
    expect(native.channels).toHaveLength(0);
    expect(Object.keys(native.invoke.mock.calls[0][1]).sort()).toEqual(['request', 'requestId']);
  });

  it('completes frozen progress from the final response before delayed native channel fetches finish', async () => {
    vi.useFakeTimers();
    let finish: (result: unknown) => void = () => {};
    native.invoke.mockImplementation(command => command === 'plan_grinding_path' ? new Promise(resolve => { finish = resolve; }) : Promise.resolve());
    const callback = vi.fn(), pending = planGrindingPath(request(), undefined, callback), deliver = native.channels[0].onmessage;
    const first = update(0, 'first'), tail = update(1, 'delayed');
    deliver(first);
    const early = callback.mock.calls[0][0] as GrindingDiagnostics;
    const result = failureWithDiagnostics(first, tail);
    result.diagnostics.checkedIntervals = 15;
    const clone = vi.spyOn(globalThis, 'structuredClone');
    finish(result); await expect(pending).resolves.toBe(result);
    const complete = callback.mock.calls[1][0] as GrindingDiagnostics;
    expect(complete).toEqual(result.diagnostics);
    expect(complete.events[0]).toBe(early.events[0]);
    expect(early.events).toHaveLength(1);
    expect(complete.checkedIntervals).toBe(15);
    expect(Object.isFrozen(complete)).toBe(true);
    expect(Reflect.set(complete.events[1], 'code', 'consumer edit')).toBe(false);
    expect(Object.isFrozen(result.diagnostics.events[1])).toBe(false);
    expect(clone.mock.calls.filter(([value]) => Array.isArray(value)).map(([value]) => (value as unknown[]).length)).toEqual([1]);
    result.diagnostics.events[1].code = 'result edit';
    expect(complete.events[1].code).toBe('delayed');
    deliver(tail); deliver({ eventOffset: -1, diagnostics: null });
    native.channels[0].onmessage(tail);
    await vi.advanceTimersByTimeAsync(200);
    expect(callback).toHaveBeenCalledTimes(2); expect(vi.getTimerCount()).toBe(0);
    expect(WorkerMock).not.toHaveBeenCalled();
  });

  it('delivers a complete terminal snapshot when the native result arrives before the first channel message', async () => {
    vi.useFakeTimers();
    let finish: (result: unknown) => void = () => {};
    native.invoke.mockImplementation(command => command === 'plan_grinding_path' ? new Promise(resolve => { finish = resolve; }) : Promise.resolve());
    const callback = vi.fn(), pending = planGrindingPath(request(), undefined, callback), deliver = native.channels[0].onmessage;
    const first = update(0, 'first'), result = failureWithDiagnostics(first, update(1, 'last'));
    finish(result); await expect(pending).resolves.toBe(result);
    expect(callback).toHaveBeenCalledTimes(1);
    expect(callback.mock.calls[0][0]).toEqual(result.diagnostics);
    expect(Object.isFrozen(callback.mock.calls[0][0].events[1])).toBe(true);
    deliver(first); await vi.advanceTimersByTimeAsync(200);
    expect(callback).toHaveBeenCalledTimes(1); expect(vi.getTimerCount()).toBe(0);
  });

  it('matches a received prefix by nested values rather than JSON object key order', async () => {
    let finish: (result: unknown) => void = () => {};
    native.invoke.mockImplementation(command => command === 'plan_grinding_path' ? new Promise(resolve => { finish = resolve; }) : Promise.resolve());
    const callback = vi.fn(), input = request(), pending = planGrindingPath(input, undefined, callback);
    const first = update(0); first.diagnostics.basePose = input.basePose;
    first.diagnostics.events[0].toCandidate = { targetIndex: 0, candidateIndex: 0, rollDeg: 0,
      pose: input.targets[0], joints: input.startJoints, configuration: [0, 0, 0, 0] };
    native.channels[0].onmessage(first);
    const result = failureWithDiagnostics(first), original = result.diagnostics.events[0];
    const candidate = original.toCandidate!;
    result.diagnostics.events[0] = { toCandidate: { configuration: candidate.configuration, joints: candidate.joints,
      pose: { orientation: candidate.pose.orientation, position: candidate.pose.position }, rollDeg: candidate.rollDeg,
      candidateIndex: candidate.candidateIndex, targetIndex: candidate.targetIndex }, targetIndex: undefined,
      message: original.message, code: original.code, outcome: original.outcome, stage: original.stage };
    expect(JSON.stringify(result.diagnostics.events[0])).not.toBe(JSON.stringify(first.diagnostics.events[0]));
    finish(result); await expect(pending).resolves.toBe(result);
    expect(callback.mock.calls[1][0].events[0]).toBe(callback.mock.calls[0][0].events[0]);
  });

  it.each(['changed', 'shortened'] as const)('rejects a %s terminal prefix without hiding previously displayed evidence', async mismatch => {
    vi.useFakeTimers();
    let finish: (result: unknown) => void = () => {};
    native.invoke.mockImplementation(command => command === 'plan_grinding_path' ? new Promise(resolve => { finish = resolve; }) : Promise.resolve());
    const callback = vi.fn(), pending = planGrindingPath(request(), undefined, callback), rejected = expect(pending).rejects.toThrow('最终记录');
    const first = update(0, 'first'); native.channels[0].onmessage(first);
    const result = failureWithDiagnostics(first);
    if (mismatch === 'changed') result.diagnostics.events[0].message = 'conflicting evidence';
    else result.diagnostics.events = [];
    finish(result); await rejected; await vi.advanceTimersByTimeAsync(200);
    expect(callback).toHaveBeenCalledTimes(1);
    expect(callback.mock.calls[0][0].events[0].message).toBe('first');
    expect(native.invoke).toHaveBeenCalledWith('cancel_motion', { requestId: native.invoke.mock.calls[0][1].requestId });
    expect(WorkerMock).not.toHaveBeenCalled(); expect(vi.getTimerCount()).toBe(0);
  });

  it('publishes terminal metadata with no new events while retaining existing frozen history', async () => {
    vi.useFakeTimers();
    let finish: (result: unknown) => void = () => {};
    native.invoke.mockImplementation(command => command === 'plan_grinding_path' ? new Promise(resolve => { finish = resolve; }) : Promise.resolve());
    const callback = vi.fn(), pending = planGrindingPath(request(), undefined, callback);
    const first = update(0); native.channels[0].onmessage(first);
    const result = failureWithDiagnostics(first);
    result.diagnostics.checkedIntervals = 42; result.diagnostics.droppedEvents = 9;
    result.diagnostics.targets[0].attempts = 25;
    const clone = vi.spyOn(globalThis, 'structuredClone');
    finish(result); await pending;
    const early = callback.mock.calls[0][0] as GrindingDiagnostics, complete = callback.mock.calls[1][0] as GrindingDiagnostics;
    expect(complete).toEqual(result.diagnostics);
    expect(complete.events[0]).toBe(early.events[0]);
    expect(early.checkedIntervals).toBe(0); expect(early.targets[0].attempts).toBe(0);
    expect(clone).toHaveBeenCalledTimes(1);
    expect(Object.hasOwn(clone.mock.calls[0][0] as object, 'events')).toBe(false);
    expect(vi.getTimerCount()).toBe(0);
  });

  it.each(['basePose', 'autoStrategy'] as const)('rejects a terminal report that drops established %s metadata', async missing => {
    let finish: (result: unknown) => void = () => {};
    native.invoke.mockImplementation(command => command === 'plan_grinding_path' ? new Promise(resolve => { finish = resolve; }) : Promise.resolve());
    const input = request(); delete input.autoStrategy;
    const callback = vi.fn(), pending = planGrindingPath(input, undefined, callback), rejected = expect(pending).rejects.toThrow('上下文缺失');
    const first = update(0); first.diagnostics.autoStrategy = 'global'; first.diagnostics.basePose = input.basePose;
    native.channels[0].onmessage(first);
    const result = failureWithDiagnostics(first); delete result.diagnostics[missing];
    finish(result); await rejected;
    expect(callback).toHaveBeenCalledTimes(1); expect(WorkerMock).not.toHaveBeenCalled();
  });

  it.each([
    ['missing chunk', () => update(1)],
    ['invalid candidate target', () => { const value = update(0); value.diagnostics.events[0].targetIndex = 1; return value; }],
    ['wrong strategy', () => { const value = update(0); value.diagnostics.autoStrategy = 'global'; return value; }],
    ['nonfinite stats', () => { const value = update(0); value.diagnostics.ikCalls = NaN; return value; }],
  ])('rejects malformed native %s and cancels without a browser fallback', async (_, make) => {
    native.invoke.mockImplementation(command => command === 'plan_grinding_path' ? new Promise(() => {}) : Promise.resolve());
    const callback = vi.fn(), pending = planGrindingPath(request(), undefined, callback), rejected = expect(pending).rejects.toThrow(/规划/);
    const { requestId } = native.invoke.mock.calls[0][1]; native.channels[0].onmessage(make());
    await rejected;
    expect(native.invoke).toHaveBeenCalledWith('cancel_motion', { requestId });
    expect(callback).not.toHaveBeenCalled(); expect(WorkerMock).not.toHaveBeenCalled();
  });

  it('ignores progress and final responses after native cancellation or timeout', async () => {
    vi.useFakeTimers();
    let finish: (result: unknown) => void = () => {};
    native.invoke.mockImplementation(command => command === 'plan_grinding_path' ? new Promise(resolve => { finish = resolve; }) : Promise.resolve());
    const callback = vi.fn(), controller = new AbortController(), pending = planGrindingPath(request(), controller.signal, callback);
    const rejected = expect(pending).rejects.toMatchObject({ name: 'AbortError' }), deliver = native.channels[0].onmessage;
    controller.abort(); await rejected; deliver(update(0)); finish(finalFailure); await Promise.resolve();
    expect(callback).not.toHaveBeenCalled();
    const timed = planGrindingPath(request(), undefined, callback), timeout = expect(timed).rejects.toThrow('超时');
    const late = native.channels[1].onmessage;
    await vi.advanceTimersByTimeAsync(60001); await timeout; late(update(0)); finish(finalFailure);
    expect(callback).not.toHaveBeenCalled(); expect(WorkerMock).not.toHaveBeenCalled();
  });

  it('routes worker progress by request ID and merges deltas before the terminal result', async () => {
    vi.useFakeTimers();
    native.isTauri.mockReturnValue(false);
    const callback = vi.fn(), pending = planGrindingPath(request(), undefined, callback);
    const sent = worker.postMessage.mock.calls[0][0]; expect(sent.enableProgress).toBe(true);
    const deliver = (data: unknown) => worker.onmessage!({ data } as MessageEvent);
    deliver({ requestId: 'another-task', progress: update(9) }); expect(callback).not.toHaveBeenCalled();
    deliver({ requestId: sent.requestId, progress: update(0, 'first') });
    deliver({ requestId: sent.requestId, progress: update(1, 'second') });
    expect(callback).toHaveBeenCalledTimes(1);
    deliver({ requestId: sent.requestId, result: finalFailure }); await expect(pending).resolves.toEqual(finalFailure);
    expect(callback.mock.calls[1][0].events.map((event: { code: string }) => event.code)).toEqual(['first', 'second']);
    deliver({ requestId: sent.requestId, progress: update(2, 'late') });
    expect(callback).toHaveBeenCalledTimes(2); expect(worker.terminate).toHaveBeenCalledTimes(1); expect(native.invoke).not.toHaveBeenCalled();
  });

  it('rejects a duplicate worker chunk instead of displaying an incorrect execution order', async () => {
    native.isTauri.mockReturnValue(false);
    const callback = vi.fn(), pending = planGrindingPath(request(), undefined, callback), rejected = expect(pending).rejects.toThrow('不连续');
    const { requestId } = worker.postMessage.mock.calls[0][0];
    worker.onmessage!({ data: { requestId, progress: update(0) } } as MessageEvent);
    worker.onmessage!({ data: { requestId, progress: update(0) } } as MessageEvent);
    await rejected; expect(callback).toHaveBeenCalledTimes(1); expect(worker.terminate).toHaveBeenCalledOnce();
  });

  it('terminates cancelled workers and ignores their buffered progress', async () => {
    vi.useFakeTimers();
    native.isTauri.mockReturnValue(false);
    const callback = vi.fn(), controller = new AbortController(), pending = planGrindingPath(request(), controller.signal, callback);
    const rejected = expect(pending).rejects.toMatchObject({ name: 'AbortError' });
    const { requestId } = worker.postMessage.mock.calls[0][0];
    worker.onmessage!({ data: { requestId, progress: update(0) } } as MessageEvent);
    worker.onmessage!({ data: { requestId, progress: update(1) } } as MessageEvent);
    expect(callback).toHaveBeenCalledTimes(1);
    controller.abort(); await rejected;
    worker.onmessage!({ data: { requestId, progress: { eventOffset: -1, diagnostics: null } } } as MessageEvent);
    await vi.advanceTimersByTimeAsync(200);
    expect(callback).toHaveBeenCalledTimes(1); expect(worker.terminate).toHaveBeenCalledOnce();
    expect(vi.getTimerCount()).toBe(0);
  });

  it('drops a queued update if a malformed later chunk cancels the transport', async () => {
    vi.useFakeTimers();
    native.invoke.mockImplementation(command => command === 'plan_grinding_path' ? new Promise(() => {}) : Promise.resolve());
    const callback = vi.fn(), pending = planGrindingPath(request(), undefined, callback), rejected = expect(pending).rejects.toThrow('过程记录无效');
    const deliver = native.channels[0].onmessage;
    deliver(update(0)); deliver(update(1));
    const bad = update(2); bad.diagnostics.events[0].targetIndex = 1; deliver(bad);
    await rejected; await vi.advanceTimersByTimeAsync(200);
    expect(callback).toHaveBeenCalledTimes(1); expect(vi.getTimerCount()).toBe(0);
  });

  it('clears a pending callback when the task deadline expires first', async () => {
    vi.useFakeTimers();
    native.invoke.mockImplementation(command => command === 'plan_grinding_path' ? new Promise(() => {}) : Promise.resolve());
    const callback = vi.fn(), pending = planGrindingPath(request(), undefined, callback), rejected = expect(pending).rejects.toThrow('超时');
    const deliver = native.channels[0].onmessage;
    await vi.advanceTimersByTimeAsync(59950);
    deliver(update(0)); deliver(update(1));
    await vi.advanceTimersByTimeAsync(100); await rejected;
    expect(callback).toHaveBeenCalledTimes(1); expect(vi.getTimerCount()).toBe(0);
  });
});
