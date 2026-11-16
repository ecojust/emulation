import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { extractSourceTargets } from '../src/programming/target-extraction';
import type { SourceTargetMessage, SourceTargetReply, SourceTargetRequest } from '../src/programming/target-extraction-protocol';
import { renderProgramTemplate } from '../src/workspace/program-templates';

const harness = vi.hoisted(() => ({ workers: [] as MockTargetWorker[], constructorError: false, postError: false, onCreate: null as null | (() => void) }));
class MockTargetWorker {
  onmessage: ((event: MessageEvent<unknown>) => void) | null = null;
  onerror: (() => void) | null = null;
  onmessageerror: (() => void) | null = null;
  sent: SourceTargetMessage[] = [];
  terminate = vi.fn();
  constructor() {
    if (harness.constructorError) throw new Error('Worker construction failed');
    harness.workers.push(this); harness.onCreate?.();
  }
  postMessage(message: SourceTargetMessage) {
    if (harness.postError) throw new DOMException('Cannot clone target request', 'DataCloneError');
    this.sent.push(structuredClone(message));
  }
  emit(data: unknown) { this.onmessage?.({ data } as MessageEvent<unknown>); }
}
vi.mock('../src/programming/target-extraction.worker?worker&inline', () => ({ default: MockTargetWorker }));

let client: typeof import('../src/programming/target-extraction-client');
function request(): SourceTargetRequest {
  const motion = 'MoveL Goal, v100, fine, tool0\\WObj:=wobj0;';
  const source = '\uFEFF! 😀 保留原文\r\nMODULE Example\r\nCONST robtarget Goal := [[350,20,600],[1,0,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];\r\nPROC main()\r\n' + motion + '\r\nENDPROC\r\nENDMODULE';
  return { brand: 'ABB', selection: { source, from: source.indexOf(motion), to: source.indexOf(motion) + motion.length, defaultSpeedMmPerSecond: 80 } };
}
function reply(worker: MockTargetWorker, patch: Record<string, unknown> = {}): SourceTargetReply {
  const sent = worker.sent[0];
  // Only the transport is fake: the successful payload comes from the actual
  // parser/protocol entry point with the exact posted source and selection.
  return { requestId: sent.requestId, result: extractSourceTargets(sent), ...patch } as SourceTargetReply;
}
function genericRequest(brand: 'FANUC' | 'Yaskawa'): SourceTargetRequest {
  const source = renderProgramTemplate(brand === 'FANUC' ? 'fanuc-crx10ia-l' : 'yaskawa-gp7', [{ pointName: 'P001',
    pose: { position: [350, 20, 600], orientation: [1, 0, 0, 0] }, joints: [1, 2, 3, 4, 5, 6], configuration: null, speedMmPerSecond: 100,
  }]).code;
  const from = source.indexOf(brand === 'FANUC' ? 'P[1]{' : 'MOVL C00000');
  const to = brand === 'FANUC' ? source.indexOf('};', from) + 2 : source.indexOf('\n', from);
  return { brand, selection: { source, from, to, defaultSpeedMmPerSecond: 100 } };
}
beforeEach(async () => {
  vi.resetModules(); vi.useFakeTimers(); harness.workers.length = 0;
  harness.constructorError = false; harness.postError = false; harness.onCreate = null;
  client = await import('../src/programming/target-extraction-client');
});
afterEach(() => { vi.useRealTimers(); });

describe('source target extraction transport', () => {
  it('posts raw BOM/CRLF/UTF-16 selection and clones real parsed targets without sharing caller objects', async () => {
    const input = request(), original = structuredClone(input);
    const promise = client.extractTargetsInWorker(input), worker = harness.workers[0];
    expect(worker.sent[0]).toMatchObject(original);
    expect(worker.sent[0].requestId).toEqual(expect.any(String));
    (input.selection as { source: string }).source = 'changed';
    (input as { brand: string }).brand = 'Yaskawa';
    const response = reply(worker);
    worker.emit(response);
    const result = await promise, target = result.targets[0];
    expect(target.name).toBe('Goal');
    expect(original.selection.source.slice(target.from, target.to)).toBe('MoveL Goal, v100, fine, tool0\\WObj:=wobj0;');
    expect(target.pose?.position).toEqual([350, 20, 600]);
    response.result!.targets[0].pose!.position[0] = -999;
    expect(target.pose!.position[0]).toBe(350);
    expect(result).not.toBe(response.result);
    expect(result.targets).not.toBe(response.result!.targets);
    expect(result.targets[0].reference.pose).not.toBe(response.result!.targets[0].reference.pose);
    expect(worker.terminate).toHaveBeenCalledOnce(); expect(vi.getTimerCount()).toBe(0);
  });

  it('ignores another request ID until its own real result arrives', async () => {
    const promise = client.extractTargetsInWorker(request()), worker = harness.workers[0], finished = vi.fn();
    void promise.then(finished);
    worker.emit(reply(worker, { requestId: 'unrelated-request' }));
    await Promise.resolve();
    expect(finished).not.toHaveBeenCalled(); expect(worker.terminate).not.toHaveBeenCalled();
    worker.emit(reply(worker)); await promise;
    expect(worker.terminate).toHaveBeenCalledOnce();
  });

  it('rejects pre-aborted signals before constructing any worker', async () => {
    const controller = new AbortController(); controller.abort();
    await expect(client.extractTargetsInWorker(request(), controller.signal)).rejects.toMatchObject({ name: 'AbortError' });
    expect(harness.workers).toHaveLength(0); expect(vi.getTimerCount()).toBe(0);
  });

  it('aborts active work, ignores a queued late response, and isolates a newer request', async () => {
    const controller = new AbortController(), old = client.extractTargetsInWorker(request(), controller.signal), worker = harness.workers[0];
    const queued = worker.onmessage!, response = reply(worker);
    const rejected = expect(old).rejects.toMatchObject({ name: 'AbortError' }); controller.abort(); await rejected;
    expect(worker.terminate).toHaveBeenCalledOnce(); expect(vi.getTimerCount()).toBe(0);
    const next = client.extractTargetsInWorker(request()), fresh = harness.workers[1];
    queued({ data: response } as MessageEvent);
    expect(fresh.terminate).not.toHaveBeenCalled();
    fresh.emit(reply(fresh)); expect((await next).targets[0].name).toBe('Goal');
    expect(worker.terminate).toHaveBeenCalledOnce(); expect(fresh.terminate).toHaveBeenCalledOnce();
  });

  it('handles abort during worker construction without posting a request', async () => {
    const controller = new AbortController(); harness.onCreate = () => controller.abort();
    await expect(client.extractTargetsInWorker(request(), controller.signal)).rejects.toMatchObject({ name: 'AbortError' });
    expect(harness.workers[0].sent).toEqual([]); expect(harness.workers[0].terminate).toHaveBeenCalledOnce(); expect(vi.getTimerCount()).toBe(0);
  });

  it('stops stalled extraction at five seconds and rejects any late success', async () => {
    const promise = client.extractTargetsInWorker(request()), worker = harness.workers[0], success = vi.fn();
    void promise.then(success, () => undefined);
    const rejected = expect(promise).rejects.toThrow('超时');
    await vi.advanceTimersByTimeAsync(4999); expect(worker.terminate).not.toHaveBeenCalled();
    await vi.advanceTimersByTimeAsync(1); await rejected;
    worker.emit(reply(worker)); await Promise.resolve();
    expect(success).not.toHaveBeenCalled(); expect(worker.terminate).toHaveBeenCalledOnce(); expect(vi.getTimerCount()).toBe(0);
  });

  it.each(['onerror', 'onmessageerror'] as const)('reports %s failures instead of returning an empty Path', async event => {
    const promise = client.extractTargetsInWorker(request()), worker = harness.workers[0], rejected = expect(promise).rejects.toThrow();
    worker[event]!(); await rejected;
    expect(worker.terminate).toHaveBeenCalledOnce(); expect(vi.getTimerCount()).toBe(0);
  });

  it('cleans up constructor and postMessage failures', async () => {
    harness.constructorError = true;
    await expect(client.extractTargetsInWorker(request())).rejects.toThrow('Worker construction failed');
    expect(harness.workers).toHaveLength(0); expect(vi.getTimerCount()).toBe(0);
    harness.constructorError = false; harness.postError = true;
    await expect(client.extractTargetsInWorker(request())).rejects.toMatchObject({ name: 'DataCloneError' });
    expect(harness.workers[0].terminate).toHaveBeenCalledOnce(); expect(vi.getTimerCount()).toBe(0);
  });

  it('keeps concurrent requests independent and detaches a completed abort listener', async () => {
    const controller = new AbortController(), first = client.extractTargetsInWorker(request(), controller.signal), a = harness.workers[0];
    const second = client.extractTargetsInWorker(request()), b = harness.workers[1];
    a.emit(reply(a)); await first; controller.abort();
    expect(a.terminate).toHaveBeenCalledOnce(); expect(b.terminate).not.toHaveBeenCalled();
    b.emit(reply(b)); await second; expect(b.terminate).toHaveBeenCalledOnce(); expect(vi.getTimerCount()).toBe(0);
  });

  it('preserves a meaningful extraction error and rejects ambiguous or malformed error replies', async () => {
    for (const error of ['目标未定义', '', 17, 'x'.repeat(16385)]) {
      const promise = client.extractTargetsInWorker(request()), worker = harness.workers.at(-1)!;
      const rejected = expect(promise).rejects.toThrow(error === '目标未定义' ? error : '无效的错误信息');
      worker.emit(reply(worker, { result: undefined, error })); await rejected;
      expect(worker.terminate).toHaveBeenCalledOnce();
    }
    const promise = client.extractTargetsInWorker(request()), worker = harness.workers.at(-1)!;
    const rejected = expect(promise).rejects.toThrow('无效的错误信息');
    worker.emit(reply(worker, { error: 'both result and error' })); await rejected;
  });

  it('preflights brand, source bytes, selection and default speed before constructing workers', async () => {
    const input = request();
    const patches = [
      { source: '' }, { source: '   ' }, { source: 'x'.repeat(1_048_577) }, { source: '中'.repeat(350_000) },
      { from: -1 }, { from: 0.5 }, { from: input.selection.to }, { to: input.selection.source.length + 1 }, { to: Infinity },
      { defaultSpeedMmPerSecond: 0 }, { defaultSpeedMmPerSecond: 2001 }, { defaultSpeedMmPerSecond: NaN },
    ];
    for (const patch of patches) await expect(client.extractTargetsInWorker({ ...input, selection: { ...input.selection, ...patch } })).rejects.toThrow();
    for (const value of [null, {}, { ...input, brand: 'KUKA' }, { ...input, selection: null }]) await expect(client.extractTargetsInWorker(value as SourceTargetRequest)).rejects.toThrow();
    expect(harness.workers).toHaveLength(0); expect(vi.getTimerCount()).toBe(0);
  });
});

describe('validated source target payloads', () => {
  it.each(['FANUC', 'Yaskawa'] as const)('accepts actual %s target data but refuses foreign ABB configuration', async brand => {
    const input = genericRequest(brand), promise = client.extractTargetsInWorker(input), worker = harness.workers[0];
    worker.emit(reply(worker));
    const result = await promise;
    expect(result.brand).toBe(brand); expect(result.targets[0].configuration).toBeNull();
    if (brand === 'FANUC') expect(result.targets[0].joints).toEqual([1, 2, 3, 4, 5, 6]);
    else expect(result.targets[0].pose?.position).toEqual([350, 20, 600]);
    const next = client.extractTargetsInWorker(input), fresh = harness.workers[1], response = reply(fresh), rejected = expect(next).rejects.toThrow('无效的位置、关节、配置或源码范围');
    fresh.emit({ ...response, result: { ...response.result, targets: [{ ...response.result!.targets[0], configuration: [0, 0, 0, 0] }] } }); await rejected;
  });

  it.each([[1, 2, 3, 4, 5], [1, 2, 3, 4, 5, Infinity], [1, 2, 3, 4, 5, 1_000_001], Array(6)].map(joints => ({ joints })))('rejects invalid worker joint angles %j', async ({ joints }) => {
    const promise = client.extractTargetsInWorker(genericRequest('FANUC')), worker = harness.workers[0], response = reply(worker), rejected = expect(promise).rejects.toThrow();
    worker.emit({ ...response, result: { ...response.result, targets: [{ ...response.result!.targets[0], joints }] } }); await rejected;
  });

  it.each([
    { from: -1 }, { from: 0.5 }, { from: 5, to: 5 }, { to: 1_000_000 },
    { name: '' }, { name: 'x'.repeat(257) }, { pose: null }, { joints: [0, 0, 0, 0, 0, 0] },
    { pose: { position: [1, 2, 1_000_001], orientation: [1, 0, 0, 0] } },
    { pose: { position: [1, 2, Infinity], orientation: [1, 0, 0, 0] } },
    { pose: { position: [1, 2, 3], orientation: [0, 0, 0, 0] } },
    { configuration: [0, 0, 0, 8] }, { configuration: [0, 0, 0.5, 0] }, { configuration: null },
    { speedMmPerSecond: 0 }, { speedMmPerSecond: NaN },
    { reference: { name: '', pose: null } }, { tool: { name: 'Bad tool', pose: { position: [0, 0, 0], orientation: [2, 0, 0, 0] } } },
  ])('rejects invalid target data %j before exposing any scene input', async patch => {
    const promise = client.extractTargetsInWorker(request()), worker = harness.workers[0], response = reply(worker);
    const rejected = expect(promise).rejects.toThrow('无效的位置、关节、配置或源码范围');
    worker.emit({ ...response, result: { ...response.result, targets: [{ ...response.result!.targets[0], ...patch }] } }); await rejected;
    expect(worker.terminate).toHaveBeenCalledOnce(); expect(vi.getTimerCount()).toBe(0);
  });

  it.each([
    { brand: 'FANUC' }, { targets: [] }, { targets: Array(257).fill({}) }, { requiresJointMapping: 'yes' },
    { notices: ['x'.repeat(2049)] }, { notices: Array(33).fill('notice') }, { notices: Array(1) },
  ])('rejects wrong brands and malformed or oversized payload containers %j', async patch => {
    const promise = client.extractTargetsInWorker(request()), worker = harness.workers[0], response = reply(worker), rejected = expect(promise).rejects.toThrow();
    worker.emit({ ...response, result: { ...response.result, ...patch } }); await rejected;
    expect(worker.terminate).toHaveBeenCalledOnce();
  });

  it('rejects a target range outside the posted selection even when inside the source file', async () => {
    const promise = client.extractTargetsInWorker(request()), worker = harness.workers[0], response = reply(worker), rejected = expect(promise).rejects.toThrow();
    worker.emit({ ...response, result: { ...response.result, targets: [{ ...response.result!.targets[0], from: 0, to: 1 }] } }); await rejected;
  });

  it('rejects reversed or overlapping target ranges from an otherwise valid two-motion result', async () => {
    const original = request(), motion = original.selection.source.slice(original.selection.from, original.selection.to);
    const source = original.selection.source.replace(motion, motion + '\r\n' + motion);
    const input: SourceTargetRequest = { ...original, selection: { ...original.selection, source, to: original.selection.to + motion.length + 2 } };
    for (const mode of ['reversed', 'overlapping']) {
      const promise = client.extractTargetsInWorker(input), worker = harness.workers.at(-1)!, response = reply(worker);
      const targets = response.result!.targets;
      expect(targets).toHaveLength(2);
      const corrupted = mode === 'reversed' ? [...targets].reverse()
        : [targets[0], { ...targets[1], from: targets[0].from + 1 }];
      const rejected = expect(promise).rejects.toThrow();
      worker.emit({ ...response, result: { ...response.result, targets: corrupted } }); await rejected;
      expect(worker.terminate).toHaveBeenCalledOnce();
    }
    expect(vi.getTimerCount()).toBe(0);
  });

  it('accepts unresolved named frames and tools without manufacturing identity transforms', async () => {
    const input = request(), source = input.selection.source.replace('tool0\\WObj:=wobj0', 'ExternalTool\\WObj:=ExternalFrame');
    const from = source.indexOf('MoveL'), to = source.indexOf(';', from) + 1;
    const promise = client.extractTargetsInWorker({ ...input, selection: { ...input.selection, source, from, to } }), worker = harness.workers[0];
    const response = reply(worker); worker.emit(response);
    const result = await promise;
    expect(result.targets[0].reference).toEqual({ name: 'ExternalFrame', pose: null });
    expect(result.targets[0].tool).toEqual({ name: 'ExternalTool', pose: null });
  });
});
