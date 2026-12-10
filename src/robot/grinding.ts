import { Channel, invoke, isTauri } from '@tauri-apps/api/core';
import { validateGrindingDiagnostics, validateGrindingRequest, validateGrindingResult } from './grinding-validation';
import type { GrindingDiagnosticEvent, GrindingDiagnostics, GrindingProgress, GrindingRequest, GrindingResult } from './grinding-types';
export type { GrindingRequest, GrindingResult, GrindingSuccess, GrindingInput } from './grinding-types';
const TIMEOUT_MS = 60_000;
const PROGRESS_INTERVAL_MS = 100;

/** Freeze newly cloned wire data once so later snapshots can share the history. */
function freezeProgressData<T>(value: T): T {
  if (value && typeof value === 'object' && !Object.isFrozen(value)) {
    Object.freeze(value);
    for (const child of Object.values(value)) freezeProgressData(child);
  }
  return value;
}

/** Compare JSON evidence by value, independent of object key insertion order. */
function sameProgressData(left: unknown, right: unknown): boolean {
  if (left === right) return true;
  if (!left || !right || typeof left !== 'object' || typeof right !== 'object') return false;
  if (Array.isArray(left) || Array.isArray(right)) {
    return Array.isArray(left) && Array.isArray(right) && left.length === right.length
      && left.every((value, index) => sameProgressData(value, right[index]));
  }
  const a = left as Record<string, unknown>, b = right as Record<string, unknown>;
  // Optional undefined properties disappear on the JSON wire.
  const keys = Object.keys(a).filter(key => a[key] !== undefined);
  return keys.length === Object.keys(b).filter(key => b[key] !== undefined).length
    && keys.every(key => Object.hasOwn(b, key) && sameProgressData(a[key], b[key]));
}

/** One bounded, cancellable job; native IPC failures never fall back to JavaScript.
 * Progress snapshots are deeply frozen and share immutable history entries.
 * The validated final report completes the last snapshot before resolution.
 * Consumers must clone before editing. The final result remains a normal object. */
export function planGrindingPath(request: GrindingRequest, signal?: AbortSignal, onProgress?: (diagnostics: GrindingDiagnostics) => void): Promise<GrindingResult> {
  if (signal?.aborted) return Promise.reject(new DOMException('路径规划已取消', 'AbortError'));
  let validated: GrindingRequest;
  try { validated = validateGrindingRequest(request); } catch (error) { return Promise.reject(error); }
  const native = isTauri();
  return new Promise((resolve, reject) => {
    const requestId = crypto.randomUUID();
    let settled = false, worker: Worker | null = null, channel: Channel<GrindingProgress> | null = null;
    let progressEvents: GrindingDiagnosticEvent[] = [];
    let pendingProgress: GrindingDiagnostics | null = null;
    let progressTimer: ReturnType<typeof setTimeout> | null = null;
    let deliveredProgress = false, lastProgressAt = 0;
    let hasBaseMetadata = false, hasStrategyMetadata = false;
    const cleanup = () => {
      clearTimeout(timer); signal?.removeEventListener('abort', abort); worker?.terminate();
      if (progressTimer !== null) clearTimeout(progressTimer);
      progressTimer = null; pendingProgress = null;
      // Tauri owns channel lifetime; dropping the callback also prevents a late
      // native message from retaining or updating the completed UI context.
      if (channel) channel.onmessage = () => {};
      progressEvents = [];
    };
    const stop = (error: Error) => {
      if (settled) return;
      settled = true; cleanup();
      if (native) void invoke('cancel_motion', { requestId }).catch(() => {});
      reject(error);
    };
    const abort = () => stop(new DOMException('路径规划已取消', 'AbortError'));
    const timer = setTimeout(() => stop(new Error('路径规划超时，请减少目标点或调整场景后重试。')), TIMEOUT_MS);
    signal?.addEventListener('abort', abort, { once: true });
    const flushProgress = () => {
      if (progressTimer !== null) clearTimeout(progressTimer);
      progressTimer = null;
      if (settled || !onProgress || !pendingProgress) return;
      const snapshot = pendingProgress;
      pendingProgress = null; deliveredProgress = true;
      try {
        // Existing entries and metadata were cloned/frozen on arrival. Copy
        // only the reference array: cloning 20,000 detailed events repeatedly
        // can take longer than the update interval and starve input handling.
        const events = snapshot.events.slice(); Object.freeze(events);
        const delivered = { ...snapshot, events }; Object.freeze(delivered);
        onProgress(delivered);
      } catch (error) { stop(error instanceof Error ? error : new Error('路径规划进度无法读取。')); }
      finally { lastProgressAt = Date.now(); }
    };
    const accept = (value: unknown) => {
      if (settled) return;
      try {
        const result = validateGrindingResult(value, validated);
        if (onProgress && result.diagnostics) {
          // Tauri orders Channel messages, but a large message fetch can finish
          // after the independent command response. Join the validated terminal
          // report here instead of assuming all deltas have already arrived.
          const { events, ...metadata } = result.diagnostics;
          if (hasBaseMetadata && metadata.basePose === undefined
            || hasStrategyMetadata && metadata.autoStrategy === undefined) throw new Error('路径规划进度上下文缺失。');
          if (progressEvents.length > events.length
            || progressEvents.some((event, index) => !sameProgressData(event, events[index]))) {
            throw new Error('路径规划最终记录与已收到的进度不一致。');
          }
          if (progressEvents.length < events.length) {
            progressEvents.push(...freezeProgressData(structuredClone(events.slice(progressEvents.length))));
          }
          pendingProgress = { ...freezeProgressData(structuredClone(metadata)), events: progressEvents };
        }
        // The last buffered decisions must be observable before completion.
        flushProgress();
        if (settled) return;
        settled = true; cleanup(); resolve(result);
      } catch (error) { stop(error instanceof Error ? error : new Error('路径规划结果无效。')); }
    };
    const progress = (value: unknown) => {
      if (settled || !onProgress) return;
      try {
        const update = value as GrindingProgress;
        if (!update || !Number.isSafeInteger(update.eventOffset) || update.eventOffset !== progressEvents.length
          || !update.diagnostics || !Array.isArray(update.diagnostics.events)
          || progressEvents.length + update.diagnostics.events.length > 20000) throw new Error('路径规划进度记录不连续或无效。');
        // Later metadata still applies to earlier entries. It cannot drop the
        // coordinate frame or strategy needed to interpret retained candidates.
        if (hasBaseMetadata && update.diagnostics.basePose === undefined
          || hasStrategyMetadata && update.diagnostics.autoStrategy === undefined) throw new Error('路径规划进度上下文缺失。');
        // Each event is validated once. Revalidating the full history for every
        // 128-event chunk makes long searches quadratic on the UI thread.
        validateGrindingDiagnostics(update.diagnostics, validated);
        hasBaseMetadata ||= update.diagnostics.basePose !== undefined;
        hasStrategyMetadata ||= update.diagnostics.autoStrategy !== undefined;
        const immutable = freezeProgressData(structuredClone(update.diagnostics));
        progressEvents.push(...immutable.events);
        pendingProgress = { ...immutable, events: progressEvents };
        if (!deliveredProgress) flushProgress();
        else if (progressTimer === null) {
          // Always yield after the first snapshot, even when the previous
          // delivery took a long time; measure the quiet interval after it.
          progressTimer = setTimeout(flushProgress, Math.max(0, PROGRESS_INTERVAL_MS - (Date.now() - lastProgressAt)));
        }
      } catch (error) { stop(error instanceof Error ? error : new Error('路径规划进度无法读取。')); }
    };
    if (signal?.aborted) { abort(); return; }
    if (native) {
      try {
        if (onProgress) { channel = new Channel<GrindingProgress>(); channel.onmessage = progress; }
        void invoke('plan_grinding_path', { requestId, request: validated, ...(channel ? { onProgress: channel } : {}) }).then(accept, error => stop(new Error(typeof error === 'string' ? error : '原生路径规划失败。')));
      } catch (error) { stop(error instanceof Error ? error : new Error('无法建立原生规划进度通道。')); }
      return;
    }
    try {
      worker = new Worker(new URL('./grinding.worker.ts', import.meta.url), { type: 'module' });
      worker.onmessage = (event: MessageEvent<{ requestId: string; result?: unknown; error?: string; progress?: unknown }>) => {
        if (settled || event.data?.requestId !== requestId) return;
        if (event.data.error) stop(new Error(event.data.error));
        else if (Object.hasOwn(event.data, 'progress')) progress(event.data.progress);
        else accept(event.data.result);
      };
      worker.onerror = () => stop(new Error('路径规划计算未完成，请重试。'));
      worker.onmessageerror = () => stop(new Error('路径规划结果无法读取。'));
      worker.postMessage({ requestId, request: validated, ...(onProgress ? { enableProgress: true } : {}) });
    } catch (error) { stop(error instanceof Error ? error : new Error('无法创建路径规划任务。')); }
  });
}
