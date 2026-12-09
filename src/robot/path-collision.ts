import { invoke, isTauri } from '@tauri-apps/api/core';
import { validatePathCollisionRequest, validatePathCollisionResult, type PathCollisionRequest, type PathCollisionResult } from './path-collision-types';
export * from './path-collision-types';

const TIMEOUT_MS = 60_000;
let idleWorker: Worker | undefined;
/** Cancellable native/worker query. Native errors are never replaced with browser results. */
export function checkPathCollisions(request: PathCollisionRequest, signal?: AbortSignal): Promise<PathCollisionResult> {
  if (signal?.aborted) return Promise.reject(new DOMException('模型碰撞检测已取消。', 'AbortError'));
  let snapshot: PathCollisionRequest;
  try { validatePathCollisionRequest(request); snapshot = structuredClone(request); } catch (error) { return Promise.reject(error); }
  const native = isTauri();
  return new Promise((resolve, reject) => {
    const requestId = crypto.randomUUID();
    let settled = false, worker: Worker | undefined;
    const cleanup = (reuse = false) => {
      clearTimeout(timer); signal?.removeEventListener('abort', abort);
      if (worker) {
        worker.onmessage = null; worker.onerror = null; worker.onmessageerror = null;
        if (reuse && !idleWorker) idleWorker = worker; else worker.terminate();
      }
    };
    const stop = (error: Error) => {
      if (settled) return; settled = true; cleanup();
      if (native) void invoke('cancel_motion', { requestId }).catch(() => {});
      reject(error);
    };
    const abort = () => stop(new DOMException('模型碰撞检测已取消。', 'AbortError'));
    const timer = setTimeout(() => stop(new Error('模型碰撞检测超时，未确认路径无碰撞。')), TIMEOUT_MS);
    signal?.addEventListener('abort', abort, { once: true });
    const accept = (value: unknown) => {
      if (settled) return;
      try { const result = validatePathCollisionResult(value, snapshot); settled = true; cleanup(true); resolve(result); }
      catch (error) { stop(error instanceof Error ? error : new Error('模型碰撞检测结果无效。')); }
    };
    if (signal?.aborted) { abort(); return; }
    if (native) {
      void invoke('check_path_collisions', { requestId, request: snapshot }).then(accept, error => stop(new Error(typeof error === 'string' ? error : '原生模型碰撞检测失败。')));
      return;
    }
    try {
      worker = idleWorker ?? new Worker(new URL('./path-collision.worker.ts', import.meta.url), { type: 'module' }); idleWorker = undefined;
      worker.onmessage = (event: MessageEvent<{ requestId?: string; result?: unknown; error?: string }>) => {
        if (settled || event.data?.requestId !== requestId) return;
        if (event.data.error) stop(new Error(event.data.error)); else accept(event.data.result);
      };
      worker.onerror = () => stop(new Error('模型碰撞检测未完成。'));
      worker.onmessageerror = () => stop(new Error('模型碰撞检测结果无法读取。'));
      worker.postMessage({ requestId, request: snapshot });
    } catch (error) { stop(error instanceof Error ? error : new Error('无法创建模型碰撞检测任务。')); }
  });
}
