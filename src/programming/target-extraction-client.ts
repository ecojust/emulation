import TargetWorker from './target-extraction.worker?worker&inline';
import { snapshotSourceTargetRequest, validateSourceTargetExtraction, type SourceTargetReply, type SourceTargetRequest } from './target-extraction-protocol';
import type { SourceTargetExtraction } from './target-extraction-types';

/** Locally bundled, cancellable analysis; no source is sent outside the desktop. */
export function extractTargetsInWorker(request: SourceTargetRequest, signal?: AbortSignal): Promise<SourceTargetExtraction> {
  return new Promise((resolve, reject) => {
    if (signal?.aborted) { reject(new DOMException('目标提取已取消', 'AbortError')); return; }
    let snapshot: SourceTargetRequest, worker: Worker;
    try { snapshot = snapshotSourceTargetRequest(request); worker = new TargetWorker(); }
    catch (error) { reject(error); return; }
    const requestId = crypto.randomUUID(); let settled = false;
    const finish = (result?: SourceTargetExtraction, error?: unknown) => {
      if (settled) return;
      settled = true; clearTimeout(timer); signal?.removeEventListener('abort', abort); worker.terminate();
      if (error) reject(error); else resolve(result!);
    };
    const abort = () => finish(undefined, new DOMException('目标提取已取消', 'AbortError'));
    const timer = setTimeout(() => finish(undefined, new Error('目标提取超时，请缩小选区后重试。')), 5000);
    signal?.addEventListener('abort', abort, { once: true });
    worker.onmessage = (event: MessageEvent<SourceTargetReply>) => {
      if (event.data?.requestId !== requestId) return;
      try {
        if (event.data.error !== undefined) {
          if (typeof event.data.error !== 'string' || !event.data.error || event.data.error.length > 16384 || event.data.result !== undefined) throw new Error('目标提取返回了无效的错误信息。');
          throw new Error(event.data.error);
        }
        finish(validateSourceTargetExtraction(event.data.result, snapshot));
      } catch (error) { finish(undefined, error); }
    };
    worker.onerror = () => finish(undefined, new Error('本地目标提取线程未能完成。'));
    worker.onmessageerror = () => finish(undefined, new Error('无法读取目标提取结果。'));
    if (signal?.aborted) { abort(); return; }
    try { worker.postMessage({ ...snapshot, requestId }); } catch (error) { finish(undefined, error); }
  });
}
