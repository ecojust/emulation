/// <reference lib="webworker" />
import { planSurfaceProjectionReference } from './projection-reference';
import type { SurfaceProjectionRequest } from './projection-types';
const scope = self as unknown as DedicatedWorkerGlobalScope;
scope.onmessage = (event: MessageEvent<{ requestId: string; request: SurfaceProjectionRequest }>) => {
  const { requestId, request } = event.data;
  try { scope.postMessage({ requestId, result: planSurfaceProjectionReference(request) }); }
  catch (error) { scope.postMessage({ requestId, error: error instanceof Error ? error.message : '矩形投影失败。' }); }
};
