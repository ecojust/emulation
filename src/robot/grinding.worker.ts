/// <reference lib="webworker" />
import { planGrindingReference } from './grinding-reference';
import type { GrindingRequest } from './grinding-types';
const scope = self as unknown as DedicatedWorkerGlobalScope;
scope.onmessage = (event: MessageEvent<{ requestId: string; request: GrindingRequest; enableProgress?: boolean }>) => {
  const { requestId, request, enableProgress } = event.data;
  try { scope.postMessage({ requestId, result: planGrindingReference(request, undefined,
    enableProgress ? progress => scope.postMessage({ requestId, progress }) : undefined) }); }
  catch (error) { scope.postMessage({ requestId, error: error instanceof Error ? error.message : '路径规划失败。' }); }
};
