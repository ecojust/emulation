import { checkPathCollisionReference, type PathCollisionOptions } from './path-collision-geometry';
import type { PathCollisionRequest } from './path-collision-types';

const cache: NonNullable<PathCollisionOptions['cache']> = new Map();
self.onmessage = async (event: MessageEvent<{ requestId: string; request: PathCollisionRequest }>) => {
  const { requestId, request } = event.data;
  try { self.postMessage({ requestId, result: await checkPathCollisionReference(request, { cache }) }); }
  catch (error) { self.postMessage({ requestId, error: error instanceof Error ? error.message : '模型碰撞检测未完成。' }); }
};
