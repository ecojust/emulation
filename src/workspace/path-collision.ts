import type { SceneSurface } from '../surface/types';
import { surfaceWorldMesh } from '../surface/validation';

/** The tool is always checked; robot selects its links in addition to the tool. */
export interface PathCollisionSelection {
  readonly robot: boolean;
  readonly surfaceIds: readonly string[];
}

export function validatePathCollisionSelection(value: unknown): PathCollisionSelection {
  const selection = value as PathCollisionSelection | null;
  if (!selection || typeof selection.robot !== 'boolean' || !Array.isArray(selection.surfaceIds)
    || !Array.from(selection.surfaceIds).every(id => typeof id === 'string' && id.trim() && id.length <= 128
      && !['__proto__', 'constructor', 'prototype'].includes(id))
    || new Set(selection.surfaceIds).size !== selection.surfaceIds.length) throw new Error('路径碰撞元素无效，请重新选择机器人和工件模型。');
  return Object.freeze({ robot: selection.robot, surfaceIds: Object.freeze([...selection.surfaceIds]) });
}

/** Preserve actual triangles and apply model placement once. Hidden selections still participate. */
export function pathCollisionMeshes(selection: PathCollisionSelection, surfaces: readonly SceneSurface[]): { id: string; positions: number[] }[] {
  const checked = validatePathCollisionSelection(selection), byId = new Map(surfaces.map(surface => [surface.id, surface]));
  return checked.surfaceIds.map(id => {
    const surface = byId.get(id);
    if (!surface) throw new Error(`碰撞检测模型 ${id} 已删除，请重新选择路径碰撞元素。`);
    return { id, positions: surfaceWorldMesh(surface).positions };
  });
}
