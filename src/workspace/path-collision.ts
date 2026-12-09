import type { SceneSurface } from '../surface/types';
import { surfaceWorldMesh } from '../surface/validation';

import { validatePathCollisionSettings, type PathCollisionSettings } from './path-collision-settings';

/** Same participant settings as the Path inspector and runtime collision checks. */
export type PathCollisionSelection = PathCollisionSettings;
export const validatePathCollisionSelection = validatePathCollisionSettings;

/** Preserve actual triangles and apply model placement once. Hidden selections still participate. */
export function pathCollisionMeshes(selection: PathCollisionSelection, surfaces: readonly SceneSurface[]): { id: string; positions: number[] }[] {
  const checked = validatePathCollisionSelection(selection);
  if (!checked.robot && checked.tool !== true) return [];
  const byId = new Map(surfaces.map(surface => [surface.id, surface]));
  return checked.surfaceIds.map(id => {
    const surface = byId.get(id);
    if (!surface) throw new Error(`碰撞检测模型 ${id} 已删除，请重新选择路径碰撞元素。`);
    return { id, positions: surfaceWorldMesh(surface).positions };
  });
}
