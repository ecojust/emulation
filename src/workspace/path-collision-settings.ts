/** Participants selected for this Path's runtime collision checks. */
export interface PathCollisionSettings {
  readonly robot: boolean;
  /** Optional tool-envelope checks against selected models; off for intentional surface contact. */
  readonly tool?: boolean;
  /** Keep missing IDs so a deleted participant cannot silently disable a check. */
  readonly surfaceIds: readonly string[];
}

/** Older projects keep their existing robot checks; imported models are opt-in. */
export const DEFAULT_PATH_COLLISION_SETTINGS: PathCollisionSettings = Object.freeze({
  robot: true, surfaceIds: Object.freeze([] as string[]),
});

export function validatePathCollisionSettings(value: unknown): PathCollisionSettings {
  if (!value || typeof value !== 'object' || Array.isArray(value)) throw new Error('Path碰撞检测设置无效。');
  const raw = value as Record<string, unknown>;
  if (typeof raw.robot !== 'boolean' || raw.tool !== undefined && typeof raw.tool !== 'boolean' || !Array.isArray(raw.surfaceIds)) throw new Error('Path碰撞检测设置需要有效的机器人／工具开关和模型列表。');
  const ids = Array.from(raw.surfaceIds);
  if (ids.some(id => typeof id !== 'string' || !id.trim() || id.length > 128
    || ['__proto__', 'constructor', 'prototype'].includes(id) || /[\x00-\x1f\x7f]/.test(id))) {
    throw new Error('Path碰撞检测模型标识无效。');
  }
  if (new Set(ids).size !== ids.length) throw new Error('Path碰撞检测模型标识不能重复。');
  return Object.freeze({ robot: raw.robot, ...(raw.tool === undefined ? {} : { tool: raw.tool as boolean }), surfaceIds: Object.freeze(ids as string[]) });
}

export function getPathCollisionSettings(path: { readonly collision?: PathCollisionSettings }): PathCollisionSettings {
  return path.collision ?? DEFAULT_PATH_COLLISION_SETTINGS;
}
