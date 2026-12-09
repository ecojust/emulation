import { invoke, isTauri } from '@tauri-apps/api/core';

/** A native save confirms a write; browsers can only confirm a download request. */
export async function savePlanningDiagnostics(text: string): Promise<'saved' | 'download-requested' | null> {
  if (typeof text !== 'string') throw new Error('规划过程记录必须为文本。');
  if (isTauri()) {
    let result: unknown;
    try { result = await invoke('save_planning_diagnostics', { text }); }
    catch (error) { throw error instanceof Error ? error : new Error(typeof error === 'string' ? error : '规划过程记录保存失败。'); }
    if (result === null) return null;
    if (typeof result !== 'string' || !result.trim()) throw new Error('规划过程记录保存未返回有效结果。');
    return 'saved';
  }
  const link = document.createElement('a');
  const url = URL.createObjectURL(new Blob([text], { type: 'application/json;charset=utf-8' }));
  link.href = url; link.download = 'planning-diagnostics.json';
  try { document.body.append(link); link.click(); }
  finally {
    link.remove();
    // Keep the URL alive while the browser acquires the actual UTF-8 bytes.
    window.setTimeout(() => URL.revokeObjectURL(url), 60_000);
  }
  return 'download-requested';
}
