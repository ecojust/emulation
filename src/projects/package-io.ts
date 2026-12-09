import { invoke } from '@tauri-apps/api/core';
import { nativeDesktop } from '../robot/client';
import { validateProjectPackageFileName } from './package';

export interface ImportedProjectPackage { name: string; bytes: Uint8Array }
export interface ProjectPackageSaveResult { name: string; outcome: 'saved' | 'download-requested'; path?: string }

async function invokePackageCommand<T>(command: string, args?: Record<string, unknown>): Promise<T> {
  try { return await invoke<T>(command, args); }
  catch (cause) {
    // Tauri rejects Result::Err(String) with a string, while the UI displays Error.message.
    throw cause instanceof Error ? cause : new Error(typeof cause === 'string' ? cause : '项目包文件操作失败，请重试。');
  }
}

export async function importProjectPackageFile(): Promise<ImportedProjectPackage | null> {
  if (nativeDesktop) {
    const result = await invokePackageCommand<{ name: string; bytes: number[] } | null>('open_project_package');
    if (result === null) return null;
    if (!result || typeof result.name !== 'string' || !Array.isArray(result.bytes)
      || !result.bytes.every(byte => Number.isInteger(byte) && byte >= 0 && byte <= 255)) throw new Error('项目包读取未返回有效数据。');
    validateProjectPackageFileName(result.name);
    return { name: result.name, bytes: new Uint8Array(result.bytes) };
  }
  return new Promise((resolve, reject) => {
    const input = document.createElement('input'); input.type = 'file'; input.accept = '.epkg'; input.hidden = true;
    let finished = false, reading = false, timer = 0;
    const done = (file: ImportedProjectPackage | null, error?: unknown) => {
      if (finished) return;
      finished = true; clearTimeout(timer); window.removeEventListener('focus', focused); input.remove();
      if (error) reject(error); else resolve(file);
    };
    const focused = () => { timer = window.setTimeout(() => { if (!reading && !input.files?.length) done(null); }, 300); };
    input.addEventListener('cancel', () => done(null), { once: true });
    input.addEventListener('change', () => {
      reading = true; clearTimeout(timer);
      const file = input.files?.[0];
      if (!file) { done(null); return; }
      void (async () => {
        validateProjectPackageFileName(file.name);
        return { name: file.name, bytes: new Uint8Array(await file.arrayBuffer()) };
      })().then(file => done(file)).catch(error => done(null, error));
    }, { once: true });
    window.addEventListener('focus', focused); document.body.append(input);
    try { input.click(); } catch (error) { done(null, error); }
  });
}

export async function saveProjectPackageFile(name: string, bytes: Uint8Array): Promise<ProjectPackageSaveResult | null> {
  validateProjectPackageFileName(name);
  if (nativeDesktop) {
    const result = await invokePackageCommand<{ fileName: string; path: string } | null>('save_project_package', { request: { fileName: name, bytes: Array.from(bytes) } });
    if (result === null) return null;
    if (!result || typeof result.fileName !== 'string' || typeof result.path !== 'string' || !result.path) throw new Error('项目包保存未返回有效结果。');
    validateProjectPackageFileName(result.fileName);
    return { name: result.fileName, path: result.path, outcome: 'saved' };
  }
  const link = document.createElement('a');
  const url = URL.createObjectURL(new Blob([new Uint8Array(bytes)], { type: 'application/octet-stream' }));
  try {
    link.href = url; link.download = name; document.body.append(link); link.click();
  } finally {
    link.remove();
    // The download may acquire its bytes after the click handler returns.
    window.setTimeout(() => URL.revokeObjectURL(url), 60_000);
  }
  return { name, outcome: 'download-requested' };
}
