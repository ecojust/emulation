import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
const platform = vi.hoisted(() => ({ nativeDesktop: true, invoke: vi.fn() }));
vi.mock('../src/robot/client', () => ({ get nativeDesktop() { return platform.nativeDesktop; } }));
vi.mock('@tauri-apps/api/core', () => ({ invoke: platform.invoke }));
import { importProjectPackageFile, saveProjectPackageFile } from '../src/projects/package-io';

beforeEach(() => { platform.nativeDesktop = true; platform.invoke.mockReset(); });
afterEach(() => { vi.restoreAllMocks(); vi.unstubAllGlobals(); vi.useRealTimers(); });

describe('project package file delivery', () => {
  it('preserves native binary bytes and the actual Save As filename', async () => {
    const bytes = new Uint8Array([0, 31, 139, 255]);
    platform.invoke.mockResolvedValue({ fileName: 'chosen.EPKG', path: '/chosen/chosen.EPKG' });
    await expect(saveProjectPackageFile('demo.epkg', bytes)).resolves.toEqual({ name: 'chosen.EPKG', path: '/chosen/chosen.EPKG', outcome: 'saved' });
    expect(platform.invoke).toHaveBeenCalledWith('save_project_package', { request: { fileName: 'demo.epkg', bytes: [0, 31, 139, 255] } });
    platform.invoke.mockResolvedValue({ name: 'chosen.EPKG', bytes: [0, 31, 139, 255] });
    await expect(importProjectPackageFile()).resolves.toEqual({ name: 'chosen.EPKG', bytes });
  });
  it('handles native cancellation and never falls back after native failures', async () => {
    platform.invoke.mockResolvedValue(null);
    await expect(importProjectPackageFile()).resolves.toBeNull();
    await expect(saveProjectPackageFile('demo.epkg', new Uint8Array())).resolves.toBeNull();
    platform.invoke.mockRejectedValue(new Error('disk full'));
    await expect(saveProjectPackageFile('demo.epkg', new Uint8Array())).rejects.toThrow('disk full');
    await expect(importProjectPackageFile()).rejects.toThrow('disk full');
    expect(platform.invoke).toHaveBeenCalledTimes(4);
  });
  it('rejects invalid delivery bytes and filenames', async () => {
    for (const value of [undefined, {}, { name: 'x.zip', bytes: [] }, { name: 'x.epkg', bytes: [-1] }, { name: 'x.epkg', bytes: [256] }, { name: 'x.epkg', bytes: [1.5] }]) {
      platform.invoke.mockResolvedValue(value);
      await expect(importProjectPackageFile()).rejects.toThrow();
    }
    for (const value of [undefined, {}, { fileName: 'x.epkg', path: '' }, { fileName: 'x.zip', path: '/x.zip' }]) {
      platform.invoke.mockResolvedValue(value);
      await expect(saveProjectPackageFile('x.epkg', new Uint8Array())).rejects.toThrow();
    }
    platform.invoke.mockClear();
    await expect(saveProjectPackageFile('x.zip', new Uint8Array())).rejects.toThrow();
    expect(platform.invoke).not.toHaveBeenCalled();
  });
  it('keeps native string errors available to the UI without falling back', async () => {
    platform.invoke.mockRejectedValue('无法创建项目包，请检查目录权限');
    await expect(saveProjectPackageFile('x.epkg', new Uint8Array())).rejects.toThrow('无法创建项目包，请检查目录权限');
    platform.invoke.mockRejectedValue('项目包必须使用 .epkg 扩展名');
    await expect(importProjectPackageFile()).rejects.toThrow('项目包必须使用 .epkg 扩展名');
    expect(platform.invoke).toHaveBeenCalledTimes(2);
  });
  it('downloads exact bytes and reports only a browser download request', async () => {
    vi.useFakeTimers(); platform.nativeDesktop = false;
    const link = { href: '', download: '', click: vi.fn(), remove: vi.fn() };
    vi.stubGlobal('document', { createElement: () => link, body: { append: vi.fn() } });
    vi.stubGlobal('window', { setTimeout });
    let blob: Blob | undefined;
    vi.spyOn(URL, 'createObjectURL').mockImplementation(value => { blob = value as Blob; return 'blob:package'; });
    const revoke = vi.spyOn(URL, 'revokeObjectURL').mockImplementation(() => {});
    const bytes = new Uint8Array([0, 1, 127, 128, 255]);
    await expect(saveProjectPackageFile('工位.epkg', bytes)).resolves.toEqual({ name: '工位.epkg', outcome: 'download-requested' });
    expect(new Uint8Array(await blob!.arrayBuffer())).toEqual(bytes);
    expect(link.download).toBe('工位.epkg'); expect(link.click).toHaveBeenCalledOnce();
    expect(platform.invoke).not.toHaveBeenCalled(); expect(revoke).not.toHaveBeenCalled();
    await vi.advanceTimersByTimeAsync(60_000); expect(revoke).toHaveBeenCalledWith('blob:package');
  });
  it('cleans up cancelled browser pickers and reads selected packages without text conversion', async () => {
    platform.nativeDesktop = false;
    const bytes = new Uint8Array([0, 255, 31, 139]);
    const input = Object.assign(new EventTarget(), { files: [] as { name: string; arrayBuffer: () => Promise<ArrayBuffer> }[], click: vi.fn(), remove: vi.fn() });
    vi.stubGlobal('document', { createElement: () => input, body: { append: vi.fn() } });
    vi.stubGlobal('window', Object.assign(new EventTarget(), { setTimeout }));
    const cancelled = importProjectPackageFile(); input.dispatchEvent(new Event('cancel'));
    await expect(cancelled).resolves.toBeNull(); expect(input.remove).toHaveBeenCalledOnce();
    input.files = [{ name: 'x.EPKG', arrayBuffer: async () => bytes.buffer }];
    const opened = importProjectPackageFile(); input.dispatchEvent(new Event('change'));
    await expect(opened).resolves.toEqual({ name: 'x.EPKG', bytes });
    expect(platform.invoke).not.toHaveBeenCalled();
  });
});
