import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
const platform=vi.hoisted(()=>({native:true,invoke:vi.fn()}));
vi.mock('@tauri-apps/api/core',()=>({isTauri:()=>platform.native,invoke:platform.invoke}));
import { savePlanningDiagnostics } from '../src/workspace/planning-diagnostics-io';

beforeEach(()=>{platform.native=true;platform.invoke.mockReset();});
afterEach(()=>{vi.restoreAllMocks();vi.unstubAllGlobals();vi.useRealTimers();});

describe('planning diagnostics file delivery',()=>{
  it('confirms a native save only after receiving the chosen path and passes exact text',async()=>{
    const text='{\n  "对象": "夹具😀",\n  "reason": "uncertain"\n}\n';
    platform.invoke.mockResolvedValue('/chosen/规划诊断.json');
    await expect(savePlanningDiagnostics(text)).resolves.toBe('saved');
    expect(platform.invoke).toHaveBeenCalledExactlyOnceWith('save_planning_diagnostics',{text});
  });
  it('reports native Save As cancellation without claiming a file was saved',async()=>{
    platform.invoke.mockResolvedValue(null);
    await expect(savePlanningDiagnostics('{}')).resolves.toBeNull();
    expect(platform.invoke).toHaveBeenCalledOnce();
  });
  it('preserves native write failures and never tries a browser download',async()=>{
    const createElement=vi.fn();vi.stubGlobal('document',{createElement});
    for(const error of [new Error('destination locked'),'目录不可写']) {
      platform.invoke.mockRejectedValue(error);
      await expect(savePlanningDiagnostics('{}')).rejects.toThrow(error instanceof Error?error.message:error);
    }
    expect(createElement).not.toHaveBeenCalled();expect(platform.invoke).toHaveBeenCalledTimes(2);
  });
  it('rejects malformed native responses without fallback',async()=>{
    const createElement=vi.fn();vi.stubGlobal('document',{createElement});
    for(const response of [undefined,'','   ',false,5,{},[],{path:'/chosen/report.json'}]) {
      platform.invoke.mockResolvedValue(response);
      await expect(savePlanningDiagnostics('{}')).rejects.toThrow('未返回有效结果');
    }
    expect(createElement).not.toHaveBeenCalled();
  });
  it('requests a browser JSON download with exact UTF-8 bytes and delayed URL cleanup',async()=>{
    vi.useFakeTimers();platform.native=false;
    const link={href:'',download:'',click:vi.fn(),remove:vi.fn()},append=vi.fn();
    const createElement=vi.fn(()=>link);
    vi.stubGlobal('document',{createElement,body:{append}});vi.stubGlobal('window',{setTimeout});
    let blob:Blob|undefined;
    vi.spyOn(URL,'createObjectURL').mockImplementation(value=>{blob=value as Blob;return 'blob:diagnostics';});
    const revoke=vi.spyOn(URL,'revokeObjectURL').mockImplementation(()=>{});
    const text='{\r\n  "模型": "工件😀", "joints": [0,1.23456789012345,-20]\r\n}\n';
    await expect(savePlanningDiagnostics(text)).resolves.toBe('download-requested');
    expect(createElement).toHaveBeenCalledWith('a');expect(append).toHaveBeenCalledWith(link);
    expect(blob!.type).toBe('application/json;charset=utf-8');
    expect(new Uint8Array(await blob!.arrayBuffer())).toEqual(new TextEncoder().encode(text));
    expect(link.href).toBe('blob:diagnostics');expect(link.download).toBe('planning-diagnostics.json');
    expect(link.click).toHaveBeenCalledOnce();expect(link.remove).toHaveBeenCalledOnce();
    expect(platform.invoke).not.toHaveBeenCalled();expect(revoke).not.toHaveBeenCalled();
    await vi.advanceTimersByTimeAsync(59_999);expect(revoke).not.toHaveBeenCalled();
    await vi.advanceTimersByTimeAsync(1);expect(revoke).toHaveBeenCalledExactlyOnceWith('blob:diagnostics');
  });
  it('cleans up the temporary browser anchor when download initiation throws',async()=>{
    vi.useFakeTimers();platform.native=false;
    const link={href:'',download:'',click:vi.fn(()=>{throw new Error('download denied');}),remove:vi.fn()};
    vi.stubGlobal('document',{createElement:()=>link,body:{append:vi.fn()}});vi.stubGlobal('window',{setTimeout});
    vi.spyOn(URL,'createObjectURL').mockReturnValue('blob:denied');
    const revoke=vi.spyOn(URL,'revokeObjectURL').mockImplementation(()=>{});
    await expect(savePlanningDiagnostics('{}')).rejects.toThrow('download denied');
    expect(link.remove).toHaveBeenCalledOnce();await vi.advanceTimersByTimeAsync(60_000);
    expect(revoke).toHaveBeenCalledWith('blob:denied');expect(platform.invoke).not.toHaveBeenCalled();
  });
});
