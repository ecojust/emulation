import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
const transport=vi.hoisted(()=>({invoke:vi.fn(),isTauri:vi.fn(()=>true)}));
vi.mock('@tauri-apps/api/core',()=>transport);
import type { PathCollisionRequest, PathCollisionResult } from '../src/robot/path-collision-types';
const input=():PathCollisionRequest=>({modelId:'irb1100-4-0.58',basePose:{position:[0,0,0],orientation:[1,0,0,0]},surfaces:[{id:'model',positions:[0,0,0,1,0,0,0,1,0],pose:{position:[0,0,0],orientation:[1,0,0,0]}}],samples:[[0,0,0,0,0,0]]});
const clear:PathCollisionResult={status:'clear',sampleIndex:null,surfaceId:null,linkIndex:null,checkedSamples:1};
class FakeWorker {
  static created:FakeWorker[]=[]; onmessage:((event:MessageEvent)=>void)|null=null; onerror:(()=>void)|null=null; onmessageerror:(()=>void)|null=null;
  terminate=vi.fn(); postMessage=vi.fn(); constructor(){FakeWorker.created.push(this);}
  reply(result:unknown,requestId=this.postMessage.mock.calls.at(-1)![0].requestId){this.onmessage?.({data:{requestId,result}} as MessageEvent);}
}
beforeEach(()=>{vi.resetModules();vi.clearAllMocks();transport.isTauri.mockReturnValue(true);transport.invoke.mockReset();FakeWorker.created=[];vi.stubGlobal('Worker',FakeWorker);});
afterEach(()=>{vi.useRealTimers();vi.unstubAllGlobals();});
describe('path collision IPC and browser jobs',()=>{
  it('calls real native command shape, clones caller inputs and never falls back on native failure',async()=>{
    const {checkPathCollisions}=await import('../src/robot/path-collision'); transport.invoke.mockResolvedValue(clear);
    const request=input(),pending=checkPathCollisions(request); request.samples[0][0]=33;
    expect(await pending).toEqual(clear); expect(transport.invoke.mock.calls[0][0]).toBe('check_path_collisions'); expect(transport.invoke.mock.calls[0][1].request.samples[0][0]).toBe(0);
    transport.invoke.mockRejectedValue('native failure'); await expect(checkPathCollisions(input())).rejects.toThrow('native failure'); expect(FakeWorker.created).toHaveLength(0);
  });
  it('cancels native work and ignores late results',async()=>{
    const {checkPathCollisions}=await import('../src/robot/path-collision'); let finish!:(value:unknown)=>void;
    transport.invoke.mockImplementation(command=>command==='cancel_motion'?Promise.resolve():new Promise(resolve=>{finish=resolve;}));
    const controller=new AbortController(),pending=checkPathCollisions(input(),controller.signal),assertion=expect(pending).rejects.toMatchObject({name:'AbortError'}); controller.abort(); await assertion; finish(clear);
    expect(transport.invoke).toHaveBeenCalledWith('cancel_motion',{requestId:transport.invoke.mock.calls[0][1].requestId});
  });
  it('rejects forged complete results and timeouts',async()=>{
    const {checkPathCollisions}=await import('../src/robot/path-collision'); transport.invoke.mockResolvedValue({...clear,checkedSamples:0}); await expect(checkPathCollisions(input())).rejects.toThrow('未完整');
    vi.useFakeTimers(); transport.invoke.mockImplementation(()=>new Promise(()=>{})); const pending=checkPathCollisions(input()),assertion=expect(pending).rejects.toThrow('超时'); await vi.advanceTimersByTimeAsync(60_000); await assertion;
  });
  it('reuses verified idle workers but discards cancelled/broken workers and stale messages',async()=>{
    transport.isTauri.mockReturnValue(false); const {checkPathCollisions}=await import('../src/robot/path-collision');
    const first=checkPathCollisions(input()),worker=FakeWorker.created[0]; worker.reply(clear,'obsolete'); expect(worker.terminate).not.toHaveBeenCalled(); worker.reply(clear); expect(await first).toEqual(clear);
    const controller=new AbortController(),second=checkPathCollisions(input(),controller.signal); expect(FakeWorker.created).toHaveLength(1); const assertion=expect(second).rejects.toMatchObject({name:'AbortError'}); controller.abort(); await assertion; expect(worker.terminate).toHaveBeenCalledOnce();
    const third=checkPathCollisions(input()),thirdAssertion=expect(third).rejects.toThrow('无效'); expect(FakeWorker.created).toHaveLength(2); FakeWorker.created[1].reply({...clear,surfaceId:'unknown'}); await thirdAssertion; expect(FakeWorker.created[1].terminate).toHaveBeenCalledOnce();
  });
  it('does not dispatch already-cancelled or invalid batches',async()=>{
    const {checkPathCollisions}=await import('../src/robot/path-collision'); const controller=new AbortController(); controller.abort(); await expect(checkPathCollisions(input(),controller.signal)).rejects.toMatchObject({name:'AbortError'});
    await expect(checkPathCollisions({...input(),samples:[]})).rejects.toThrow('1至256'); expect(transport.invoke).not.toHaveBeenCalled(); expect(FakeWorker.created).toHaveLength(0);
  });
});
