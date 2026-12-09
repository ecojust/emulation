import { afterEach, beforeEach, expect, it, vi } from 'vitest';
import type { SurfaceProjectionRequest } from '../src/surface/projection-types';
import { planSurfaceProjectionReference } from '../src/surface/projection-reference';
const transport = vi.hoisted(()=>({invoke:vi.fn(),isTauri:vi.fn(()=>true)}));
vi.mock('@tauri-apps/api/core',()=>transport);
import { generateSurfaceProjection } from '../src/surface/projection';
function request(): SurfaceProjectionRequest { return {mesh:{positions:[-10,-10,0,10,-10,0,10,10,0,-10,-10,0,10,10,0,-10,10,0],normals:Array.from({length:6},()=>[0,0,1]).flat()},anchor:{triangleIndex:0,barycentric:[.5,0,.5]},settings:{widthMm:8,heightMm:6,uSpacingMm:3,vSpacingMm:3,offsetMm:10,reverseNormal:false},maxNormalStepDeg:30,maxPoints:256}; }
let worker: ReturnType<typeof vi.fn>;
beforeEach(()=>{ transport.invoke.mockReset();transport.isTauri.mockReturnValue(true);worker=vi.fn();vi.stubGlobal('Worker',worker); });
afterEach(()=>{vi.unstubAllGlobals();vi.useRealTimers();});
it('dispatches Rust projection and never falls back after native failure',async()=>{
  transport.invoke.mockResolvedValue(planSurfaceProjectionReference(request())); expect((await generateSurfaceProjection(request())).status).toBe('success');
  expect(transport.invoke).toHaveBeenCalledWith('generate_surface_projection',expect.objectContaining({request:request()}));
  transport.invoke.mockRejectedValue('native offline'); await expect(generateSurfaceProjection(request())).rejects.toThrow('native offline');expect(worker).not.toHaveBeenCalled();
});
it('rejects invalid/pre-cancelled work and cancels by request ID with late result ignored',async()=>{
  const invalid=request();invalid.settings.uSpacingMm=0;await expect(generateSurfaceProjection(invalid)).rejects.toThrow();
  const aborted=new AbortController();aborted.abort();await expect(generateSurfaceProjection(request(),aborted.signal)).rejects.toMatchObject({name:'AbortError'});expect(transport.invoke).not.toHaveBeenCalled();
  let finish:(value:unknown)=>void=()=>{};transport.invoke.mockImplementation(command=>command==='generate_surface_projection'?new Promise(resolve=>{finish=resolve;}):Promise.resolve());
  const controller=new AbortController(), pending=generateSurfaceProjection(request(),controller.signal), rejected=expect(pending).rejects.toMatchObject({name:'AbortError'}), {requestId}=transport.invoke.mock.calls[0][1];controller.abort();await rejected;expect(transport.invoke).toHaveBeenCalledWith('cancel_motion',{requestId});finish(planSurfaceProjectionReference(request()));
});
it('rejects forged native points and times out unresponsive tasks',async()=>{
  const forged=planSurfaceProjectionReference(request());if(forged.status!=='success')throw new Error(forged.message);forged.points[0].pose.position[2]=1;transport.invoke.mockResolvedValue(forged);await expect(generateSurfaceProjection(request())).rejects.toThrow('锚点');
  vi.useFakeTimers();transport.invoke.mockImplementation(()=>new Promise(()=>{}));const pending=generateSurfaceProjection(request()),rejected=expect(pending).rejects.toThrow('超时');await vi.advanceTimersByTimeAsync(60001);await rejected;expect(worker).not.toHaveBeenCalled();
});
it('ignores stale browser responses and terminates worker after completion',async()=>{
  transport.isTauri.mockReturnValue(false);const instance={onmessage:null as null|((e:MessageEvent)=>void),onerror:null,onmessageerror:null,postMessage:vi.fn(),terminate:vi.fn()};worker.mockImplementation(function(){return instance;});
  const pending=generateSurfaceProjection(request()),sent=instance.postMessage.mock.calls[0][0];instance.onmessage!({data:{requestId:'old',result:planSurfaceProjectionReference(request())}} as MessageEvent);expect(instance.terminate).not.toHaveBeenCalled();instance.onmessage!({data:{requestId:sent.requestId,result:planSurfaceProjectionReference(request())}} as MessageEvent);await pending;expect(instance.terminate).toHaveBeenCalledOnce();expect(transport.invoke).not.toHaveBeenCalled();
});
