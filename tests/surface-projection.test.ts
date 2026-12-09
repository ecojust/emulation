import { describe, expect, it } from 'vitest';
import { planSurfaceProjectionReference } from '../src/surface/projection-reference';
import type { SurfaceProjectionRequest, SurfaceProjectionSuccess } from '../src/surface/projection-types';
import { validateSurfaceProjectionRequest, validateSurfaceProjectionResult } from '../src/surface/projection-validation';
import { createBuiltinBus, builtinBusDemoPick } from '../src/surface/builtin-bus';
import { surfaceWorldMesh } from '../src/surface/validation';
import { quaternionToMatrix } from '../src/robot/kinematics';

function projectionRequest(): SurfaceProjectionRequest {
  return { mesh: { positions: [-10,-10,0,10,-10,0,10,10,0,-10,-10,0,10,10,0,-10,10,0], normals: [0,0,1,0,0,1,0,0,1,0,0,1,0,0,1,0,0,1] }, anchor: { triangleIndex: 0, barycentric: [.5,0,.5] }, settings: { widthMm: 8,heightMm: 6,uSpacingMm: 3,vSpacingMm: 3,offsetMm: 10,reverseNormal: false }, maxNormalStepDeg: 30,maxPoints: 256 };
}
function generate(request = projectionRequest()): SurfaceProjectionSuccess {
  const result = planSurfaceProjectionReference(request); expect(result.status).toBe('success'); if (result.status !== 'success') throw new Error(result.message);
  validateSurfaceProjectionResult(result,request); return result;
}
describe('rectangle projection geometry', () => {
  it('projects every plane lattice point and preserves fixed roll over serpentine rows', () => {
    const result = generate(); expect(result.points).toHaveLength(12); expect(result.rowOffsets).toEqual([0,4,8]); expect(result.planePose.position).toEqual([0,0,10]);
    expect(result.points.slice(0,4).map(p=>p.pose.position.map(n=>Math.round(n*1e8)/1e8))).toEqual([[-4,-3,0],[-1,-3,0],[2,-3,0],[4,-3,0]]);
    expect(result.points.slice(4,8).map(p=>Math.round(p.pose.position[0]*1e8)/1e8)).toEqual([4,2,-1,-4]);
    for (const point of result.points) expect(point.pose.orientation).toEqual([1,0,0,0]);
  });
  it('uses world geometry and outward click normal including a vertical face', () => {
    const request = projectionRequest();
    request.mesh.positions = request.mesh.positions.map((_,i,positions)=>i%3===0 ? 40 : i%3===1 ? positions[i-1] : positions[i-1]+70);
    request.mesh.normals = request.mesh.normals.map((_,i)=>i%3===0 ? 1 : 0);
    const result = generate(request); expect(result.planePose.position).toEqual([50,0,70]);
    for (const point of result.points) { expect(point.pose.position[0]).toBeCloseTo(40,8); const m = quaternionToMatrix(point.pose.orientation); expect(m[2]).toBeCloseTo(1); expect(m[6]).toBeCloseTo(0); expect(m[10]).toBeCloseTo(0); }
  });
  it('keeps reverse tool normal independent of ray direction and mesh winding', () => {
    const request = projectionRequest(); request.settings.reverseNormal = true; const result = generate(request);
    expect(result.planePose.position).toEqual([0,0,10]); expect(result.points[0].normal).toEqual([0,0,-1]); expect(request.mesh.normals[2]).toBe(1);
  });
  it('ignores closed-model back faces and rejects overlapping same-facing surfaces', () => {
    const request = projectionRequest(), other = request.mesh.positions.slice();
    // Back wall reverses winding and normal; it must not make a solid bus ambiguous.
    for (let i=0;i<other.length;i+=9) { const vertices = [other.slice(i,i+3),other.slice(i+3,i+6),other.slice(i+6,i+9)]; other.splice(i,9,...vertices[0],...vertices[2],...vertices[1]); }
    request.mesh.positions.push(...other.map((n,i)=>i%3===2 ? n-2 : n)); request.mesh.normals.push(...[0,0,-1,0,0,-1,0,0,-1,0,0,-1,0,0,-1,0,0,-1]); generate(request);
    const layered = projectionRequest(); layered.mesh.positions.push(...layered.mesh.positions.map((n,i)=>i%3===2 ? n-2 : n)); layered.mesh.normals.push(...layered.mesh.normals);
    expect(planSurfaceProjectionReference(layered)).toMatchObject({status:'failure',code:'ambiguous_surface'});
  });
  it('projects the builtin coach demonstration patch onto its actual side panel', () => {
    const surface=createBuiltinBus(),pick=builtinBusDemoPick(surface),input=projectionRequest();input.mesh=surfaceWorldMesh(surface);input.anchor=pick;input.settings={widthMm:60,heightMm:40,uSpacingMm:20,vSpacingMm:20,offsetMm:30,reverseNormal:false};
    const result=generate(input);expect(result.points).toHaveLength(12);for(const point of result.points)expect(point.pose.position[0]).toBeCloseTo(382.5,7);
  });
  it('rejects misses and sparse grids crossing holes before producing any partial path', () => {
    const request = projectionRequest(); request.settings.widthMm=30; expect(planSurfaceProjectionReference(request)).toMatchObject({status:'failure',code:'surface_hole'});
    const hole = projectionRequest(); hole.mesh.positions.splice(9); hole.mesh.normals.splice(9); hole.settings.uSpacingMm=8;hole.settings.vSpacingMm=6;
    expect(planSurfaceProjectionReference(hole)).toMatchObject({status:'failure',code:'surface_hole'});
  });
  it('rejects invalid dimensions, missing anchors and excessive density', () => {
    for (const mutate of [(r:SurfaceProjectionRequest)=>{r.settings.widthMm=NaN;},(r:SurfaceProjectionRequest)=>{r.settings.offsetMm=-1;},(r:SurfaceProjectionRequest)=>{r.settings.uSpacingMm=.001;},(r:SurfaceProjectionRequest)=>{r.anchor.triangleIndex=-1;},(r:SurfaceProjectionRequest)=>{r.mesh.normals[2]=-1;}]) { const request=projectionRequest();mutate(request);expect(()=>validateSurfaceProjectionRequest(request)).toThrow(); }
    expect(planSurfaceProjectionReference(projectionRequest(),()=>true)).toMatchObject({status:'failure',code:'cancelled'});
  });
  it('independently rejects forged positions, normals, missing rows and altered plane frames', () => {
    const result=generate();
    for (const mutate of [(r:SurfaceProjectionSuccess)=>{r.points[0].pose.position[2]=1;},(r:SurfaceProjectionSuccess)=>{r.points[0].normal=[0,0,-1];},(r:SurfaceProjectionSuccess)=>{r.points.splice(1,1);},(r:SurfaceProjectionSuccess)=>{r.planePose.position[2]=11;},(r:SurfaceProjectionSuccess)=>{r.points[4].pose.orientation=[0,0,0,1];},(r:SurfaceProjectionSuccess)=>{r.maxOrientationStepDeg=1;}]) {const forged=structuredClone(result);mutate(forged);expect(()=>validateSurfaceProjectionResult(forged,projectionRequest())).toThrow();}
  });
});


it('projects onto meshes beyond 100000 triangles and retains high-index anchors',()=>{
  const request=projectionRequest(),patch=request.mesh,prefix=100_000;
  const positions:number[]=[],normals:number[]=[];
  for(let i=0;i<prefix;i++){positions.push(100,0,0,100,1,0,100,0,1);normals.push(1,0,0,1,0,0,1,0,0);}
  positions.push(...patch.positions);normals.push(...patch.normals);
  request.mesh={positions,normals};request.anchor.triangleIndex+=prefix;
  const result=generate(validateSurfaceProjectionRequest(request));
  expect(result.points).toHaveLength(12);
  expect(result.points.every(point=>point.anchor.triangleIndex>=prefix)).toBe(true);
  expect(result.points[0].pose.position[2]).toBe(0);
});
