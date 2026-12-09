import { execFileSync } from 'node:child_process';
import { existsSync } from 'node:fs';
import { resolve } from 'node:path';
import { describe, expect, it } from 'vitest';
import { createBuiltinBus, builtinBusDemoPick } from '../src/surface/builtin-bus';
import { surfaceWorldMesh } from '../src/surface/validation';
import { quaternionDistanceDeg } from '../src/robot/kinematics';
import { planSurfaceProjectionReference } from '../src/surface/projection-reference';
import { validateSurfaceProjectionResult } from '../src/surface/projection-validation';
import type { SurfaceProjectionRequest, SurfaceProjectionResult } from '../src/surface/projection-types';
const nativePath = process.env.EMULATION_NATIVE_CORE || resolve(process.env.CARGO_TARGET_DIR || 'target','debug',process.platform==='win32'?'core-cli.exe':'core-cli');
function native(request: SurfaceProjectionRequest): SurfaceProjectionResult {
  if (!existsSync(nativePath)) throw new Error(`Build the real native core with cargo build -p emulation-core --bin core-cli --locked: ${nativePath}`);
  const response=JSON.parse(execFileSync(nativePath,{input:JSON.stringify({op:'projection',request})+'\n',encoding:'utf8',timeout:30000,maxBuffer:24*1024*1024}));
  expect(response.error).toBeUndefined();return response.result;
}
function request(): SurfaceProjectionRequest { return {mesh:{positions:[-10,-10,0,10,-10,0,10,10,0,-10,-10,0,10,10,0,-10,10,0],normals:[0,0,1,0,0,1,0,0,1,0,0,1,0,0,1,0,0,1]},anchor:{triangleIndex:0,barycentric:[.5,0,.5]},settings:{widthMm:8,heightMm:6,uSpacingMm:3,vSpacingMm:3,offsetMm:10,reverseNormal:false},maxNormalStepDeg:30,maxPoints:256}; }
function compare(input: SurfaceProjectionRequest) {
  const expected=planSurfaceProjectionReference(input),actual=native(input);expect(actual.status).toBe(expected.status);
  if(actual.status==='failure'||expected.status==='failure'){expect(actual.status).toBe('failure');return;}
  validateSurfaceProjectionResult(actual,input);expect(actual.rowOffsets).toEqual(expected.rowOffsets);expect(actual.points).toHaveLength(expected.points.length);
  actual.points.forEach((p,i)=>{ const e=expected.points[i];p.pose.position.forEach((v,k)=>expect(v).toBeCloseTo(e.pose.position[k],7));expect(quaternionDistanceDeg(p.pose.orientation,e.pose.orientation)).toBeLessThan(1e-4);expect(p.anchor.triangleIndex).toBe(e.anchor.triangleIndex);p.anchor.barycentric.forEach((v,k)=>expect(v).toBeCloseTo(e.anchor.barycentric[k],7)); });
}
describe('real Rust rectangle projection parity',()=>{
  it('matches plane pitch, short remainders and serpentine frame orientation',()=>{compare(request());const input=request();input.settings.uSpacingMm=8;input.settings.vSpacingMm=10;compare(input);input.settings.reverseNormal=true;compare(input);});
  it('matches vertical world-space planes and varying smooth normals',()=>{
    const vertical=request();vertical.mesh.positions=vertical.mesh.positions.map((_,i,p)=>i%3===0?40:i%3===1?p[i-1]:p[i-1]+70);vertical.mesh.normals=vertical.mesh.normals.map((_,i)=>i%3===0?1:0);compare(vertical);
    const curved=request();for(let i=0;i<curved.mesh.positions.length;i+=3){const x=curved.mesh.positions[i],normal=[x*.01,0,1],length=Math.hypot(...normal);curved.mesh.normals.splice(i,3,...normal.map(v=>v/length));}compare(curved);
  });
  it('matches the builtin coach side patch with actual closed vehicle geometry',()=>{const bus=createBuiltinBus(),input=request();input.mesh=surfaceWorldMesh(bus);input.anchor=builtinBusDemoPick(bus);input.settings={widthMm:60,heightMm:40,uSpacingMm:20,vSpacingMm:20,offsetMm:30,reverseNormal:false};compare(input);});
  it('rejects holes, back-of-plane misses, overlapping layers and excessive grids',()=>{
    const hole=request();hole.mesh.positions.splice(9);hole.mesh.normals.splice(9);compare(hole);
    const layers=request();layers.mesh.positions.push(...layers.mesh.positions.map((v,i)=>i%3===2?v-1:v));layers.mesh.normals.push(...layers.mesh.normals);compare(layers);
    const excess=request();excess.settings.uSpacingMm=.001;compare(excess);
  });
});
