import { execFileSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { BoxGeometry } from 'three';
import { describe, expect, it } from 'vitest';
import { buildCollisionMesh, buildCollisionMeshModel } from '../src/robot/collision-mesh';
import { linkTransforms } from '../src/robot/collision-geometry';
import { genericCollisionDescriptor, genericCollisionTransforms } from '../src/robot/generic-collision-geometry';
import { checkPathCollisionReference } from '../src/robot/path-collision-geometry';
import { validatePathCollisionRequest, validatePathCollisionResult, type PathCollisionRequest, type PathCollisionResult } from '../src/robot/path-collision-types';
import type { JointAngles, Pose, RobotId } from '../src/robot/types';
const pose:Pose={position:[0,0,0],orientation:[1,0,0,0]};
const binary=process.env.EMULATION_NATIVE_CORE||resolve(process.env.CARGO_TARGET_DIR||'target','debug',process.platform==='win32'?'core-cli.exe':'core-cli');
const native=(request:PathCollisionRequest)=>JSON.parse(execFileSync(binary,{input:JSON.stringify({op:'path_collisions',request})+'\n',encoding:'utf8',timeout:30000,maxBuffer:4*1024*1024}));
function input(modelId:RobotId):PathCollisionRequest{return{modelId,basePose:structuredClone(pose),surfaces:[{id:'fixture',pose:structuredClone(pose),positions:[-300,-300,40,300,-300,40,0,300,40]}],samples:[[0,0,0,0,0,0],[0,10,-10,0,10,0]]};}
for(const id of ['irb1100-4-0.475','irb1100-4-0.58'] as const) describe(`real Rust and browser ${id} collision parity`,()=>{
  it('matches actual pinned robot triangles, far clear, rotated base, and unknown open enclosure',async()=>{
    const files=['base_link',...Array.from({length:6},(_,i)=>'link_'+(i+1))].map(name=>Uint8Array.from(readFileSync(resolve('public/models',id,name+'.stl'))).buffer);
    const model=buildCollisionMeshModel(id,files), options={loadRobot:async()=>({meshes:model.links,transforms:(joints:JointAngles,base:Pose)=>linkTransforms(id,joints,base)})};
    const hit=input(id),far=input(id),moved=input(id),open=input(id); far.surfaces[0].pose.position=[50000,50000,50000];
    moved.basePose={position:[230,-80,65],orientation:[Math.SQRT1_2,0,Math.SQRT1_2,0]}; moved.surfaces[0].pose=structuredClone(moved.basePose);
    open.surfaces[0].positions=[...new BoxGeometry(10000,10000,10000).toNonIndexed().getAttribute('position').array].slice(9);
    for(const [request,status] of [[hit,'collision'],[far,'clear'],[moved,'collision'],[open,'uncertain']] as const){
      const response=native(request); expect(response.error).toBeUndefined(); const actual=validatePathCollisionResult(response.result,request),expected=await checkPathCollisionReference(request,options);
      expect(actual.status).toBe(status); for(const key of ['status','sampleIndex','surfaceId','linkIndex','checkedSamples'] as const) expect(actual[key]).toEqual(expected[key]);
    }
    model.links.forEach(mesh=>mesh.geometry.dispose());
  },30000);
});
it('rejects degenerate imported triangles consistently at both protocol boundaries',()=>{
  const request=input('irb1100-4-0.58'); request.surfaces[0].positions=[0,0,0,0,0,0,0,0,0];
  expect(()=>validatePathCollisionRequest(request)).toThrow('退化'); expect(native(request).error).toBeTruthy();
});
describe('generic mesh descriptor transforms in model path checks',()=>{
  for(const modelId of ['fanuc-crx10ia-l','fanuc-r2000ib-165f','yaskawa-gp7','yaskawa-gp110']) it(modelId+' checks its complete mapped parts under base rotation',async()=>{
    const joints:JointAngles=[10,15,-20,25,30,-35],base:Pose={position:[250,-170,80],orientation:[Math.SQRT1_2,0,0,Math.SQRT1_2]};
    const descriptor=genericCollisionDescriptor(modelId),frames=genericCollisionTransforms(modelId,joints,base),target=frames.at(-1)!;
    const meshes=descriptor.parts.map(()=>buildCollisionMesh(new BoxGeometry(10,10,10)));
    const options={loadRobot:async()=>({meshes,transforms:(values:JointAngles,position:Pose)=>genericCollisionTransforms(modelId,values,position)})};
    const request:PathCollisionRequest={modelId,basePose:base,samples:[joints],surfaces:[{id:'fixture',pose:{position:[target[3],target[7],target[11]],orientation:[1,0,0,0]},positions:[...new BoxGeometry(1,1,1).toNonIndexed().getAttribute('position').array]}]};
    const hit=await checkPathCollisionReference(request,options); expect(hit.status).toBe('collision'); expect(hit.linkIndex).toBeGreaterThanOrEqual(0); expect(hit.linkIndex).toBeLessThan(meshes.length); expect(validatePathCollisionResult(hit,request)).toEqual(hit);
    request.surfaces[0].pose.position=[50000,50000,50000]; expect(await checkPathCollisionReference(request,options)).toMatchObject({status:'clear',checkedSamples:1});
    meshes.forEach(mesh=>mesh.geometry.dispose());
  });
});
