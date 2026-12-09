import { execFileSync } from 'node:child_process';
import { resolve } from 'node:path';
import { expect, it } from 'vitest';
import { planGrindingReference } from '../src/robot/grinding-reference';
import { validateGrindingResult } from '../src/robot/grinding-validation';
import { getRobotModel } from '../src/robot/model';
import { forwardKinematics, quaternionToMatrix, quaternionDistanceDeg } from '../src/robot/kinematics';
import type { GrindingRequest, GrindingResult } from '../src/robot/grinding-types';
import { composePose } from '../src/workspace/frame-graph';
import type { JointAngles } from '../src/robot/types';
const model=getRobotModel('irb1100-4-0.58');
function request():GrindingRequest {
  return {robot:{kind:'abb',modelId:model.id},basePose:{position:[0,0,0],orientation:[1,0,0,0]},toolPose:{position:[0,0,0],orientation:[1,0,0,0]},toolRadiusMm:1,startJoints:[0,20,-30,0,-40,0],targets:[0,1,2].map(i=>forwardKinematics(model,[i,20,-30,0,40,0] as JointAngles).pose),clearanceMm:0,speedMmPerSecond:100,zones:[],autoAdjust:true,allowDetours:false};
}
function native(request:GrindingRequest):GrindingResult {
  const path=process.env.EMULATION_NATIVE_CORE||resolve(process.env.CARGO_TARGET_DIR||'target','debug',process.platform==='win32'?'core-cli.exe':'core-cli');
  return JSON.parse(execFileSync(path,{input:JSON.stringify({op:'grinding',request})+'\n',encoding:'utf8',timeout:60000,maxBuffer:8*1024*1024})).result;
}
it.each([['reference',planGrindingReference],['native',native]] as const)('%s replans a whole path independently of the current wrist branch and preserves position/normal',(_,plan)=>{
  const input=request(),before=structuredClone(input),result=plan(input);
  expect(result.status,JSON.stringify(result)).toBe('success');if(result.status!=='success')return;
  validateGrindingResult(result,input);expect(input).toEqual(before);
  expect(result.waypoints).toHaveLength(3);
  const branch=result.waypoints[0].configuration![3];
  result.waypoints.forEach((point,i)=>{
    expect(point.configuration![3]).toBe(branch);expect(point.pose.position).toEqual(input.targets[i].position);
    const a=quaternionToMatrix(point.pose.orientation),b=quaternionToMatrix(input.targets[i].orientation);
    expect(Math.hypot(a[2]-b[2],a[6]-b[6],a[10]-b[10])).toBeLessThan(1e-8);
  });
  const altered=structuredClone(result);altered.waypoints[0].pose.orientation=[1,0,0,0];expect(()=>validateGrindingResult(altered,input)).toThrow();
},60000);
it.each([['reference',planGrindingReference],['native',native]] as const)('%s returns no partial result when all candidates collide',(_,plan)=>{
  const input=request();input.zones=[{id:'blocked',enabled:true,centerMm:[0,0,0],sizeMm:[4000,4000,4000]}];
  const result=plan(input);expect(result).toMatchObject({status:'failure',code:'collision',failedTarget:0});expect(result).not.toHaveProperty('path');
},60000);
it('cancels auto search atomically',()=>{const result=planGrindingReference(request(),()=>true);expect(result).toMatchObject({status:'failure',code:'cancelled'});expect(result).not.toHaveProperty('path');});

it.each([['reference',planGrindingReference],['native',native]] as const)('%s rotates local Z to rescue a 15-point colliding path with one continuous configuration',(_,plan)=>{
  const input=request();input.startJoints=[0,20,-30,0,40,0];input.toolPose={position:[80,0,20],orientation:[1,0,0,0]};input.checkRobot=false;input.checkTool=true;
  input.targets=Array.from({length:15},(_,i)=>composePose(forwardKinematics(model,[i/4,20,-30,0,40,0] as JointAngles).pose,input.toolPose));
  const originalFlange=forwardKinematics(model,input.startJoints).pose.position;
  const corners=[[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]];
  const faces=[[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];
  input.collisionMeshes=[{id:'imported-cube',positions:faces.flatMap(f=>f.flatMap(i=>corners[i].map((v,a)=>originalFlange[a]+v*2)))}];
  expect(plan({...input,autoAdjust:false})).toMatchObject({status:'failure',code:'collision'});
  const result=plan(input);expect(result.status,JSON.stringify(result)).toBe('success');if(result.status!=='success')return;
  validateGrindingResult(result,input);expect(result.waypoints).toHaveLength(15);
  expect(result.waypoints.every(p=>p.configuration![3]===result.waypoints[0].configuration![3])).toBe(true);
  expect(quaternionDistanceDeg(result.waypoints[0].pose.orientation,input.targets[0].orientation)).toBeGreaterThan(1);
  expect(result.checkedIntervals).toBeLessThanOrEqual(100000);
},60000);

it.each([['reference',planGrindingReference],['native',native]] as const)('%s selects a different global robot branch when the original robot envelope collides',(_,plan)=>{
  const input=request();input.startJoints=[0,20,-30,0,40,0];
  input.zones=[{id:'robot-obstacle',enabled:true,centerMm:[46.910019834867256,0,455.896132104265],sizeMm:[2,2,2]}];
  const result=plan(input);expect(result.status,JSON.stringify(result)).toBe('success');if(result.status!=='success')return;
  validateGrindingResult(result,input);expect(result.waypoints[0].configuration![3]).not.toBe(0);
  expect(result.waypoints.every(point=>point.configuration![3]===result.waypoints[0].configuration![3])).toBe(true);
},60000);

it.each([['reference',planGrindingReference],['native',native]] as const)('%s keeps robot exclusion-zone checks when imported-model robot participation is disabled',(_,plan)=>{
  const input=request();input.autoAdjust=false;input.startJoints=[0,20,-30,0,40,0];input.checkRobot=false;
  input.zones=[{id:'base-zone',enabled:true,centerMm:[0,0,0],sizeMm:[100,100,100]}];
  expect(plan(input)).toMatchObject({status:'failure',code:'collision'});
});

it.each([['reference',planGrindingReference],['native',native]] as const)('%s makes imported tool-envelope collision opt-in for processing contact',(_,plan)=>{
  const input=request();input.autoAdjust=false;input.startJoints=[0,20,-30,0,40,0];input.checkRobot=true;input.toolPose={position:[0,0,100],orientation:[1,0,0,0]};
  const pose=composePose(forwardKinematics(model,input.startJoints).pose,input.toolPose);input.targets=[pose,pose];
  const [x,y,z]=pose.position;
  input.collisionMeshes=[{id:'contact-plane',positions:[x-2,y-2,z,x+2,y-2,z,x,y+2,z]}];
  expect(plan(input).status).toBe('success');
  expect(plan({...input,checkTool:true})).toMatchObject({status:'failure',code:'collision'});
});
