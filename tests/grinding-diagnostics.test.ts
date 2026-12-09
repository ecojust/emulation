import { execFileSync } from 'node:child_process';
import { resolve } from 'node:path';
import { afterEach, describe, expect, it, vi } from 'vitest';
import * as kinematics from '../src/robot/kinematics';
import { getRobotModel } from '../src/robot/model';
import { PreparedGrindingCollision } from '../src/robot/grinding-collision';
import { planGrindingReference } from '../src/robot/grinding-reference';
import { validateGrindingResult } from '../src/robot/grinding-validation';
import type { GrindingRequest } from '../src/robot/grinding-types';
import type { JointAngles, Vec3 } from '../src/robot/types';

const model = getRobotModel('irb1100-4-0.58');
function request(): GrindingRequest {
  const startJoints: JointAngles = [0,20,-30,0,40,0];
  return {robot:{kind:'abb',modelId:model.id},basePose:{position:[0,0,0],orientation:[1,0,0,0]},toolPose:{position:[0,0,0],orientation:[1,0,0,0]},toolRadiusMm:1,startJoints,targets:[0,1].map(i=>kinematics.forwardKinematics(model,[i,20,-30,0,40,0]).pose),clearanceMm:0,speedMmPerSecond:100,zones:[],autoAdjust:true,allowDetours:false};
}
function cube(center: Vec3, half: number) {
  const p=[[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]];
  const faces=[[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];
  return {id:'open-workpiece',positions:faces.flatMap(f=>f.flatMap(i=>p[i].map((v,a)=>center[a]+half*v)))};
}
afterEach(()=>vi.restoreAllMocks());
describe('planning diagnostic evidence',()=>{
  it('reports all original endpoint candidates and the chosen complete sequence without RZ expansion',()=>{
    const input=request(),result=planGrindingReference(input);
    expect(result.status).toBe('success'); validateGrindingResult(result,input);
    const trace=result.diagnostics!;
    expect(trace.mode).toBe('auto');expect(trace.droppedEvents).toBe(0);
    expect(trace.targets).toHaveLength(input.targets.length);
    for (const point of trace.targets) {
      expect(point.attempts).toBe(1); expect(point.accepted).toBeGreaterThan(0);
      expect(point.accepted+point.rejected).toBe(point.ikSolutions);
      expect(point.selected?.rollDeg).toBe(0);
      expect(trace.events.filter(e=>e.stage==='candidate'&&e.targetIndex===point.targetIndex)).toHaveLength(point.ikSolutions);
    }
    expect(trace.events.some(e=>e.code==='expand_rz')).toBe(false);
    expect(trace.events.some(e=>e.code==='connection_clear')).toBe(true);
    expect(trace.events.at(-1)?.code).toBe('success');
  });
  it('explains each rejected candidate with the actual zone/body and keeps every point summary',()=>{
    const input=request();input.zones=[{id:'fixture-zone',enabled:true,centerMm:[0,0,0],sizeMm:[4000,4000,4000]}];
    const result=planGrindingReference(input);validateGrindingResult(result,input);
    expect(result).toMatchObject({status:'failure',code:'collision',failedTarget:0});
    const trace=result.diagnostics!;
    expect(trace.targets.every(point=>point.attempts===24 && point.accepted===0 && point.ikSolutions===point.rejected)).toBe(true);
    const rejected=trace.events.filter(e=>e.stage==='candidate');
    expect(rejected.length).toBeGreaterThan(0);
    expect(rejected.every(e=>e.outcome==='rejected' && e.joints?.length===6 && e.configuration?.length===4)).toBe(true);
    expect(rejected.every(e=>e.collision?.objectId==='fixture-zone' && e.collision.kind==='zone' && e.collision.reason==='hit')).toBe(true);
    expect(result).not.toHaveProperty('path');
  });
  it('distinguishes unknown mesh interiors from confirmed contact and reports the correct tool index',()=>{
    const input=request(); input.autoAdjust=false; input.checkRobot=false; input.checkTool=true;
    const mesh=cube(kinematics.forwardKinematics(model,input.startJoints).pose.position,100);mesh.positions.length=90;
    input.collisionMeshes=[mesh];
    const result=planGrindingReference(input); validateGrindingResult(result,input);
    expect(result).toMatchObject({status:'failure',code:'uncertain'});
    if(result.status!=='failure')throw new Error('expected failure');
    expect(result.message).toContain('当前机器人起点');expect(result.message).toContain('内外关系无法确定');
    const event=result.diagnostics!.events.at(-1)!;
    expect(event.stage).toBe('start');
    expect(event.collision).toMatchObject({objectId:'open-workpiece',kind:'model',bodyKind:'tool',bodyIndex:7,reason:'uncertain',paddingMm:0});
    expect(result.diagnostics!.targets.every(point=>point.attempts===0)).toBe(true);
  });
  it('returns useful partial trace on cancellation without a selected or executable partial path',()=>{
    let polls=0;const input=request();
    const result=planGrindingReference(input,()=>++polls>80);
    expect(result).toMatchObject({status:'failure',code:'cancelled'});expect(result).not.toHaveProperty('path');
    const trace=result.diagnostics!;
    expect(trace.events.some(event=>event.stage==='ik')).toBe(true);
    expect(trace.targets).toHaveLength(input.targets.length);
    expect(trace.targets.every(point=>point.selected===undefined)).toBe(true);
    expect(trace.events.at(-1)?.code).toBe('cancelled');
  });
  it('reports current graph disconnection after RZ resolved an earlier endpoint collision',()=>{
    const solve=kinematics.inverseKinematics;let calls=0;
    vi.spyOn(kinematics,'inverseKinematics').mockImplementation((...args)=>{
      calls++;
      // Identify the two distinct positions and force disjoint physical branches
      // while still returning genuine FK-valid IK solutions for each target.
      return solve(...args).filter(solution=>solution.configuration[3]===(Math.abs(args[1].position[1])<1e-6?0:1));
    });
    vi.spyOn(PreparedGrindingCollision.prototype,'firstCollision').mockImplementation(()=>calls===2?{objectId:'initial-obstacle',bodyIndex:0,reason:'hit'}:null);
    const input=request(),result=planGrindingReference(input);
    expect(result).toMatchObject({status:'failure',code:'configuration_change',failedTarget:1});
    const trace=result.diagnostics!;
    expect(trace.events.some(e=>e.stage==='candidate'&&e.targetIndex===1&&e.rollDeg===0&&e.code==='collision')).toBe(true);
    expect(trace.targets[1].accepted).toBeGreaterThan(0);
    expect(trace.events.at(-1)?.code).toBe('configuration_change');
  });
  it('retains connection failures and sample location when clear endpoints cannot connect',()=>{
    const input=request();input.autoAdjust=false;
    const joints=[-18,-15,15].map(angle=>[angle,20,-30,0,40,0] as JointAngles);
    input.startJoints=joints[0]; input.targets=joints.map(q=>kinematics.forwardKinematics(model,q).pose);
    input.collisionMeshes=[cube([280,0,644],1)];
    const result=planGrindingReference(input);validateGrindingResult(result,input);
    expect(result).toMatchObject({status:'failure',code:'collision',failedTarget:2});
    const rejected=result.diagnostics!.events.filter(e=>e.stage==='connection'&&e.outcome==='rejected');
    expect(rejected.some(e=>e.targetIndex===2 && e.fromTargetIndex===1 && e.sampleT!==undefined && e.sampleT>0 && e.sampleT<=1 && e.collision?.objectId==='open-workpiece')).toBe(true);
    expect(result.diagnostics!.targets[2].attempts).toBeGreaterThan(0);
  });
  it('bounds detail output while preserving exact point totals and the terminal resource failure',()=>{
    const solve=kinematics.inverseKinematics;
    vi.spyOn(kinematics,'inverseKinematics').mockImplementation((...args)=>{
      const candidate=solve(...args)[0];
      // Stress the trace with repeated blocked candidates; no candidates reach
      // the graph. The real interval budget must still stop the planner.
      return candidate ? Array.from({length:6000},()=>candidate) : [];
    });
    const input=request();input.zones=[{id:'fixture-zone',enabled:true,centerMm:[0,0,0],sizeMm:[4000,4000,4000]}];
    const result=planGrindingReference(input);validateGrindingResult(result,input);
    expect(result).toMatchObject({status:'failure',code:'resource_limit'});
    const trace=result.diagnostics!;
    expect(trace.events).toHaveLength(20000);expect(trace.droppedEvents).toBeGreaterThan(0);
    expect(trace.events.at(-1)?.code).toBe('resource_limit');
    expect(trace.targets.reduce((sum,point)=>sum+point.rejected,0)).toBe(100000);
    expect(trace.targets.every(point=>point.selected===undefined)).toBe(true);
    expect(result).not.toHaveProperty('path');
  });

});

function nativePlan(input: GrindingRequest) {
  const executable=process.env.EMULATION_NATIVE_CORE || resolve(process.env.CARGO_TARGET_DIR || 'target','debug',process.platform==='win32'?'core-cli.exe':'core-cli');
  const response=JSON.parse(execFileSync(executable,{input:JSON.stringify({op:'grinding',request:input})+'\n',encoding:'utf8',timeout:60000,maxBuffer:32*1024*1024}));
  expect(response.error).toBeUndefined();
  return validateGrindingResult(response.result,input);
}
describe('native planning diagnostic contract',()=>{
  it('validates all candidate counts and certified selections from the actual native CLI',()=>{
    const input=request(),native=nativePlan(input),reference=planGrindingReference(input);
    expect(native.status).toBe('success');expect(reference.status).toBe('success');
    if(native.status!=='success')throw new Error('native success required');
    const trace=native.diagnostics!;
    expect(trace.mode).toBe('auto');expect(trace.targets).toHaveLength(input.targets.length);
    expect(trace.droppedEvents).toBe(0);
    for(const [index,point] of trace.targets.entries()) {
      const expected=reference.diagnostics!.targets[index];
      expect(point).toMatchObject({attempts:expected.attempts,ikSolutions:expected.ikSolutions,accepted:expected.accepted,rejected:expected.rejected});
      expect(point.accepted+point.rejected).toBe(point.ikSolutions);
      expect(point.selected).toEqual({joints:native.waypoints[index].joints,configuration:native.waypoints[index].configuration,rollDeg:0});
      expect(trace.events.filter(event=>event.stage==='candidate'&&event.targetIndex===index)).toHaveLength(point.ikSolutions);
      expect(trace.events.some(event=>event.stage==='result'&&event.targetIndex===index&&event.outcome==='passed')).toBe(true);
    }
  });
  it('preserves native mesh uncertainty and the full robot/tool body index through result validation',()=>{
    const input=request();input.autoAdjust=false;input.checkRobot=false;input.checkTool=true;
    const mesh=cube(kinematics.forwardKinematics(model,input.startJoints).pose.position,100);mesh.positions.length=90;input.collisionMeshes=[mesh];
    const native=nativePlan(input),reference=planGrindingReference(input);
    expect(native).toMatchObject({status:'failure',code:'uncertain'});
    const nativeCollision=native.diagnostics!.events.find(event=>event.collision)?.collision;
    const referenceCollision=reference.diagnostics!.events.find(event=>event.collision)?.collision;
    expect(nativeCollision).toEqual(referenceCollision);
    expect(nativeCollision).toMatchObject({kind:'model',objectId:mesh.id,bodyKind:'tool',bodyIndex:7,reason:'uncertain',paddingMm:0});
    expect(native.diagnostics!.targets.every(point=>point.attempts===0&&point.selected===undefined)).toBe(true);
    expect(native).not.toHaveProperty('path');
  });
  it('returns every rejected endpoint summary and matching collision evidence from both engines',()=>{
    const input=request();input.zones=[{id:'fixture-zone',enabled:true,centerMm:[0,0,0],sizeMm:[4000,4000,4000]}];
    const native=nativePlan(input),reference=planGrindingReference(input);
    expect(native).toMatchObject({status:'failure',code:'collision',failedTarget:0});
    const trace=native.diagnostics!;
    expect(trace.targets).toEqual(reference.diagnostics!.targets);
    const candidates=trace.events.filter(event=>event.stage==='candidate');
    expect(candidates).toHaveLength(trace.targets.reduce((sum,point)=>sum+point.ikSolutions,0));
    expect(candidates.every(event=>event.outcome==='rejected'&&event.collision?.objectId==='fixture-zone')).toBe(true);
    expect(candidates[0].collision).toEqual(reference.diagnostics!.events.find(event=>event.stage==='candidate')!.collision);
    expect(trace.targets.every(point=>point.attempts===24&&point.accepted===0&&point.rejected===point.ikSolutions&&point.selected===undefined)).toBe(true);
    expect(native).not.toHaveProperty('path');
  });
});
