import { execFileSync } from 'node:child_process';
import { resolve } from 'node:path';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { planGrindingReference } from '../src/robot/grinding-reference';
import { validateGrindingDiagnostics, validateGrindingResult } from '../src/robot/grinding-validation';
import { getRobotModel } from '../src/robot/model';
import { forwardKinematics, quaternionToMatrix } from '../src/robot/kinematics';
import * as kinematics from '../src/robot/kinematics';
import type { GrindingDiagnosticCandidate, GrindingDiagnosticEvent, GrindingProgress, GrindingRequest, GrindingResult } from '../src/robot/grinding-types';
import type { Vec3 } from '../src/robot/types';
import { composePose } from '../src/workspace/frame-graph';
const model=getRobotModel('irb1100-4-0.58');
function request():GrindingRequest {
  return {robot:{kind:'abb',modelId:model.id},basePose:{position:[0,0,0],orientation:[1,0,0,0]},toolPose:{position:[0,0,0],orientation:[1,0,0,0]},toolRadiusMm:1,startJoints:[0,20,-30,0,40,0],targets:[0,1,2].map(angle=>forwardKinematics(model,[angle,20,-30,0,40,0]).pose),clearanceMm:0,speedMmPerSecond:100,zones:[],autoAdjust:true,autoStrategy:'backtracking',allowDetours:false};
}
function nativePlan(input:GrindingRequest):GrindingResult {
  const executable=process.env.EMULATION_NATIVE_CORE||resolve(process.env.CARGO_TARGET_DIR||'target','debug',process.platform==='win32'?'core-cli.exe':'core-cli');
  const response=JSON.parse(execFileSync(executable,{input:JSON.stringify({op:'grinding',request:input})+'\n',encoding:'utf8',timeout:60000,maxBuffer:32*1024*1024}));
  expect(response.error).toBeUndefined();return validateGrindingResult(response.result,input);
}
function turnFixture():GrindingRequest {
  const input=request();input.startJoints=[0,20,-30,0,40,180];
  input.targets=[180,360,420].map(angle=>forwardKinematics(model,[0,20,-30,0,40,angle]).pose);return input;
}
function cube(center:Vec3,id:string) {
  const corners=[[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]];
  const faces=[[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];
  return {id,positions:faces.flatMap(face=>face.flatMap(corner=>corners[corner].map((v,axis)=>center[axis]+v)))};
}
function middleReplacementFixture():GrindingRequest {
  const input=request();input.checkRobot=false;input.checkTool=true;
  input.toolPose={position:[80,0,20],orientation:[1,0,0,0]};
  const flange=forwardKinematics(model,input.startJoints).pose;
  const tcp=composePose(flange,input.toolPose);
  // Break the mirror-symmetric joint-cost tie so both numeric engines try
  // B(+15°) first, without relying on floating-point sorting roundoff.
  input.targets=[{...tcp,position:[tcp.position[0]-40,tcp.position[1]-1,tcp.position[2]]},tcp,{...tcp,position:[tcp.position[0],tcp.position[1]+20,tcp.position[2]]}];
  const rotation=quaternionToMatrix(tcp.orientation),angle=15*Math.PI/180;
  const offset=[80*Math.cos(angle),80*Math.sin(angle),20];
  const rotatedFlange=input.targets[2].position.map((v,i)=>v-rotation[i*4]*offset[0]-rotation[i*4+1]*offset[1]-rotation[i*4+2]*offset[2]) as Vec3;
  input.collisionMeshes=[flange.position,[flange.position[0],flange.position[1]+20,flange.position[2]] as Vec3,rotatedFlange].map((center,index)=>cube(center,['B0','C0','C15'][index]));
  return input;
}
function candidateKey(candidate:GrindingDiagnosticCandidate|undefined) {
  return candidate ? `${candidate.targetIndex}/${candidate.rollDeg}/${candidate.candidateIndex}` : '';
}
function verifyStepLog(result:GrindingResult,input:GrindingRequest) {
  validateGrindingResult(result,input);
  const trace=result.diagnostics!;
  expect(trace.autoStrategy).toBe(input.autoStrategy);expect(trace.basePose).toEqual(input.basePose);
  expect(trace.events.some(event=>event.code==='select_first'&&event.toCandidate?.targetIndex===0)).toBe(true);
  const attempts=trace.events.filter(event=>event.code==='connection_attempt');expect(attempts.length).toBeGreaterThan(0);
  for(const attempt of attempts) {
    expect(attempt.fromCandidate?.pose.position).toEqual(input.targets[attempt.fromTargetIndex!].position);
    expect(attempt.toCandidate?.pose.position).toEqual(input.targets[attempt.targetIndex!].position);
    expect(attempt.fromCandidate?.joints).toHaveLength(6);expect(attempt.toCandidate?.configuration).toHaveLength(4);
    const after=trace.events.slice(trace.events.indexOf(attempt)+1);
    expect(after.some(event=>event.stage==='connection'&&event.outcome!=='info'&&candidateKey(event.fromCandidate)===candidateKey(attempt.fromCandidate)&&candidateKey(event.toCandidate)===candidateKey(attempt.toCandidate))).toBe(true);
  }
}
afterEach(()=>vi.restoreAllMocks());
describe('sequential automatic planning and step logs',()=>{
  it.each(['global','backtracking'] as const)('%s records selected first candidate and both endpoints of every attempted connection',strategy=>{
    const input=request();input.autoStrategy=strategy;const before=structuredClone(input),result=planGrindingReference(input);
    expect(result.status).toBe('success');expect(input).toEqual(before);verifyStepLog(result,input);
    if(result.status!=='success')return;
    result.waypoints.forEach((point,index)=>{expect(point.pose.position).toEqual(input.targets[index].position);point.pose.orientation.forEach((value,axis)=>expect(value).toBeCloseTo(input.targets[index].orientation[axis],12));});
    expect(result.diagnostics!.events.some(event=>event.code==='expand_rz')).toBe(false);
  });
  it('certifies each edge before descending and backtracks when the next layer exhausts full-turn candidates',()=>{
    const input=turnFixture(),result=planGrindingReference(input);expect(result.status).toBe('success');verifyStepLog(result,input);
    const events=result.diagnostics!.events;
    const backtrack=events.find(event=>event.code==='backtrack'&&event.targetIndex===1)!;
    expect(backtrack).toBeDefined();
    const before=events.slice(0,events.indexOf(backtrack));
    expect(before.some(event=>event.stage==='connection'&&event.outcome==='passed'&&candidateKey(event.toCandidate)===candidateKey(backtrack.toCandidate))).toBe(true);
    expect(before.some(event=>event.stage==='connection'&&event.outcome==='rejected'&&event.targetIndex===2&&candidateKey(event.fromCandidate)===candidateKey(backtrack.toCandidate))).toBe(true);
    expect(events.slice(events.indexOf(backtrack)+1).some(event=>event.code==='select_first')).toBe(true);
    if(result.status==='success') {
      expect(result.waypoints[0].joints[5]).toBeCloseTo(-180);
      expect(result.waypoints[1].joints[5]).toBeCloseTo(0);
      expect(result.waypoints[2].joints[5]).toBeCloseTo(60);
    }
  });
  it.each([['reference',planGrindingReference],['native',nativePlan]] as const)('%s replaces point 2 after every point 3 candidate fails while retaining the same selected first point',(_,plan)=>{
    const input=middleReplacementFixture(),result=plan(input);expect(result.status).toBe('success');verifyStepLog(result,input);
    if(result.status!=='success')return;
    const events=result.diagnostics!.events;
    const backtrack=events.find(event=>event.code==='backtrack'&&event.targetIndex===1)!;
    expect(backtrack).toBeDefined();
    expect(backtrack.fromCandidate!.joints).toEqual(result.waypoints[0].joints);
    expect(backtrack.toCandidate!.rollDeg).toBe(15);
    const prefix=events.slice(0,events.indexOf(backtrack));
    expect(prefix.some(event=>event.stage==='connection'&&event.outcome==='passed'&&candidateKey(event.fromCandidate)===candidateKey(backtrack.fromCandidate)&&candidateKey(event.toCandidate)===candidateKey(backtrack.toCandidate))).toBe(true);
    const nextAttempts=prefix.filter(event=>event.code==='connection_attempt'&&event.targetIndex===2&&candidateKey(event.fromCandidate)===candidateKey(backtrack.toCandidate));
    expect(nextAttempts).toHaveLength(result.diagnostics!.targets[2].accepted);
    for(const attempt of nextAttempts) expect(prefix.some(event=>event.stage==='connection'&&event.outcome==='rejected'&&candidateKey(event.fromCandidate)===candidateKey(attempt.fromCandidate)&&candidateKey(event.toCandidate)===candidateKey(attempt.toCandidate))).toBe(true);
    const replacement=events.slice(events.indexOf(backtrack)+1).find(event=>event.stage==='connection'&&event.outcome==='passed'&&event.targetIndex===1)!;
    expect(replacement.fromCandidate!.joints).toEqual(result.waypoints[0].joints);
    expect(replacement.toCandidate!.joints).toEqual(result.waypoints[1].joints);
    expect(result.diagnostics!.targets.map(point=>point.selected!.rollDeg)).toEqual([0,-15,-15]);
  });
  it.each(['global','backtracking'] as const)('native %s preserves the shared candidate identities and full step contract',strategy=>{
    const input=request();input.autoStrategy=strategy;
    const native=nativePlan(input),reference=planGrindingReference(input);
    expect(native.status).toBe('success');expect(reference.status).toBe('success');verifyStepLog(native,input);
    expect(native.diagnostics!.targets.map(point=>({attempts:point.attempts,accepted:point.accepted,rejected:point.rejected}))).toEqual(reference.diagnostics!.targets.map(point=>({attempts:point.attempts,accepted:point.accepted,rejected:point.rejected})));
    if(native.status==='success'&&reference.status==='success') {
      native.waypoints.forEach((point,index)=>point.joints.forEach((value,axis)=>expect(value).toBeCloseTo(reference.waypoints[index].joints[axis],6)));
    }
  });
  it('streams immutable contiguous chunks with exact final trace and metadata',()=>{
    const input=request(),progress:GrindingProgress[]=[];
    input.targets=Array.from({length:24},(_,i)=>forwardKinematics(model,[i/10,20,-30,0,40,0]).pose);
    const result=planGrindingReference(input,()=>false,update=>progress.push(update));
    expect(result.status).toBe('success');expect(progress.length).toBeGreaterThan(2);
    let offset=0;const events:GrindingDiagnosticEvent[]=[];
    for(const update of progress) {
      expect(update.eventOffset).toBe(offset);expect(update.diagnostics.events.length).toBeLessThanOrEqual(128);
      events.push(...update.diagnostics.events);offset=events.length;
      validateGrindingDiagnostics({...update.diagnostics,events},input);
    }
    expect(events).toEqual(result.diagnostics!.events);
    expect(progress[0].diagnostics.targets.every(target=>target.selected===undefined)).toBe(true);
    expect(progress.at(-1)!.diagnostics.targets).toEqual(result.diagnostics!.targets);
    progress[0].diagnostics.targets[0].position[0]=999999;
    expect(result.diagnostics!.targets[0].position).toEqual(input.targets[0].position);
    expect(progress.at(-1)!.diagnostics.targets[0].position).toEqual(input.targets[0].position);
  });
  it('cancels from live connection progress without returning executable partial paths',()=>{
    let now=0;vi.spyOn(Date,'now').mockImplementation(()=>now+=101);
    let cancel=false;const updates:GrindingProgress[]=[];
    const result=planGrindingReference(request(),()=>cancel,update=>{
      updates.push(update);if(update.diagnostics.events.some(event=>event.code==='connection_attempt'))cancel=true;
    });
    expect(cancel).toBe(true);expect(result).toMatchObject({status:'failure',code:'cancelled'});
    expect(result).not.toHaveProperty('path');expect(result).not.toHaveProperty('waypoints');
    expect(updates.at(-1)!.diagnostics.targets.every(target=>target.selected===undefined)).toBe(true);
    expect(updates.at(-1)!.diagnostics.events.at(-1)?.code).toBe('cancelled');
  });
  it.each(['global','backtracking'] as const)('%s keeps the attempt and outcome together at the diagnostic capacity boundary',strategy=>{
    const input=request();input.autoStrategy=strategy;input.targets=input.targets.slice(0,2);
    const inverse=kinematics.inverseKinematics;
    let calls=0,extraCopies=0;
    vi.spyOn(kinematics,'inverseKinematics').mockImplementation((...args)=>{
      const solutions=inverse(...args);
      // Genuine IK/FK solutions; repeated endpoint candidates fill only the
      // diagnostic recorder and leave the actual two-node path unchanged.
      if(++calls<=2)return Array.from({length:1+(calls===1?extraCopies:0)},()=>solutions[0]);
      return solutions;
    });
    const baseline=planGrindingReference(input);
    expect(baseline.status).toBe('success');
    const beforeAttempt=baseline.diagnostics!.events.findIndex(event=>event.code==='connection_attempt');
    expect(beforeAttempt).toBeGreaterThan(0);
    for(const slots of [2,1,0]) {
      calls=0;extraCopies=19999-slots-beforeAttempt;
      const progress:GrindingProgress[]=[];
      const result=planGrindingReference(input,()=>false,update=>progress.push(update));
      expect(result.status).toBe('success');validateGrindingResult(result,input);
      if(result.status!=='success'||baseline.status!=='success')throw new Error('expected complete unchanged path');
      expect(result.path).toEqual(baseline.path);expect(result.waypoints).toEqual(baseline.waypoints);
      const events=result.diagnostics!.events;
      const connections=events.filter(event=>event.stage==='connection');
      expect(connections).toHaveLength(slots===2?2:0);
      if(slots===2){expect(connections[0].code).toBe('connection_attempt');expect(connections[1].outcome).toBe('passed');}
      expect(events).toHaveLength(20000);expect(events.at(-1)?.code).toBe('success');
      expect(result.diagnostics!.droppedEvents).toBeGreaterThanOrEqual(slots===2?2:3);
      expect(progress.flatMap(update=>update.diagnostics.events)).toEqual(events);
    }
  });
  it('attaches the actual failed pair to scheme 1 backtracking records',()=>{
    const input=request();input.autoStrategy='global';input.startJoints=[-18,20,-30,0,40,0];
    input.targets=[-18,-15,15].map(angle=>forwardKinematics(model,[angle,20,-30,0,40,0]).pose);
    input.collisionMeshes=[cube([280,0,644],'later-edge')];
    const result=planGrindingReference(input);expect(result.status).toBe('success');verifyStepLog(result,input);
    const events=result.diagnostics!.events,backtracks=events.filter(event=>event.code==='backtrack');
    expect(backtracks.length).toBeGreaterThan(0);
    for(const event of backtracks){
      expect(event.fromCandidate).toBeDefined();expect(event.toCandidate).toBeDefined();
      expect(events.slice(0,events.indexOf(event)).some(previous=>previous.stage==='connection'&&previous.outcome==='rejected'&&candidateKey(previous.fromCandidate)===candidateKey(event.fromCandidate)&&candidateKey(previous.toCandidate)===candidateKey(event.toCandidate))).toBe(true);
    }
  });

});
