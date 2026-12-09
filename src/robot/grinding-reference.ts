import { PreparedGrindingCollision } from './grinding-collision';
import { getRobotModel } from './model';
import { forwardKinematics, inverseKinematics, jointsWithinLimits, matrixToQuaternion, multiplyMatrices, normalizeQuaternion, quaternionDistanceDeg, quaternionToMatrix, slerpQuaternion } from './kinematics';
import { getConfiguration } from './configuration';
import { forwardGenericUnchecked, GenericMotionCancelled, genericJointsWithinLimits, solveGenericTaskUnchecked } from './generic-kinematics';
import { intersectsDangerZone, linkBoundingBoxes, type LinkBoundingBox } from './collision-geometry';
import { GRINDING_LIMITS as LIMIT, validateGrindingRequest } from './grinding-validation';
import type { GrindingCollisionDiagnostic, GrindingDiagnosticCandidate, GrindingDiagnosticEvent, GrindingDiagnostics, GrindingProgress, GrindingFailure, GrindingRequest, GrindingResult, GrindingSuccess, GrindingWaypoint } from './grinding-types';
import type { JointAngles, Mat4, MotionSample, Pose, Quaternion, RobConf, Vec3 } from './types';

const IDENTITY: Mat4 = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
const norm = (value: readonly number[]) => Math.hypot(...value);
class PlanningFailure extends Error {
  constructor(readonly code: string, message: string, public failedTarget?: number, readonly collision?: GrindingCollisionDiagnostic, public sampleT?: number) { super(message); }
}
const fail = (code: string, message: string): never => { throw new PlanningFailure(code, message); };
const MAX_DIAGNOSTIC_EVENTS = 20_000;
function diagnosticEvent(diagnostics: GrindingDiagnostics, event: GrindingDiagnosticEvent, terminal=false) {
  // Preserve one slot for the final outcome without replacing streamed events.
  if (diagnostics.events.length < MAX_DIAGNOSTIC_EVENTS - (terminal ? 0 : 1)) diagnostics.events.push(event);
  else diagnostics.droppedEvents++;
}
/** Progress carries immutable deltas, while the final result retains the full bounded trace. */
class DiagnosticProgress {
  private offset = 0;
  private lastEmit = 0;
  constructor(readonly diagnostics: GrindingDiagnostics, readonly callback?: (progress: GrindingProgress) => void) {}
  flush(force = false) {
    if (!this.callback) return;
    const pending = this.diagnostics.events.length - this.offset;
    if (!force && pending < 128 && Date.now() - this.lastEmit < 100) return;
    do {
      const end = Math.min(this.offset + 128, this.diagnostics.events.length);
      const progress = structuredClone({eventOffset:this.offset,diagnostics:{...this.diagnostics,events:this.diagnostics.events.slice(this.offset,end)}});
      this.offset = end;
      this.lastEmit = Date.now();
      this.callback(progress);
    } while (this.offset < this.diagnostics.events.length);
  }
}
function failureEvent(error: PlanningFailure): Pick<GrindingDiagnosticEvent, 'code' | 'message' | 'collision' | 'sampleT'> {
  return { code: error.code, message: error.message, ...(error.collision ? {collision: error.collision} : {}), ...(error.sampleT !== undefined ? {sampleT:error.sampleT} : {}) };
}
function poseMatrix(pose: Pose): Mat4 {
  const m = quaternionToMatrix(pose.orientation);
  for (let i = 0; i < 3; i++) m[i * 4 + 3] = pose.position[i];
  return m;
}
const matrixPose = (m: Mat4): Pose => ({ position: [m[3], m[7], m[11]], orientation: matrixToQuaternion(m) });
function inverse(m: Mat4): Mat4 {
  const out = [...IDENTITY];
  for (let row = 0; row < 3; row++) {
    for (let col = 0; col < 3; col++) out[row * 4 + col] = m[col * 4 + row];
    out[row * 4 + 3] = -[0, 1, 2].reduce((sum, k) => sum + out[row * 4 + k] * m[k * 4 + 3], 0);
  }
  return out;
}
function rotation(axis: Vec3, degrees: number): Mat4 {
  const [x, y, z] = axis, s = Math.sin(degrees * Math.PI / 180), c = Math.cos(degrees * Math.PI / 180), d = 1 - c;
  return [c+x*x*d,x*y*d-z*s,x*z*d+y*s,0,y*x*d+z*s,c+y*y*d,y*z*d-x*s,0,z*x*d-y*s,z*y*d+x*s,c+z*z*d,0,0,0,0,1];
}
function transformedBox(m: Mat4, center: Vec3, half: Vec3, index = 0): LinkBoundingBox {
  return { index, centerMm: [0, 1, 2].map(row => m[row * 4 + 3] + center.reduce((sum, p, k) => sum + m[row * 4 + k] * p, 0)) as Vec3,
    axes: [[m[0], m[4], m[8]], [m[1], m[5], m[9]], [m[2], m[6], m[10]]], halfSizeMm: half };
}
interface Leg { samples: MotionSample[]; duration: number; length: number; cost: number }
const sameJoints = (a: JointAngles, b: JointAngles) => a.every((v,i) => Math.abs(v-b[i]) <= 0.001);
const compareJoints = (a: JointAngles, b: JointAngles) => a.map((v,i) => v-b[i]).find(v => v !== 0) ?? 0;
const jointCost = (a: JointAngles,b: JointAngles) => a.reduce((sum,v,i) => sum + Math.abs(v-b[i]) * (i >= 3 ? 1.5 : 1),0);
class Context {
  base: Mat4; baseInverse: Mat4; tool: Mat4; toolInverse: Mat4;
  radiusBound: number; speedLimits: number[];
  ikCalls = 0; checkedIntervals = 0;
  collision: PreparedGrindingCollision;
  constructor(readonly request: GrindingRequest, readonly cancel: () => boolean, readonly diagnostics: GrindingDiagnostics, readonly progress: DiagnosticProgress) {
    this.collision = new PreparedGrindingCollision(request.collisionMeshes ?? [], cancel);
    this.base = poseMatrix(request.basePose); this.baseInverse = inverse(this.base);
    this.tool = poseMatrix(request.toolPose); this.toolInverse = inverse(this.tool);
    let reach = 0;
    if (request.robot.kind === 'abb') {
      const model = getRobotModel(request.robot.modelId);
      if (!jointsWithinLimits(model, request.startJoints)) fail('joint_limit', '起点关节超出限位。');
      const boxes = linkBoundingBoxes(model.id, [0, 0, 0, 0, 0, 0]);
      reach = 2 * model.dh.reduce((sum, row) => sum + Math.hypot(row.aMm, row.dMm), 0)
        + Math.max(...boxes.map(box => norm(box.centerMm) + norm(box.halfSizeMm)));
      this.speedLimits = model.limits.map(limit => limit.maxSpeedDeg);
    } else {
      const { chain, bodies } = request.robot;
      if (!genericJointsWithinLimits(chain, request.startJoints)) fail('joint_limit', '起点关节超出限位。');
      reach = chain.steps.reduce((sum, step) => sum + Math.hypot(step.origin[3], step.origin[7], step.origin[11]), 0)
        + Math.max(...bodies.map(body => norm(body.centerMm) + norm(body.halfSizeMm)));
      this.speedLimits = chain.limits.map(limit => limit.maxSpeedDeg);
    }
    this.radiusBound = reach + norm(request.toolPose.position) + Math.sqrt(3) * Math.max(request.toolRadiusMm, 1e-6);
  }
  syncProgress(force = false) {
    this.diagnostics.ikCalls=this.ikCalls; this.diagnostics.checkedIntervals=this.checkedIntervals;
    this.progress.flush(force);
  }
  event(event: GrindingDiagnosticEvent, terminal=false) { diagnosticEvent(this.diagnostics, event, terminal); this.syncProgress(); }
  check() { if (this.cancel()) fail('cancelled', '路径规划已取消，未返回部分结果。'); this.syncProgress(); }
  flange(q: JointAngles): Mat4 {
    this.check();
    return this.request.robot.kind === 'abb' ? forwardKinematics(getRobotModel(this.request.robot.modelId), q).frames[6]
      : forwardGenericUnchecked(this.request.robot.chain, q, this.cancel).transform;
  }
  tcp(q: JointAngles): Pose { return matrixPose(multiplyMatrices(multiplyMatrices(this.base, this.flange(q)), this.tool)); }
  config(q: JointAngles): RobConf | null {
    if (this.request.robot.kind !== 'abb') return null;
    const model = getRobotModel(this.request.robot.modelId), result = getConfiguration(model, q, forwardKinematics(model, q));
    if (result.singular) fail('singular_path', '路径进入奇异区域，未生成连续路径。');
    return result.configuration;
  }
  ikCandidates(pose: Pose, seed: JointAngles, explore: boolean): JointAngles[] {
    this.check();
    const baseTcp = matrixPose(multiplyMatrices(this.baseInverse,poseMatrix(pose)));
    const target = matrixPose(multiplyMatrices(poseMatrix(baseTcp),this.toolInverse));
    let candidates: JointAngles[] = [];
    const budget = () => { this.check(); if (++this.ikCalls > LIMIT.ikCalls) fail('resource_limit','路径搜索达到逆解预算，未返回部分路径。'); };
    if (this.request.robot.kind === 'abb') {
      budget(); const config = this.config(seed); if (!config) fail('singular_path','起点没有有效机器人配置。');
      // Only cfX denotes a physical branch; quadrant counters may change smoothly.
      candidates = inverseKinematics(getRobotModel(this.request.robot.modelId),target,seed).filter(solution => solution.configuration[3] === config![3]).map(solution => solution.joints);
    } else {
      const { chain } = this.request.robot, seeds = [seed];
      if (explore) for (let axis = 0; axis < 6; axis++) for (const offset of [-10,10]) { const next = [...seed] as JointAngles; next[axis] = Math.max(chain.limits[axis].minDeg,Math.min(chain.limits[axis].maxDeg,next[axis]+offset)); seeds.push(next); }
      for (const trial of seeds) { budget(); const q = solveGenericTaskUnchecked(chain,baseTcp,trial,this.tool,false,this.cancel); if (q && !candidates.some(old => sameJoints(old,q))) candidates.push(q); }
    }
    const hadCandidates = candidates.length > 0;
    candidates = candidates.filter(q => q.every((v,i) => Math.abs(v-seed[i]) <= LIMIT.jointStepDeg + 1e-8));
    if (hadCandidates && !candidates.length) fail('configuration_change','相邻采样关节变化超过15°，需要细化路径。');
    candidates.sort((a,b) => jointCost(seed,a)-jointCost(seed,b) || compareJoints(a,b));
    if (!candidates.length) fail('unreachable','未找到保持目标姿态且连续的逆解，不能跳换关节分支。');
    return candidates;
  }
  boxes(q: JointAngles): LinkBoundingBox[] {
    this.check();
    let boxes: LinkBoundingBox[];
    if (this.request.robot.kind === 'abb') {
      boxes = linkBoundingBoxes(this.request.robot.modelId, q).map(box => {
        const a = box.axes, p = box.centerMm;
        const m = [a[0][0],a[1][0],a[2][0],p[0],a[0][1],a[1][1],a[2][1],p[1],a[0][2],a[1][2],a[2][2],p[2],0,0,0,1];
        return transformedBox(multiplyMatrices(this.base, m), [0, 0, 0], box.halfSizeMm, box.index);
      });
    } else {
      const { chain, bodies } = this.request.robot, frames: Mat4[] = [[...IDENTITY]];
      let m = [...IDENTITY];
      for (const step of chain.steps) {
        this.check(); m = multiplyMatrices(m, step.origin);
        if (step.jointIndex !== null) m = multiplyMatrices(m, rotation(step.axis, q[step.jointIndex]));
        frames.push(m);
      }
      boxes = bodies.map((body, i) => transformedBox(multiplyMatrices(this.base, frames[body.stepIndex]), body.centerMm, body.halfSizeMm, i));
    }
    const offset = this.request.toolPose.position, radius = Math.max(this.request.toolRadiusMm, 1e-6);
    boxes.push(transformedBox(multiplyMatrices(this.base, this.flange(q)), offset.map(v => v / 2) as Vec3, offset.map(v => Math.abs(v) / 2 + radius) as Vec3));
    return boxes;
  }
  obstruction(boxes: LinkBoundingBox[], padding: number): GrindingCollisionDiagnostic | null {
    const toolIndex = boxes.length - 1, start = this.request.checkRobot === false ? toolIndex : 0;
    const meshBoxes = boxes.slice(start, this.request.checkTool === true ? boxes.length : toolIndex);
    const hit = this.collision.firstCollision(meshBoxes, padding);
    if (hit) {
      const bodyIndex = start + hit.bodyIndex;
      return { ...hit, kind: 'model', bodyIndex, bodyKind: bodyIndex === toolIndex ? 'tool' : 'robot', paddingMm: padding };
    }
    for (const [bodyIndex, box] of boxes.entries()) for (const zone of this.request.zones) {
      this.check();
      if (zone.enabled && intersectsDangerZone({ ...box, halfSizeMm: box.halfSizeMm.map(value => value + padding) as Vec3 }, zone)) {
        return { kind: 'zone', objectId: zone.id, bodyIndex, bodyKind: bodyIndex === toolIndex ? 'tool' : 'robot', reason: 'hit', paddingMm: padding };
      }
    }
    return null;
  }
  clear(boxes: LinkBoundingBox[], padding: number): boolean { return this.obstruction(boxes, padding) === null; }
  certify(a: JointAngles, b: JointAngles, depth = 0, expected: [Quaternion, Quaternion] | null = null) {
    this.check();
    if (++this.checkedIntervals > LIMIT.intervalChecks) fail('resource_limit', '连续包络检查达到预算，不能确认路径安全。');
    const mid = a.map((value, i) => (value + b[i]) / 2) as JointAngles;
    const boxes = this.boxes(mid), sweep = this.radiusBound * a.reduce((sum, value, i) => sum + Math.abs(value - b[i]) * Math.PI / 180, 0) / 2;
    const expectedMid = expected ? slerpQuaternion(expected[0],expected[1],0.5) : null;
    if (this.request.robot.kind === 'abb' && this.config(mid)?.[3] !== this.config(a)?.[3]) fail('configuration_change','关节插值跨越机器人分支，未生成路径。');
    let orientationClear = true;
    if (expected) {
      const error = quaternionDistanceDeg(this.tcp(mid).orientation,expectedMid!);
      if (error > 0.1 + 1e-8) fail('orientation_tolerance','关节插值偏离目标姿态插值超过0.1°，需要细化路径。');
      orientationClear = error + a.reduce((sum,value,i) => sum+Math.abs(value-b[i]),0)/2 + quaternionDistanceDeg(expected[0],expected[1])/2 <= 0.1;
    }
    if (orientationClear && this.clear(boxes, this.request.clearanceMm + sweep + 1e-7)) return;
    const obstruction = this.obstruction(boxes, this.request.clearanceMm);
    if (obstruction) {
      const body = obstruction.bodyKind === 'tool' ? '工具包络' : `机器人包络 #${obstruction.bodyIndex+1}`;
      const object = `${obstruction.kind === 'zone' ? '禁入区' : '模型'}「${obstruction.objectId}」`;
      const message = obstruction.reason === 'uncertain'
        ? `${body}与${object}的内外关系无法确定（开放网格或射线判定不一致），不能证明分离；检查间距 ${obstruction.paddingMm} mm。`
        : `${body}与${object}在 ${obstruction.paddingMm} mm 检查间距下相交或包含；这是保守包络判定。`;
      throw new PlanningFailure(obstruction.reason === 'uncertain' ? 'uncertain' : 'collision', message, undefined, obstruction);
    }
    if (depth >= LIMIT.certDepth) fail('uncertain', '连续运动包络或姿态插值无法在检查精度内完成验证，未生成路径。');
    this.certify(a,mid,depth+1,expected ? [expected[0],expectedMid!] : null); this.certify(mid,b,depth+1,expected ? [expectedMid!,expected[1]] : null);
  }
  legs(start: JointAngles,target: Pose,explore: boolean): Leg[] {
    const origin = this.tcp(start), length = norm(target.position.map((v,i) => v-origin.position[i]));
    const angle = quaternionDistanceDeg(origin.orientation,target.orientation);
    const initial = Math.max(1,Math.ceil(length/LIMIT.translationStepMm),Math.ceil(angle/LIMIT.orientationStepDeg));
    let lastError = new PlanningFailure('unreachable','未找到连续运动。');
    for (let refinement = 0; refinement <= LIMIT.legRefinements; refinement++) {
      const count = initial * 2 ** refinement; if (count >= LIMIT.samples) fail('sample_limit','单段路径超过采样上限。');
      try { return this.legsAtResolution(start,origin,target,length,angle,count,explore); }
      catch (error) { if (error instanceof PlanningFailure && ['orientation_tolerance','configuration_change'].includes(error.code)) lastError = error; else throw error; }
    }
    throw lastError;
  }
  legsAtResolution(start: JointAngles,origin: Pose,target: Pose,length: number,angle: number,count: number,explore: boolean): Leg[] {
    let beam: Leg[] = [{ samples: [],duration: Math.max(length/this.request.speedMmPerSecond,angle/500,0.001),length,cost:length*0.01 }];
    for (let index = 1; index <= count; index++) {
      this.check(); const t = index/count;
      const wanted: Pose = { position: origin.position.map((v,i) => v+t*(target.position[i]-v)) as Vec3,orientation:slerpQuaternion(origin.orientation,target.orientation,t) };
      const previousOrientation = slerpQuaternion(origin.orientation,target.orientation,(index-1)/count);
      const next: Leg[] = []; let error = new PlanningFailure('unreachable','未找到连续运动。');
      for (const state of beam) {
        const previous = state.samples.at(-1)?.joints ?? start; let candidates: JointAngles[];
        try { candidates = this.ikCandidates(wanted,previous,explore); } catch (e) { if (retryable(e)) { e.sampleT=t; error=e; continue; } throw e; }
        let accepted=0;
        for (const q of candidates) {
          try { this.certify(previous,q,0,[previousOrientation,wanted.orientation]); } catch (e) { if (retryable(e)) { e.sampleT=t; error=e; continue; } throw e; }
          const actual = this.tcp(q);
          if (norm(actual.position.map((v,i)=>v-wanted.position[i])) > 0.002 || quaternionDistanceDeg(actual.orientation,wanted.orientation) > 0.002) { error=new PlanningFailure('unreachable','实际TCP未达到输入位姿精度，未生成路径。'); continue; }
          let duration=state.duration; for (let j=0;j<6;j++) duration=Math.max(duration,Math.abs(q[j]-previous[j])/this.speedLimits[j]*count);
          if (!Number.isFinite(duration)) fail('invalid_input','关节速度产生非有限运动时间，未生成路径。');
          next.push({ samples:[...state.samples,{t,pose:actual,joints:q}],duration,length,cost:state.cost+jointCost(previous,q) });
          if (++accepted===LIMIT.beamWidth) break;
        }
      }
      next.sort((a,b)=>a.cost-b.cost||compareJoints(a.samples.at(-1)!.joints,b.samples.at(-1)!.joints));
      const distinct: Leg[]=[]; for (const state of next) if (!distinct.some(old=>sameJoints(old.samples.at(-1)!.joints,state.samples.at(-1)!.joints))) { distinct.push(state); if (distinct.length===LIMIT.beamWidth) break; }
      if (!distinct.length) throw error; beam=distinct;
    }
    return beam;
  }
}
const retryable = (error: unknown): error is PlanningFailure => error instanceof PlanningFailure && ['collision', 'uncertain', 'unreachable', 'configuration_change', 'singular_path', 'orientation_tolerance','sample_limit'].includes(error.code);
interface SearchState { current:JointAngles; path:MotionSample[]; waypoints:GrindingWaypoint[]; duration:number; length:number; cost:number; usedDetour:boolean }
function prune(states:SearchState[]):SearchState[] {
  states.sort((a,b)=>a.cost-b.cost||compareJoints(a.current,b.current)); const kept:SearchState[]=[];
  for (const state of states) if (!kept.some(other=>sameJoints(other.current,state.current))) { kept.push(state); if (kept.length===LIMIT.beamWidth) break; }
  return kept;
}
function routes(request:GrindingRequest,start:Pose,target:Pose,explore:boolean):Pose[][] {
  const result:Pose[][]=[[target]]; if (!explore||request.allowDetours===false||!request.zones.some(z=>z.enabled)) return result;
  for (const extra of [25,75]) for (let axis=0;axis<3;axis++) for (const sign of [-1,1]) {
    const edges=request.zones.filter(z=>z.enabled).map(z=>z.centerMm[axis]+sign*z.sizeMm[axis]/2);
    const edge=sign<0?Math.min(...edges):Math.max(...edges),plane=edge+sign*(request.toolRadiusMm+request.clearanceMm+extra);
    const p1:Pose={position:[...start.position],orientation:slerpQuaternion(start.orientation,target.orientation,1/3)},p2:Pose={position:[...target.position],orientation:slerpQuaternion(start.orientation,target.orientation,2/3)};
    p1.position[axis]=plane;p2.position[axis]=plane;
    if ([p1,p2].every(p=>p.position.every(x=>Number.isFinite(x)&&Math.abs(x)<=1e6))) result.push([p1,p2,target]);
  }
  return result;
}
function search(context:Context,initial:SearchState,explore:boolean):SearchState {
  let beam=[initial];
  context.event({stage:'search',outcome:'info',code:explore?'expanded_fixed_search':'fixed_search',message:explore?'直接路径失败，扩大连续逆解及允许的绕行搜索。':'固定姿态模式按插值采样求解并验证连接，不单独枚举端点 robconf。'});
  for (const [targetIndex,input] of context.request.targets.entries()) {
    const target:Pose={position:[...input.position],orientation:normalizeQuaternion(input.orientation)};
    let next:SearchState[]=[],failure=new PlanningFailure('unreachable','有界搜索未找到保留全部目标位姿的连续路径。');
    for (const state of beam) {
      const start=context.tcp(state.current);
      for (const route of routes(context.request,start,target,explore)) {
        let origin=start,estimate=state.path.length;
        for(const pose of route){estimate+=Math.max(1,Math.ceil(norm(pose.position.map((v,i)=>v-origin.position[i]))/LIMIT.translationStepMm),Math.ceil(quaternionDistanceDeg(origin.orientation,pose.orientation)/LIMIT.orientationStepDeg));origin=pose;}
        if(estimate>LIMIT.samples){failure=new PlanningFailure('sample_limit','整条路径超过采样上限，未返回部分结果。');continue;}
        const detour=route.length>1;let partial=[state];
        for (const [routeIndex,pose] of route.entries()) {
          const children:SearchState[]=[];
          for (const prefix of partial) {
            context.diagnostics.targets[targetIndex].attempts++;
            context.event({stage:'connection',outcome:'info',code:'connection_trial',targetIndex,...(targetIndex>0?{fromTargetIndex:targetIndex-1}:{}),message:`检查${targetIndex===0?'当前起点':`第 ${targetIndex} 点`}到第 ${targetIndex+1} 点${detour?`的绕行段 ${routeIndex+1}/${route.length}`:''}。`});
            let legs:Leg[];
            try { legs=context.legs(prefix.current,pose,explore); }
            catch(error) {
              if(error instanceof PlanningFailure) context.event({stage:'connection',outcome:'rejected',targetIndex,...(targetIndex>0?{fromTargetIndex:targetIndex-1}:{}),...failureEvent(error)});
              if(retryable(error)){failure=error;continue;}throw error;
            }
            context.event({stage:'connection',outcome:'passed',code:'connection_clear',targetIndex,...(targetIndex>0?{fromTargetIndex:targetIndex-1}:{}),message:`连接段验证通过，保留 ${legs.length} 条连续关节候选。`});
            for(const leg of legs){
              if(prefix.path.length+leg.samples.length>LIMIT.samples){failure=new PlanningFailure('sample_limit','整条路径超过采样上限，未返回部分结果。');continue;}
              const endpoint=leg.samples.at(-1)!,duration=prefix.duration+leg.duration,length=prefix.length+leg.length,cost=prefix.cost+leg.cost;
              if(![duration,length,cost].every(Number.isFinite))fail('resource_limit','累计路径长度或时间超过数值范围。');
              children.push({current:endpoint.joints,path:[...prefix.path,...leg.samples.map(sample=>({...sample,t:prefix.duration+sample.t*leg.duration}))],
                waypoints:[...prefix.waypoints,{pose,joints:endpoint.joints,configuration:context.config(endpoint.joints),targetIndex:routeIndex===route.length-1?targetIndex:null,kind:!detour&&targetIndex>0?'process':'transfer'}],duration,length,cost,usedDetour:prefix.usedDetour||detour});
            }
          }
          partial=prune(children);if(!partial.length)break;
        }
        next=prune([...next,...partial]);
        if(targetIndex+1===context.request.targets.length&&next.length)return next[0];
      }
    }
    if(!next.length){failure.failedTarget=targetIndex;throw failure;}beam=prune(next);
  }
  if(!beam.length)fail('unreachable','未找到完整路径。');return beam[0];
}
/** Endpoint layers keep every collision-free IK solution, including full turns.
 * Search the unmodified poses first; only a failed complete graph enables RZ. */
const rollPose = (pose:Pose,roll:number):Pose => ({position:[...pose.position],orientation:roll===0 ? [...pose.orientation] : matrixToQuaternion(multiplyMatrices(quaternionToMatrix(pose.orientation),rotation([0,0,1],roll)))});
interface AutoCandidate { pose:Pose; joints:JointAngles; configuration:RobConf; roll:number; candidateIndex:number }
const MAX_AUTO_GRAPH_CHECKS = 5_000_000;
function diagnosticCandidate(targetIndex:number,candidate:AutoCandidate):GrindingDiagnosticCandidate {
  return {targetIndex,candidateIndex:candidate.candidateIndex,rollDeg:candidate.roll,pose:candidate.pose,joints:candidate.joints,configuration:candidate.configuration};
}
function autoSearch(context:Context):SearchState {
  const request=context.request;
  if(request.robot.kind!=='abb')return fail('invalid_input','自动调整 robconf 目前仅支持 ABB。');
  const model=getRobotModel(request.robot.modelId);
  const layers:AutoCandidate[][]=request.targets.map(()=>[]);
  const endpointErrors=request.targets.map((_,index)=>new PlanningFailure('unreachable','目标点没有无碰撞的有效逆解。',index));
  const blocked=new Map<string,PlanningFailure>(), certified=new Map<string,Leg>();
  let graphChecks=0, failure=new PlanningFailure('configuration_change','无碰撞端点解之间没有姿态连续的完整路径。');
  let failureFromConnection = false;
  const key=(index:number,parent:number,child:number)=>`${index}/${parent}/${child}`;

  function addRolls(rolls:number[]) {
    for(const [index,input] of request.targets.entries()) for(const roll of rolls) {
      context.check();
      const summary = context.diagnostics.targets[index]; summary.attempts++;
      const pose=rollPose(input,roll);
      const target=matrixPose(multiplyMatrices(multiplyMatrices(context.baseInverse,poseMatrix(pose)),context.toolInverse));
      if(++context.ikCalls>LIMIT.ikCalls)fail('resource_limit','路径搜索达到逆解预算。');
      const solutions = inverseKinematics(model,target,request.startJoints);
      summary.ikSolutions += solutions.length;
      context.event({stage:'ik',outcome:solutions.length ? 'info' : 'rejected',code:solutions.length ? 'ik_solutions' : 'unreachable',targetIndex:index,rollDeg:roll,message:`第 ${index+1} 点 RZ ${roll}°：枚举到 ${solutions.length} 个关节限位及配置检查有效的逆解，逐个检查包络。`});
      for(const [solutionIndex,solution] of solutions.entries()) {
        context.check();
        const candidateIndex = solutionIndex;
        const event = {stage:'candidate' as const,targetIndex:index,rollDeg:roll,candidateIndex,joints:solution.joints,configuration:solution.configuration,toCandidate:diagnosticCandidate(index,{pose,joints:solution.joints,configuration:solution.configuration,roll,candidateIndex})};
        if(layers[index].some(old=>sameJoints(old.joints,solution.joints))) {
          summary.rejected++; context.event({...event,outcome:'rejected',code:'duplicate',message:'与已保留的实际关节解重复。'}); continue;
        }
        try {
          context.certify(solution.joints,solution.joints);
          const actual=context.tcp(solution.joints);
          if(norm(actual.position.map((v,i)=>v-pose.position[i]))>0.002||quaternionDistanceDeg(actual.orientation,pose.orientation)>0.002) throw new PlanningFailure('unreachable','实际 TCP 未达到目标位置 0.002 mm／姿态 0.002° 精度。');
        } catch(error) {
          if(retryable(error)) {
            error.failedTarget=index; endpointErrors[index]=error; summary.rejected++;
            context.event({...event,outcome:'rejected',...failureEvent(error)}); continue;
          }
          throw error;
        }
        summary.accepted++;
        context.event({...event,outcome:'passed',code:'endpoint_clear',message:'端点实际 TCP 复核及机器人／工具包络检查通过，保留用于连续组合；尚未认证连接段。'});
        layers[index].push({pose,joints:solution.joints,configuration:solution.configuration,roll,candidateIndex});
      }
    }
  }
  // Find the cheapest full sequence, never dropping an endpoint because another
  // candidate of the same branch happens to be cheaper at an earlier point.
  function sequence():number[]|null {
    const empty=layers.findIndex(layer=>!layer.length);
    if(empty>=0){
      failure=endpointErrors[empty]; failureFromConnection=false;
      context.event({stage:'search',outcome:'rejected',targetIndex:empty,code:'empty_layer',message:`第 ${empty+1} 点没有保留下来的端点候选，当前 RZ 范围无法组合完整路径。`});
      return null;
    }
    let costs=layers[0].map(candidate=>Math.abs(candidate.roll)*0.05+jointCost(request.startJoints,candidate.joints)*0.001);
    const parents:number[][]=[[]];
    for(let index=1;index<layers.length;index++) {
      const next=layers[index].map(()=>Infinity), previous=layers[index].map(()=>-1);
      let unreachablePrefixes=0, blockedPairs=0, branchChanges=0, jointJumps=0, permittedPairs=0;
      for(let child=0;child<layers[index].length;child++) {
        context.check(); const to=layers[index][child];
        for(let parent=0;parent<layers[index-1].length;parent++) {
          if(++graphChecks>MAX_AUTO_GRAPH_CHECKS)fail('resource_limit','端点组合搜索达到预算，未返回部分路径。');
          if(!Number.isFinite(costs[parent])){unreachablePrefixes++;continue;}
          if(blocked.has(key(index,parent,child))){blockedPairs++;continue;}
          const from=layers[index-1][parent];
          if(from.configuration[3]!==to.configuration[3]){branchChanges++;continue;}
          if(from.joints.some((v,j)=>Math.abs(v-to.joints[j])>180+1e-8)){jointJumps++;continue;}
          permittedPairs++;
          const cost=costs[parent]+jointCost(from.joints,to.joints)+Math.abs(to.roll-from.roll)*0.05;
          if(cost<next[child]){next[child]=cost;previous[child]=parent;}
        }
      }
      context.event({stage:'search',outcome:'info',code:'combination_filter',targetIndex:index,fromTargetIndex:index-1,message:`第 ${index} → ${index+1} 点组合：前缀不可达 ${unreachablePrefixes} 对、连接已排除 ${blockedPairs} 对、cfX 不同 ${branchChanges} 对、单轴差超过180° ${jointJumps} 对、保留 ${permittedPairs} 对；保留仅代表可尝试连接。`});
      if(next.every(cost=>!Number.isFinite(cost))){
        if(!failureFromConnection || failure.failedTarget!==index) { failure=new PlanningFailure('configuration_change','无碰撞端点解之间没有姿态连续的完整组合（cfX 不同、单轴差超过180°或连接已被排除）。',index); failureFromConnection=false; }
        context.event({stage:'search',outcome:'rejected',targetIndex:index,fromTargetIndex:index-1,...failureEvent(failure)});
        return null;
      }
      costs=next;parents.push(previous);
    }
    let last=0;for(let i=1;i<costs.length;i++)if(costs[i]<costs[last])last=i;
    const result=[last];for(let index=layers.length-1;index>0;index--)result.unshift(parents[index][result[0]]);
    return result;
  }
  function pairEvent(index:number,parent:number,child:number) {
    const from=layers[index-1][parent],to=layers[index][child];
    return {targetIndex:index,fromTargetIndex:index-1,rollDeg:to.roll,candidateIndex:to.candidateIndex,joints:to.joints,configuration:to.configuration,
      fromCandidate:diagnosticCandidate(index-1,from),toCandidate:diagnosticCandidate(index,to)};
  }
  function selectFirst(first:number) {
    const candidate=layers[0][first];
    context.event({stage:'search',outcome:'info',code:'select_first',targetIndex:0,toCandidate:diagnosticCandidate(0,candidate),message:'选择此首点候选，开始逐段验证后续连接。'});
  }
  function edge(index:number,parent:number,child:number):Leg|null {
    const id=key(index,parent,child),from=layers[index-1][parent],to=layers[index][child],pair=pairEvent(index,parent,child);
    context.check();
    // Admit the attempt and its outcome together. No other event is recorded
    // inside a certified edge, so these two ordinary slots remain available.
    const recordPair=context.diagnostics.events.length+2<=MAX_DIAGNOSTIC_EVENTS-1;
    const recordEdgeEvent=(event:GrindingDiagnosticEvent)=>{
      if(recordPair)context.event(event);
      else {context.diagnostics.droppedEvents++;context.syncProgress();}
    };
    recordEdgeEvent({...pair,stage:'connection',outcome:'info',code:'connection_attempt',message:`尝试第 ${index} → ${index+1} 点的这两个候选。`});
    const branchChange=from.configuration[3]!==to.configuration[3];
    const jointJump=from.joints.some((v,j)=>Math.abs(v-to.joints[j])>180+1e-8);
    if(branchChange||jointJump) {
      const message=branchChange?'两端 cfX 不同，不能保持物理分支连续。':'两端实际单轴差超过180°，拒绝跳转关节圈数。';
      failure=new PlanningFailure('configuration_change',message,index);failureFromConnection=false;
      recordEdgeEvent({...pair,stage:'connection',outcome:'rejected',code:branchChange?'branch_mismatch':'joint_jump',message});return null;
    }
    const cached=certified.get(id);
    if(cached){recordEdgeEvent({...pair,stage:'connection',outcome:'passed',code:'connection_cached',message:'复用这两个精确端点已经通过的连接验证。'});return cached;}
    const cachedFailure=blocked.get(id);
    if(cachedFailure){failure=cachedFailure;failureFromConnection=true;recordEdgeEvent({...pair,stage:'connection',outcome:'rejected',...failureEvent(cachedFailure),message:`复用该连接此前的失败结果：${cachedFailure.message}`});return null;}
    try {
      const legs=context.legs(from.joints,to.pose,false);
      const leg=legs.find(candidate=>sameJoints(candidate.samples.at(-1)!.joints,to.joints));
      if(!leg)throw new PlanningFailure('configuration_change','连接运动没有到达选定的端点关节解。');
      const prior=leg.samples.at(-2),previous=prior?.joints??from.joints;
      if(previous.some((v,j)=>Math.abs(v-to.joints[j])>LIMIT.jointStepDeg+1e-8))throw new PlanningFailure('configuration_change','端点衔接关节变化超过15°。');
      context.certify(previous,to.joints,0,[prior?.pose.orientation??context.tcp(from.joints).orientation,to.pose.orientation]);
      leg.samples[leg.samples.length-1]={...leg.samples.at(-1)!,joints:to.joints,pose:context.tcp(to.joints)};
      for(let j=0;j<6;j++)leg.duration=Math.max(leg.duration,Math.abs(to.joints[j]-previous[j])/context.speedLimits[j]*leg.samples.length);
      recordEdgeEvent({...pair,stage:'connection',outcome:'passed',code:'connection_clear',message:`第 ${index} → ${index+1} 点连接通过连续关节、姿态及扫掠包络检查。`});
      certified.set(id,leg);return leg;
    }catch(error){
      const detail=error instanceof PlanningFailure?error:error instanceof GenericMotionCancelled||(error instanceof Error&&error.message.includes('已取消'))?new PlanningFailure('cancelled','路径规划已取消，未返回部分结果。'):null;
      if(detail) recordEdgeEvent({...pair,stage:'connection',outcome:'rejected',...failureEvent(detail)});
      if(retryable(detail)){detail.failedTarget=index;failure=detail;failureFromConnection=true;blocked.set(id,detail);return null;}throw detail??error;
    }
  }
  function backtrackingSequence():{selected:number[];legs:Leg[]}|null {
    const empty=layers.findIndex(layer=>!layer.length);
    if(empty>=0){failure=endpointErrors[empty];failureFromConnection=false;context.event({stage:'search',outcome:'rejected',code:'empty_layer',targetIndex:empty,message:`第 ${empty+1} 点没有无碰撞候选，当前范围无法继续逐点搜索。`});return null;}
    // Whether a candidate can reach the final layer is independent of its
    // prefix: cached legs use the exact candidate joints at both ends.
    const dead=new Set<string>(),selected:number[]=[],legs:Leg[]=[];
    function descend(index:number):boolean {
      context.check();
      if(index===layers.length)return true;
      const parent=selected[index-1],memoKey=`${index-1}/${parent}`,from=layers[index-1][parent];
      if(dead.has(memoKey)) {
        context.event({stage:'search',outcome:'rejected',code:'dead_end_cached',targetIndex:index-1,toCandidate:diagnosticCandidate(index-1,from),message:'此候选的全部后续分支已在当前 RZ 范围耗尽，复用无路可达的结论。'});return false;
      }
      const children=layers[index].map((_,i)=>i).sort((a,b)=>jointCost(from.joints,layers[index][a].joints)+Math.abs(layers[index][a].roll-from.roll)*0.05-(jointCost(from.joints,layers[index][b].joints)+Math.abs(layers[index][b].roll-from.roll)*0.05)||a-b);
      for(const child of children) {
        context.check();if(++graphChecks>MAX_AUTO_GRAPH_CHECKS)fail('resource_limit','端点组合搜索达到预算，未返回部分路径。');
        const leg=edge(index,parent,child);if(!leg)continue;
        selected.push(child);legs.push(leg);
        if(descend(index+1))return true;
        context.event({...pairEvent(index,parent,child),stage:'search',outcome:'info',code:'backtrack',message:`第 ${index+1} 点此候选无法继续完成后续路径，退回第 ${index} 点并尝试下一候选。`});
        selected.pop();legs.pop();
      }
      dead.add(memoKey);return false;
    }
    const firsts=layers[0].map((_,i)=>i).sort((a,b)=>Math.abs(layers[0][a].roll)*0.05+jointCost(request.startJoints,layers[0][a].joints)*0.001-(Math.abs(layers[0][b].roll)*0.05+jointCost(request.startJoints,layers[0][b].joints)*0.001)||a-b);
    for(const first of firsts) {
      context.check();selectFirst(first);selected.push(first);
      if(descend(1))return {selected:[...selected],legs:[...legs]};
      context.event({stage:'search',outcome:'info',code:'backtrack',targetIndex:0,toCandidate:diagnosticCandidate(0,layers[0][first]),message:'此首点候选的所有后续路径均已耗尽，退回首点改试下一候选。'});
      selected.pop();
    }
    return null;
  }
  const stages=[[0],...Array.from({length:11},(_,i)=>[15*(i+1),-15*(i+1)]),[180]];
  for(const rolls of stages) {
    context.event({stage:'search',outcome:'info',code:rolls[0]===0?'original_pose':'expand_rz',rollDeg:Math.abs(rolls[0]),message:rolls[0]===0?'先逐点筛选全部原姿态逆解，再搜索完整连续组合。':`前一范围没有完整路径，扩大局部 RZ 至 ±${Math.abs(rolls[0])}°，新增角度 ${rolls.join('、')}°。`});
    addRolls(rolls);
    for(;;) {
      context.check();
      let selected:number[],legs:Leg[];
      if(request.autoStrategy==='backtracking') {
        const found=backtrackingSequence();if(!found)break;
        selected=found.selected;legs=found.legs;
      } else {
        const chosen=sequence();if(!chosen)break;selected=chosen;legs=[];selectFirst(selected[0]);
        let valid=true,failedPair:ReturnType<typeof pairEvent>|undefined;
        for(let index=1;index<layers.length;index++) {
          const leg=edge(index,selected[index-1],selected[index]);
          if(!leg){valid=false;failedPair=pairEvent(index,selected[index-1],selected[index]);break;}legs.push(leg);
        }
        if(!valid){context.event({...failedPair,stage:'search',outcome:'info',code:'backtrack',targetIndex:failure.failedTarget,message:'当前组合有连接失败，排除此边并重新选择完整候选组合。'});continue;}
      }
      const first=layers[0][selected[0]],actual=context.tcp(first.joints);
      const state:SearchState={current:first.joints,path:[{t:0,pose:actual,joints:first.joints},{t:0.001,pose:actual,joints:first.joints}],waypoints:[{pose:first.pose,joints:first.joints,configuration:first.configuration,targetIndex:0,kind:'transfer'}],duration:0.001,length:0,cost:0,usedDetour:false};
      for(const [i,leg] of legs.entries()) {
        context.check();
        if(state.path.length+leg.samples.length>LIMIT.samples)fail('resource_limit','整条路径超过采样上限，未返回部分结果。');
        const candidate=layers[i+1][selected[i+1]];
        state.path.push(...leg.samples.map(sample=>({...sample,t:state.duration+sample.t*leg.duration})));
        state.waypoints.push({pose:candidate.pose,joints:candidate.joints,configuration:candidate.configuration,targetIndex:i+1,kind:'process'});
        state.current=candidate.joints;state.duration+=leg.duration;state.length+=leg.length;state.cost+=leg.cost;
        if(![state.duration,state.length,state.cost].every(Number.isFinite))fail('resource_limit','累计路径长度或时间超过数值范围。');
      }
      for (const [index, candidateIndex] of selected.entries()) {
        const candidate = layers[index][candidateIndex];
        context.diagnostics.targets[index].selected = {joints:candidate.joints,configuration:candidate.configuration,rollDeg:candidate.roll};
      }
      return state;
    }
  }
  throw failure;
}
/** Bounded candidate/route beam; every accepted edge retains swept-volume and orientation certification. */
export function planGrindingReference(input:GrindingRequest,cancel=()=>false,onProgress?:(progress:GrindingProgress)=>void):GrindingResult {
  let context:Context | undefined, diagnostics:GrindingDiagnostics | undefined;
  let startChecked = false, progress:DiagnosticProgress | undefined;
  try {
    if(cancel())fail('cancelled','路径规划已取消，未返回部分结果。');
    let request:GrindingRequest;try{request=validateGrindingRequest(input);}catch(error){return{status:'failure',code:'invalid_input',message:(error as Error).message};}
    diagnostics={version:1,mode:request.autoAdjust?'auto':'fixed',...(request.autoAdjust?{autoStrategy:request.autoStrategy??'global'}:{}),basePose:structuredClone(request.basePose),clearanceMm:request.clearanceMm,checkedIntervals:0,ikCalls:0,droppedEvents:0,targets:request.targets.map((target,targetIndex)=>({targetIndex,position:[...target.position],attempts:0,ikSolutions:0,accepted:0,rejected:0})),events:[]};
    diagnosticEvent(diagnostics,{stage:'start',outcome:'info',code:'settings',message:`${request.autoAdjust?'从所选首点规划；当前机器人到首点的接近运动另行验证':'先检查当前机器人起点，再连接各目标点'}。间距 ${request.clearanceMm} mm；机器人与模型 ${request.checkRobot===false?'关闭':'开启'}，工具与模型 ${request.checkTool===true?'开启':'关闭'}；模型 ${(request.collisionMeshes??[]).map(mesh=>mesh.id).join('、')||'无'}；已启用禁入区 ${request.zones.filter(zone=>zone.enabled).map(zone=>zone.id).join('、')||'无'}。`});
    progress=new DiagnosticProgress(diagnostics,onProgress);progress.flush(true);
    context=new Context(request,cancel,diagnostics,progress);const orientation=request.orientation?normalizeQuaternion(request.orientation):null;
    if(!request.autoAdjust){
      context.config(request.startJoints);context.certify(request.startJoints,request.startJoints);
      context.event({stage:'start',outcome:'passed',code:'start_clear',joints:request.startJoints,message:'当前机器人起点配置及包络检查通过。'});
    }
    startChecked=true;
    const initial:SearchState={current:request.startJoints,path:[{t:0,pose:context.tcp(request.startJoints),joints:request.startJoints}],waypoints:[],duration:0,length:0,cost:0,usedDetour:false};
    let found:SearchState; if(request.autoAdjust)found=autoSearch(context);else try{found=search(context,initial,false);}catch(error){if(!retryable(error))throw error;found=search(context,initial,true);}
    context.check();let previousTime=-1;
    const path=found.path.map(sample=>({...sample,t:sample.t/found.duration}));
    for(const sample of path){if(!Number.isFinite(sample.t)||sample.t<0||sample.t>1||sample.t<=previousTime)fail('resource_limit','路径采样时间超出数值精度，未返回部分路径。');previousTime=sample.t;}
    const warnings=['输入目标的位置和姿态保持不变；使用有界候选搜索选择连续关节路径，不保证全局最优或穷举全部解。','已验证声明的机器人／工具保守包络与禁入区在关节插值全程分离；姿态跟随目标间的四元数插值；所选模型使用实际三角网格与保守包络检查；未包含自碰撞、工艺接触、控制器或动力学验收。'];
    if(request.autoAdjust)warnings[0]='自动调整保留目标位置和工具 Z 轴，先逐点筛选原姿态的无碰撞逆解并搜索整条路径，失败后才按 15° 扩大局部 Z 滚转范围，选择连续 cfX；允许 cf1/cf4/cf6 正常象限变化。路径从所选首点开始，不包含当前姿态到首点的接近运动；有界搜索不保证找到所有可行解。';
    if(found.usedDetour)warnings.push('绕行点为转移运动，须在加工工艺中关闭打磨接触；不得将绕行当作表面加工轨迹。');
    for (const waypoint of found.waypoints) if (waypoint.targetIndex !== null) {
      if (!request.autoAdjust) diagnostics.targets[waypoint.targetIndex].selected={joints:waypoint.joints,configuration:waypoint.configuration,rollDeg:0};
      const selected = diagnostics.targets[waypoint.targetIndex].selected!;
      context.event({stage:'result',outcome:'passed',code:'selected',targetIndex:waypoint.targetIndex,joints:selected.joints,configuration:selected.configuration,rollDeg:selected.rollDeg,message:`第 ${waypoint.targetIndex+1} 点选用此连续关节解，已通过完整路径验证。`});
    }
    diagnostics.checkedIntervals=context.checkedIntervals;diagnostics.ikCalls=context.ikCalls;
    context.event({stage:'result',outcome:'passed',code:'success',message:'完整路径验证通过；诊断记录只说明本次有界搜索，不代表穷举所有路径。'},true);
    progress.flush(true);
    return{status:'success',path,waypoints:found.waypoints,durationSeconds:found.duration,lengthMm:found.length,orientation,checkedIntervals:context.checkedIntervals,warnings,diagnostics};
  }catch(error){
    let failure:PlanningFailure;
    if(error instanceof PlanningFailure) failure=error;
    else if(error instanceof GenericMotionCancelled || (error instanceof Error && error.message.includes('已取消'))) failure=new PlanningFailure('cancelled','路径规划已取消，未返回部分结果。');
    else throw error;
    const location = failure.failedTarget === undefined ? (!startChecked && diagnostics?.mode==='fixed' ? '当前机器人起点：' : '') : `第 ${failure.failedTarget+1} 点：`;
    const result:GrindingFailure={status:'failure',code:failure.code==='sample_limit'?'resource_limit':failure.code,message:location+failure.message};
    if(failure.failedTarget!==undefined)result.failedTarget=failure.failedTarget;
    if (diagnostics) {
      for (const target of diagnostics.targets) delete target.selected;
      diagnostics.checkedIntervals=context?.checkedIntervals??0; diagnostics.ikCalls=context?.ikCalls??0;
      diagnosticEvent(diagnostics,{stage:!startChecked?'start':'result',outcome:'rejected',...failureEvent(failure),message:result.message,...(failure.failedTarget===undefined?{}:{targetIndex:failure.failedTarget})},true);
      result.diagnostics=diagnostics;
      progress?.flush(true);
    }
    return result;
  }
finally { context?.collision.dispose(); }
}
