/** Browser reference. Desktop dispatches the same bounded operation to Rust. */
import { quaternionDistanceDeg } from '../robot/kinematics';
import type { Vec3 } from '../robot/types';
import type { SurfaceGeneratedPoint } from './generation-types';
import { surfaceAnchorValue } from './generation-validation';
import type { SurfaceProjectionRequest, SurfaceProjectionResult } from './projection-types';
import { validateSurfaceProjectionRequest } from './projection-validation';
import { angle, cross, dot, framePose, norm, projectionPlanePose, projectionSteps, sub, tangentFrame, unit, vertex } from './projection-math';

type V2 = [number, number];
class ProjectionError extends Error { constructor(readonly code: string, message: string) { super(message); } }
const fail = (code: string, message: string): never => { throw new ProjectionError(code, message); };
const cross2 = (a: V2, b: V2) => a[0]*b[1] - a[1]*b[0];
const sub2 = (a: V2, b: V2): V2 => [a[0]-b[0],a[1]-b[1]];
interface Triangle { index: number; xy: [V2,V2,V2]; points: [Vec3,Vec3,Vec3]; face: Vec3; denominator: number }
interface Edge { a: Vec3; b: Vec3; na: Vec3; nb: Vec3; face: Vec3; forward: boolean }
function edgeInside(a: V2, b: V2, width: number, height: number): boolean {
  let lo = 0, hi = 1;
  for (let axis = 0; axis < 2; axis++) {
    const extent = (axis ? height : width)/2 - 1e-7, delta = b[axis]-a[axis];
    if (Math.abs(delta) < 1e-12) { if (Math.abs(a[axis]) >= extent) return false; }
    else { const x = (-extent-a[axis])/delta, y = (extent-a[axis])/delta; lo = Math.max(lo, Math.min(x,y)); hi = Math.min(hi, Math.max(x,y)); }
  }
  return hi-lo > 1e-10;
}
export function planSurfaceProjectionReference(input: SurfaceProjectionRequest, cancelled: () => boolean = () => false): SurfaceProjectionResult {
  try {
    let work = 0;
    const check = (amount = 1) => { if (cancelled()) fail('cancelled', '矩形投影已取消。'); work += amount; if (work > 8_000_000) fail('resource_limit', '矩形投影计算量超出上限，请简化模型或缩小平面。'); };
    check(); const request = validateSurfaceProjectionRequest(input), { mesh, settings: s } = request;
    const center = surfaceAnchorValue(mesh, request.anchor), frame = tangentFrame(center.normal);
    const project = (position: Vec3): V2 => { const d = sub(position, center.position); return [dot(d,frame.x),dot(d,frame.y)]; };
    const triangles: Triangle[] = [];
    for (let index = 0; index < mesh.positions.length/9; index++) {
      check(); const points = [0,1,2].map(c => vertex(mesh.positions,index,c)) as [Vec3,Vec3,Vec3];
      const face = unit(cross(sub(points[1],points[0]),sub(points[2],points[0])));
      if (dot(face, frame.z) <= 1e-8 || points.every(p => dot(sub(p,center.position),frame.z) > s.offsetMm+1e-7)) continue;
      const xy = points.map(project) as [V2,V2,V2], denominator = cross2(sub2(xy[1],xy[0]),sub2(xy[2],xy[0]));
      if (Math.max(...xy.map(p=>p[0])) < -s.widthMm/2-1e-7 || Math.min(...xy.map(p=>p[0])) > s.widthMm/2+1e-7 || Math.max(...xy.map(p=>p[1])) < -s.heightMm/2-1e-7 || Math.min(...xy.map(p=>p[1])) > s.heightMm/2+1e-7) continue;
      triangles.push({ index, xy, points, face, denominator });
    }
    // Reject holes and sharp seams even when a sparse sample grid would jump over them.
    const edges = new Map<string, Edge[]>();
    const key = (p: Vec3) => p.map(n => Math.round(n*1e6)).join(',');
    for (const t of triangles) for (const pair of [[0,1],[1,2],[2,0]]) {
      check(); let [a,b] = pair; const ka = key(t.points[a]), kb = key(t.points[b]), forward = ka < kb;
      if (!forward) [a,b] = [b,a]; const id = forward ? ka+'|'+kb : kb+'|'+ka, values = edges.get(id) ?? [];
      values.push({ a: t.points[a], b: t.points[b], na: vertex(mesh.normals,t.index,a), nb: vertex(mesh.normals,t.index,b), face: t.face, forward }); edges.set(id,values);
    }
    for (const values of edges.values()) {
      check(); const edge = values[0]; if (!edgeInside(project(edge.a),project(edge.b),s.widthMm,s.heightMm)) continue;
      if (values.length !== 2 || values[0].forward === values[1].forward) fail('surface_hole', '矩形跨越网格孔洞、非流形边或表面边界，请缩小平面。');
      if (angle(values[0].face,values[1].face) > 45+1e-6 || angle(values[0].na,values[1].na) > request.maxNormalStepDeg+1e-6 || angle(values[0].nb,values[1].nb) > request.maxNormalStepDeg+1e-6) fail('normal_discontinuity', '矩形跨越锐边或不连续法向，请缩小平面。');
    }
    const us = projectionSteps(s.widthMm,s.uSpacingMm), vs = projectionSteps(s.heightMm,s.vSpacingMm), points: SurfaceGeneratedPoint[] = [], rowOffsets: number[] = [];
    let maxOrientationStepDeg = 0;
    for (let row = 0; row < vs.length; row++) {
      rowOffsets.push(points.length);
      for (let column = 0; column < us.length; column++) {
        const u = us[row%2 ? us.length-1-column : column], v = vs[row], p: V2 = [u-s.widthMm/2,v-s.heightMm/2];
        let hit: ReturnType<typeof surfaceAnchorValue> & { anchor: { triangleIndex: number; barycentric: Vec3 } } | null = null;
        for (const t of triangles) {
          check(); const b = cross2(sub2(p,t.xy[0]),sub2(t.xy[2],t.xy[0]))/t.denominator, c = cross2(sub2(t.xy[1],t.xy[0]),sub2(p,t.xy[0]))/t.denominator;
          const weights = [1-b-c,b,c]; if (weights.some(n=>n < -1e-8 || n > 1+1e-8)) continue;
          const clamped = weights.map(n=>Math.max(0,Math.min(1,n))), sum = clamped.reduce((a,b)=>a+b,0), anchor = { triangleIndex: t.index, barycentric: clamped.map(n=>n/sum) as Vec3 };
          const value = surfaceAnchorValue(mesh,anchor,s.reverseNormal ? -1 : 1);
          if (dot(sub(value.position,center.position),frame.z) > s.offsetMm+1e-7) continue;
          if (hit && norm(sub(value.position,hit.position)) > 1e-5) fail('ambiguous_surface', '矩形投影穿过多层同向表面，请选择单层区域。');
          if (hit && angle(value.normal,hit.normal) > request.maxNormalStepDeg+1e-6) fail('normal_discontinuity', '投影交点处法向不连续。');
          if (!hit || t.index < hit.anchor.triangleIndex) hit = { ...value, anchor };
        }
        if (!hit) fail('surface_hole', '网格点未投影到模型表面，请缩小平面或增大投影距离。');
        const sample = hit!, pose = framePose(sample.position,sample.normal,frame.x), previous = points.at(-1);
        if (previous) {
          if (previous.pose.orientation.reduce((sum,n,i)=>sum+n*pose.orientation[i],0) < 0) pose.orientation = pose.orientation.map(n=>-n) as typeof pose.orientation;
          const step = quaternionDistanceDeg(previous.pose.orientation,pose.orientation); maxOrientationStepDeg = Math.max(maxOrientationStepDeg,step);
          if (step > request.maxNormalStepDeg+1e-6) fail('normal_discontinuity', '相邻网格点的工具方向变化过大，请增加点密度或缩小平面。');
        }
        points.push({ pose, normal: sample.normal, anchor: sample.anchor, uv: [u/s.widthMm,v/s.heightMm], row });
      }
    }
    check(); return { status: 'success', points, rowOffsets, planePose: projectionPlanePose(center.position,center.normal,s.offsetMm), widthMm: s.widthMm, heightMm: s.heightMm, maxOrientationStepDeg, warnings: ['间距按投影平面测量；末段可短于设置值。曲面相邻点的直线连接不保证全程贴面。'] };
  } catch (cause) { return { status: 'failure', code: cause instanceof ProjectionError ? cause.code : 'invalid_input', message: cause instanceof Error ? cause.message : '矩形投影失败。' }; }
}
