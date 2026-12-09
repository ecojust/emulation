import { BoxGeometry, BufferAttribute, BufferGeometry, Matrix4 } from 'three';
import { describe, expect, it, vi } from 'vitest';
import { buildCollisionMesh, buildImportedCollisionMesh } from '../src/robot/collision-mesh';
import { checkPathCollisionReference, inspectMeshPair, type PathCollisionOptions, type PathCollisionRobot } from '../src/robot/path-collision-geometry';
import { validatePathCollisionRequest, validatePathCollisionResult, type PathCollisionRequest } from '../src/robot/path-collision-types';
import type { Mat4, Pose } from '../src/robot/types';
const identity = new Matrix4();
const pose: Pose = { position: [0, 0, 0], orientation: [1, 0, 0, 0] };
const tetra = [0,0,0, 0,2,0, 2,0,0, 0,0,0, 2,0,0, 0,0,2, 0,0,0, 0,0,2, 0,2,0, 2,0,0, 0,2,0, 0,0,2];
const geometry = (positions: number[]) => new BufferGeometry().setAttribute('position', new BufferAttribute(new Float64Array(positions), 3));
const box = (size: number, x = 0, y = 0, z = 0) => new BoxGeometry(size,size,size).translate(x,y,z).toNonIndexed();
const positions = (value: BufferGeometry) => [...value.getAttribute('position').array];
const reverse = (values: number[]) => { const result: number[] = []; for (let i=0;i<values.length;i+=9) result.push(...values.slice(i,i+3),...values.slice(i+6,i+9),...values.slice(i+3,i+6)); return result; };

describe('robot/imported mesh contact and complete containment', () => {
  it('rejects empty overlapping bounds and handles containment in both directions', () => {
    const a=buildCollisionMesh(geometry(tetra)), free=buildImportedCollisionMesh(box(.1,1.5,1.5,1.5)), inside=buildImportedCollisionMesh(box(.05,.2,.2,.2));
    expect(inspectMeshPair(a,identity,free,identity)).toBe('clear');
    expect(inspectMeshPair(a,identity,inside,identity)).toBe('hit');
    expect(inspectMeshPair(inside,identity,a,identity)).toBe('hit');
  });
  it('counts crossing triangles, coplanar face, edge and vertex touch and a sub-epsilon gap', () => {
    const a=buildCollisionMesh(box(2));
    for (const location of [[2,0,0],[2,2,0],[2,2,2],[2+.5e-6,0,0]]) {
      const b=buildImportedCollisionMesh(box(2,...location as [number,number,number]));
      expect(inspectMeshPair(a,identity,b,identity)).toBe('hit');
    }
    expect(inspectMeshPair(a,identity,buildImportedCollisionMesh(box(2,2.001)),identity)).toBe('clear');
    const crossing=buildImportedCollisionMesh(geometry([-3,-3,0, 3,-3,0, 0,3,0]));
    expect(inspectMeshPair(a,identity,crossing,identity)).toBe('hit');
  });
  it('handles rigid placement of both meshes with no world/local double application', () => {
    const a=buildCollisionMesh(geometry(tetra)), b=buildImportedCollisionMesh(box(.05,.2,.2,.2));
    const frame=new Matrix4().makeRotationZ(Math.PI/2).setPosition(300,-20,60);
    expect(inspectMeshPair(a,frame,b,frame)).toBe('hit');
    expect(inspectMeshPair(a,frame,b,identity)).toBe('clear');
  });
  it('does not infer volume through an open shell or degenerate facet', () => {
    const open=buildImportedCollisionMesh(geometry(tetra.slice(9))), inside=buildCollisionMesh(box(.05,.2,.2,.2));
    expect(open.closed).toBe(false); expect(inspectMeshPair(inside,identity,open,identity)).toBe('uncertain');
    expect(inspectMeshPair(inside,new Matrix4().makeTranslation(20,0,0),open,identity)).toBe('clear');
    const invalid=buildImportedCollisionMesh(geometry([...tetra,0,0,0,0,0,0,0,0,0]));
    expect(inspectMeshPair(inside,identity,invalid,identity)).toBe('uncertain');
  });
  it('checks disconnected components and preserves enclosed cavities', () => {
    const components=buildCollisionMesh(geometry([...positions(box(.1,8,0,0)),...positions(box(.1,1.5,0,0))]));
    const cavity=buildImportedCollisionMesh(geometry([...positions(box(4)),...reverse(positions(box(2)))]));
    expect(components.componentPoints).toHaveLength(2);
    expect(inspectMeshPair(components,identity,cavity,identity)).toBe('hit');
    expect(inspectMeshPair(buildCollisionMesh(box(.1)),identity,cavity,identity)).toBe('clear');
  });
  it('keeps the robot asset cap while accepting imported meshes beyond it', () => {
    const g=geometry([0,0,0,1,0,0,0,1,0]);
    const indices=new Uint32Array(500_001*3); for(let i=0;i<indices.length;i++) indices[i]=i%3;
    g.setIndex(new BufferAttribute(indices,1));
    expect(()=>buildCollisionMesh(g)).toThrow();
    const imported=buildImportedCollisionMesh(g); expect(imported.closed).toBe(false);
    imported.geometry.dispose(); g.dispose();
  },30_000);
});
function request(): PathCollisionRequest {
  return { modelId:'irb1100-4-0.58',basePose:structuredClone(pose),surfaces:[{id:'fixture',pose:structuredClone(pose),positions:positions(box(2,10))}],samples:[[0,0,0,0,0,0],[10,0,0,0,0,0]] };
}
function robot(): PathCollisionRobot {
  const meshes=Array.from({length:7},()=>buildCollisionMesh(box(1)));
  return {meshes,transforms:joints=>meshes.map((_,i)=>new Matrix4().makeTranslation(i===0?joints[0]:100+i,0,0).transpose().toArray() as Mat4)};
}
describe('bounded path collision batches',()=>{
  it('reports the first colliding sample, surface and rendered link, not a fully checked path',async()=>{
    const input=request(),before=structuredClone(input),result=await checkPathCollisionReference(input,{loadRobot:async()=>robot()});
    expect(result).toMatchObject({status:'collision',sampleIndex:1,surfaceId:'fixture',linkIndex:0,checkedSamples:1});
    expect(validatePathCollisionResult(result,input)).toEqual(result); expect(input).toEqual(before);
  });
  it('reports uncertainty when traversal budget is exhausted and rejects cancellation',async()=>{
    const input=request();
    expect(await checkPathCollisionReference(input,{loadRobot:async()=>robot(),maximumWork:0})).toMatchObject({status:'uncertain',sampleIndex:0,checkedSamples:0});
    const loader=vi.fn(async()=>robot());
    await expect(checkPathCollisionReference(input,{loadRobot:loader,cancelled:()=>true})).rejects.toMatchObject({name:'AbortError'}); expect(loader).not.toHaveBeenCalled();
  });
  it('reuses unchanged geometry, applies new placements and replaces stale geometry',async()=>{
    const cache: NonNullable<PathCollisionOptions['cache']>=new Map(),input=request(),loadRobot=async()=>robot();
    await checkPathCollisionReference(input,{cache,loadRobot}); const cached=cache.get('fixture')!.mesh;
    input.surfaces[0].pose.position=[1000,0,0]; expect((await checkPathCollisionReference(input,{cache,loadRobot})).status).toBe('clear'); expect(cache.get('fixture')!.mesh).toBe(cached);
    input.surfaces[0].positions=positions(box(3,10)); await checkPathCollisionReference(input,{cache,loadRobot}); expect(cache.get('fixture')!.mesh).not.toBe(cached);
  });
  it('validates bounds and refuses incomplete/forged clear responses',()=>{
    const input=request();
    for(const change of [{samples:[]},{samples:Array.from({length:257},()=>input.samples[0])},{modelId:'unsupported'}]) expect(()=>validatePathCollisionRequest({...input,...change})).toThrow();
    input.surfaces[0].pose.orientation=[2,0,0,0]; expect(()=>validatePathCollisionRequest(input)).toThrow();
    const valid=request();
    const clear={status:'clear',sampleIndex:null,surfaceId:null,linkIndex:null,checkedSamples:2};
    expect(validatePathCollisionResult(clear,valid)).toEqual(clear);
    for(const change of [{checkedSamples:1},{sampleIndex:0},{surfaceId:'fixture'},{linkIndex:0}]) expect(()=>validatePathCollisionResult({...clear,...change},valid)).toThrow();
    expect(()=>validatePathCollisionResult({status:'collision',sampleIndex:1,surfaceId:'wrong',linkIndex:0,checkedSamples:1},valid)).toThrow();
  });
});
