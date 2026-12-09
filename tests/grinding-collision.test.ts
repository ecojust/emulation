import { describe, expect, it } from 'vitest';
import { PreparedGrindingCollision, validateGrindingCollisionMeshes, type GrindingCollisionMesh } from '../src/robot/grinding-collision';
import type { LinkBoundingBox } from '../src/robot/collision-geometry';
import type { Vec3 } from '../src/robot/types';
function cube(): GrindingCollisionMesh {
  const p = [[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]];
  const f = [[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];
  return {id:'cube',positions:f.flatMap(face => face.flatMap(i=>p[i]))};
}
function body(x:number, half:number): LinkBoundingBox { return {index:0,centerMm:[x,0,0],axes:[[1,0,0],[0,1,0],[0,0,1]],halfSizeMm:[half,half,half]}; }
describe('imported mesh path collision',()=> {
  it('detects triangle contact, both containment directions and swept padding',()=> {
    const c=new PreparedGrindingCollision([cube()]);
    expect(c.clear([body(0,0.1)],0)).toBe(false);
    expect(c.clear([body(0,2)],0)).toBe(false);
    expect(c.clear([body(1.1,0.2)],0)).toBe(false);
    expect(c.clear([body(2,0.1)],0)).toBe(true);
    expect(c.clear([body(2,0.1)],1)).toBe(false);
    const r=Math.SQRT1_2;
    const outside:LinkBoundingBox={index:0,centerMm:[1.2,1.2,0],axes:[[r,r,0],[-r,r,0],[0,0,1]],halfSizeMm:[0.05,0.3,0.1]};
    // World AABBs overlap at the cube corner, but triangle SAT and solid parity
    // prove this diagonal body is outside the actual cube.
    expect(c.clear([outside],0)).toBe(true);
    c.dispose();
  });
  it('checks actual triangle geometry beyond its enclosing bounds',()=> {
    const mesh={id:'triangle',positions:[0,0,0,10,0,0,0,10,0]};
    const c=new PreparedGrindingCollision([mesh]);
    // A box outside the mesh's planar bounds is clear; a rotated body intersects
    // the triangle even though its center is not on that triangle.
    const b=body(2,0.2); b.centerMm=[2,2,0];
    const r=Math.SQRT1_2; b.axes=[[r,0,r],[0,1,0],[-r,0,r]];
    expect(c.clear([b],0)).toBe(false);
    b.centerMm=[2,2,2];
    expect(c.clear([b],0)).toBe(true);
    c.dispose();
  });
  it('blocks unknown open interiors rather than declaring them collision free',()=> {
    const mesh=cube(); mesh.positions.length=90;
    const c=new PreparedGrindingCollision([mesh]);
    expect(c.clear([body(0,0.1)],0)).toBe(false);
    expect(c.clear([body(3,0.1)],0)).toBe(true);
    c.dispose();
  });
  it('preserves translated f64 coordinates and supports arbitrary box frames',()=> {
    const mesh=cube(); const shift:Vec3=[10000.123456789,20000.987654321,-30000.13579];
    mesh.positions=mesh.positions.map((v,i)=>v+shift[i%3]);
    const c=new PreparedGrindingCollision([mesh]);
    const b=body(0,0.1); b.centerMm=shift; const r=Math.SQRT1_2;
    b.axes=[[r,r,0],[-r,r,0],[0,0,1]];
    expect(c.clear([b],0)).toBe(false);
    b.centerMm=[shift[0]+2,shift[1]+2,shift[2]];
    expect(c.clear([b],0)).toBe(true);
    c.dispose();
  });
  it('rejects malformed geometry and duplicate IDs, and checks cancellation',()=> {
    expect(()=>validateGrindingCollisionMeshes([cube(),cube()])).toThrow(/标识/);
    expect(()=>validateGrindingCollisionMeshes([{id:'x',positions:[0,0,0,0,0,0,0,0,0]}])).toThrow(/退化/);
    const bad=cube(); bad.positions[0]=NaN;
    expect(()=>validateGrindingCollisionMeshes([bad])).toThrow(/坐标/);
    expect(()=>new PreparedGrindingCollision([cube()],()=>true)).toThrow(/取消/);
    let cancel=false; const c=new PreparedGrindingCollision([cube()],()=>cancel); cancel=true;
    expect(()=>c.clear([body(0,0.1)],0)).toThrow(/取消/); c.dispose();
  });
});
