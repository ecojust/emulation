import { describe, expect, it } from 'vitest';
import * as THREE from 'three';
import { createSurfaceProjectionVisual, poseAxesGeometry, updateSurfaceProjectionVisual } from '../src/scene/projection-visuals';
import type { Pose } from '../src/robot/types';

describe('surface projection visual coordinate contracts', () => {
  it('uses world millimetres and each target quaternion for small RGB frames', () => {
    const pose: Pose = { position: [100, 200, 300], orientation: [Math.SQRT1_2, 0, Math.SQRT1_2, 0] };
    const geometry = poseAxesGeometry([pose], 10), positions = geometry.getAttribute('position');
    // A local +Z axis rotated 90 degrees about world Y ends at world +X.
    expect(positions.count).toBe(6);
    expect(positions.getX(5)).toBeCloseTo(.11, 6);
    expect(positions.getY(5)).toBeCloseTo(.2, 6);
    expect(positions.getZ(5)).toBeCloseTo(.3, 6);
    expect(geometry.getAttribute('color').count).toBe(6);
    geometry.dispose();
  });

  it('keeps rectangle local XY perpendicular to its Z and world target frames independent', () => {
    const visual = createSurfaceProjectionVisual();
    const pose: Pose = { position: [100, 200, 300], orientation: [Math.SQRT1_2, 0, Math.SQRT1_2, 0] };
    updateSurfaceProjectionVisual(visual, { pose, widthMm: 100, heightMm: 50, uSpacingMm: 30, vSpacingMm: 25, points: [pose] });
    visual.root.updateMatrixWorld(true);
    const normal = new THREE.Vector3(0, 0, 1).transformDirection(visual.plane.matrixWorld);
    expect(normal.x).toBeCloseTo(1);
    expect(normal.z).toBeCloseTo(0);
    expect(visual.fill.scale.toArray()).toEqual([.1, .05, 1]);
    // U at -50,-20,10,40,50; V at -25,0,25, including the short edge interval.
    expect(visual.grid.geometry.getAttribute('position').count).toBe(16);
    expect(visual.frames.position.toArray()).toEqual([0, 0, 0]);
    expect(visual.frames.geometry.getAttribute('position').getX(0)).toBeCloseTo(.1);
    updateSurfaceProjectionVisual(visual, null);
    expect(visual.root.visible).toBe(false);
    expect(visual.source).toBeNull();
  });

  it('bounds a density preview before geometry validation reports excessive targets', () => {
    const visual = createSurfaceProjectionVisual();
    updateSurfaceProjectionVisual(visual, { pose: { position: [0, 0, 0], orientation: [1, 0, 0, 0] }, widthMm: 1000, heightMm: 1000, uSpacingMm: .0001, vSpacingMm: .0001 });
    expect(visual.grid.geometry.getAttribute('position').count).toBe(8);
  });
});
