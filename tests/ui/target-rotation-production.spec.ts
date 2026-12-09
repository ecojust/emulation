import { expect, test, type Page } from '@playwright/test';
import { Quaternion, Vector3 } from 'three';
import type { SimulationProject } from '../../src/projects/schema';
import { forwardKinematics, quaternionDistanceDeg } from '../../src/robot/kinematics';
import { getRobotModel } from '../../src/robot/model';
import type { JointAngles, Pose, Vec3 } from '../../src/robot/types';
import { evaluateSurfaceAnchor, validateSceneSurface } from '../../src/surface/validation';
import type { SurfaceAnchor } from '../../src/surface/types';
import { baseFlangeToWorldTcp, identityPose, pathPointToWorld } from '../../src/workspace/frame-graph';
import type { ProgramPath } from '../../src/workspace/program';
import { validateSurfacePath } from '../../src/workspace/surface-path';
import { generateSource, openCode, readSource } from './programming-helpers';
import { openDefaultProject, waitForProjectScene } from './project-helpers';
import { captureCurrent, observeBrowser, openPathMenu, openScene, selectPoint, selectRobotObject, setJoint, type CapturedPoint } from './workspace-helpers';

// Pure DOM and persisted-document checks exercise bundled endpoint workers;
// renderer/pointer diagnostics are covered in target-rotation.spec.ts.
test.skip(process.env.EMULATION_UI_PREVIEW !== '1', 'Requires the bundled production preview.');
test.setTimeout(150_000);
test.use({ actionTimeout: 15_000 });
const MODEL = 'irb1100-4-0.58';
const inspector = (page: Page) => page.locator('.target-inspector');
const rotationStatus = (page: Page) => page.getByRole('status', { name: '目标旋转状态', exact: true });
async function targetPose(page: Page, local = false): Promise<Pose> { return JSON.parse((await inspector(page).getAttribute(local ? 'data-local-pose' : 'data-world-pose'))!); }
function vectorError(a: readonly number[], b: readonly number[]) { return Math.hypot(...a.map((v, i) => v - b[i])); }
function normal(pose: Pose) { const [w, x, y, z] = pose.orientation; return new Vector3(0, 0, 1).applyQuaternion(new Quaternion(x, y, z, w)); }
function rolled(pose: Pose, degrees: number): Pose {
  const [w, x, y, z] = pose.orientation, q = new Quaternion(x, y, z, w).multiply(new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), degrees * Math.PI / 180));
  return { position: pose.position, orientation: [q.w, q.x, q.y, q.z] };
}
function expectPose(actual: Pose, expected: Pose, positionTolerance = .001) {
  expect(vectorError(actual.position, expected.position)).toBeLessThan(positionTolerance);
  expect(quaternionDistanceDeg(actual.orientation, expected.orientation)).toBeLessThan(.001);
}
async function readyPoint(page: Page): Promise<CapturedPoint> {
  await openDefaultProject(page); await waitForProjectScene(page, MODEL); await selectRobotObject(page);
  await page.getByRole('button', { name: '示例起始姿态', exact: true }).click();
  // Avoid configuration rounding boundaries when checking exported joints.
  await setJoint(page, 1, 15); await setJoint(page, 4, 20); await setJoint(page, 6, -20);
  return captureCurrent(page);
}
async function rotateBy(page: Page, degrees: number) {
  await page.getByRole('spinbutton', { name: '目标局部 Z 旋转角度', exact: true }).fill(String(degrees));
  await page.getByRole('button', { name: '旋转目标点', exact: true }).click();
  await expect(page.getByRole('button', { name: '取消目标旋转', exact: true })).toHaveCount(0, { timeout: 30_000 });
  await expect(rotationStatus(page)).not.toContainText(/正在|求解中/);
}
async function returnHome(page: Page) {
  await page.getByRole('button', { name: '返回主页', exact: true }).click();
  await expect(page.getByRole('main', { name: '项目管理', exact: true })).toBeVisible();
}
async function readProject(page: Page, id: string): Promise<SimulationProject> {
  return page.evaluate(projectId => new Promise<SimulationProject>((resolve, reject) => {
    const opening = indexedDB.open('emulation-simulation-projects', 2);
    opening.onerror = () => reject(opening.error);
    opening.onsuccess = () => {
      const db = opening.result, tx = db.transaction('projects', 'readonly'), request = tx.objectStore('projects').get(projectId);
      let value: SimulationProject; request.onsuccess = () => { value = request.result; };
      tx.oncomplete = () => { db.close(); resolve(value); }; tx.onabort = () => { db.close(); reject(tx.error); };
    };
  }), id);
}

function addSavedUvTarget(project: SimulationProject, capturedId: string) {
  const saved = project.scene.models[MODEL], snapshot = saved.program.points.find(point => point.id === capturedId)!;
  const pose = pathPointToWorld(saved.graph, snapshot.pathId, snapshot.pose), [w, x, y, z] = pose.orientation, q = new Quaternion(x, y, z, w);
  const vertices = [[-20, -20], [20, -20], [20, 20], [-20, 20]].map(([u, v]) => new Vector3(u, v, 0).applyQuaternion(q).add(new Vector3(...pose.position)).toArray());
  const surface = validateSceneSurface({ id: 'roll-surface', name: 'Roll test plane', revision: 0, visible: true, pose: identityPose(), source: { name: 'roll.obj', format: 'obj', unit: 'mm' },
    mesh: { positions: [0, 1, 2, 0, 2, 3].flatMap(i => vertices[i]), normals: Array.from({ length: 6 }, () => normal(pose).toArray()).flat() } });
  const anchors: SurfaceAnchor[] = [{ triangleIndex: 0, barycentric: [1, 0, 0] }, { triangleIndex: 0, barycentric: [0, 1, 0] }, { triangleIndex: 1, barycentric: [0, 1, 0] }, { triangleIndex: 1, barycentric: [0, 0, 1] }];
  const sample = (anchor: SurfaceAnchor) => {
    const picked = evaluateSurfaceAnchor(surface, anchor);
    return { pose: { position: picked.position, orientation: pose.orientation }, pick: { ...anchor, ...picked, surfaceId: surface.id, surfaceRevision: 0 } };
  };
  const cornerIds = ['roll-c1', 'roll-c2', 'roll-c3', 'roll-c4'];
  const region: ProgramPath = { id: 'roll-region', name: 'Roll region', pointIds: [], surface: validateSurfacePath({
    kind: 'region', revision: 0, surfaceId: surface.id, surfaceRevision: 0,
    points: anchors.map((anchor, i) => ({ ...sample(anchor), id: cornerIds[i], name: `S00${i + 1}` })), controlPointIds: cornerIds,
  }) };
  const center = sample({ triangleIndex: 0, barycentric: [.5, 0, .5] });
  // Reuse only an actually captured solution at the same physical point.
  expectPose(center.pose, pose, 1e-5);
  const uv: ProgramPath = { id: 'roll-uv', name: 'Roll UV', pointIds: ['roll-uv-target'], surface: validateSurfacePath({
    kind: 'uv', revision: 0, resolvedRevision: 0, surfaceId: surface.id, surfaceRevision: 0,
    source: { pathId: region.id, revision: 0 }, settings: { uSpacingMm: 10, vSpacingMm: 10, reverseNormal: false },
    points: [{ ...center, id: 'roll-uv-point', name: 'S001' }], controlPointIds: [],
  }) };
  const solved = { ...snapshot, pose: center.pose, id: 'roll-uv-target', pathId: uv.id, revision: 0,
    pointName: `P${String(saved.program.nextPointNumber).padStart(3, '0')}`, motionRole: 'process' as const };
  const program = { ...saved.program, revision: saved.program.revision + 1, nextPointNumber: saved.program.nextPointNumber + 1,
    nextPathNumber: saved.program.nextPathNumber + 2, points: [...saved.program.points, solved], paths: [...saved.program.paths, region, uv] };
  const updated = { ...project, revision: project.revision + 1, updatedAt: new Date().toISOString(), scene: { ...project.scene, activeView: 'scene' as const, surfaces: [surface], models: { ...project.scene.models, [MODEL]: { ...saved, program } } } };
  return { updated, uv, surface };
}
async function seedProject(page: Page, project: SimulationProject) {
  await page.evaluate(value => new Promise<void>((resolve, reject) => {
    const opening = indexedDB.open('emulation-simulation-projects', 2); opening.onerror = () => reject(opening.error);
    opening.onsuccess = () => {
      const db = opening.result, tx = db.transaction(['projects', 'summaries'], 'readwrite'); tx.objectStore('projects').put(value);
      tx.objectStore('summaries').put({ id: value.id, name: value.name, activeModelId: value.scene.activeModelId, robotPresent: value.scene.models[value.scene.activeModelId].robotPresent, thumbnail: value.thumbnail, updatedAt: value.updatedAt, revision: value.revision });
      tx.oncomplete = () => { db.close(); resolve(); }; tx.onabort = () => { db.close(); reject(tx.error); };
    };
  }), project);
}

test('production numeric target rotation updates RAPID and joint exports without rewriting an existing module', async ({ page }) => {
  const errors = observeBrowser(page), workers: string[] = [];
  page.on('worker', worker => workers.push(worker.url()));
  const point = await readyPoint(page), before = await targetPose(page);
  const projectId = (await page.locator('[data-project-id]').getAttribute('data-project-id'))!;
  const oldSource = await generateSource(page, point.pathId);
  await selectPoint(page, point); await rotateBy(page, 90);
  const after = await targetPose(page); expectPose(after, rolled(before, 90));
  expect(normal(after).distanceTo(normal(before))).toBeLessThan(1e-8);
  expect(workers.some(url => /\/assets\/endpoint-inspection\.worker-[^/]+\.js$/.test(new URL(url).pathname))).toBe(true);
  await openCode(page); expect(await readSource(page)).toBe(oldSource);
  const newSource = await generateSource(page, point.pathId);
  const literal = new RegExp(`CONST robtarget ${point.name} := (.+);`).exec(newSource);
  expect(literal).not.toBeNull();
  const [position, orientation] = JSON.parse(literal![1]) as [Vec3, Pose['orientation']];
  expectPose({ position, orientation }, after, .001);
  await (await openPathMenu(page, point.pathId)).getByRole('menuitem', { name: '导出 Joint Target', exact: true }).click();
  const dialog = page.getByRole('dialog', { name: '导出 Joint Target', exact: true });
  await expect(dialog).toBeVisible({ timeout: 30_000 });
  const text = await dialog.getByRole('textbox', { name: 'Joint Target 文本', exact: true }).inputValue();
  const jointLiteral = new RegExp(`CONST jointtarget J_${point.name} := (.+);`).exec(text);
  expect(jointLiteral).not.toBeNull();
  const joints = (JSON.parse(jointLiteral![1]) as [JointAngles, number[]])[0];
  expectPose(forwardKinematics(getRobotModel(MODEL), joints).pose, after, .002);
  await dialog.getByRole('button', { name: '关闭', exact: true }).click();
  await returnHome(page); const saved = await readProject(page, projectId), model = saved.scene.models[MODEL];
  expectPose(model.program.points.find(item => item.id === point.id)!.pose, after);
  expect(saved.sources[MODEL].files.some(file => file.text === oldSource)).toBe(true);
  expect(saved.sources[MODEL].files.some(file => file.text === newSource)).toBe(true);
  expect(model.joints).toEqual([15, 20, -30, 20, 40, -20]);
  await page.locator(`[data-project-card="${projectId}"] .project-card-open`).click(); await waitForProjectScene(page, MODEL);
  await selectPoint(page, point); expectPose(await targetPose(page), after);
  expect(errors).toEqual([]);
});

test('production surface target rotation preserves its anchor and persists synchronized UV and executable target poses', async ({ page }) => {
  const errors = observeBrowser(page), captured = await readyPoint(page);
  const projectId = (await page.locator('[data-project-id]').getAttribute('data-project-id'))!;
  await returnHome(page); const fixture = addSavedUvTarget(await readProject(page, projectId), captured.id); await seedProject(page, fixture.updated);
  await page.locator(`[data-project-card="${projectId}"] .project-card-open`).click(); await waitForProjectScene(page, MODEL);
  await page.locator('[data-object-kind="path"][data-object-id="roll-uv"]').click();
  await page.locator('[data-object-kind="surface-point"][data-object-id="roll-uv-point"]').click();
  const before = await targetPose(page); await rotateBy(page, 15); const after = await targetPose(page);
  expectPose(after, rolled(before, 15));
  const generated = await generateSource(page, 'roll-uv');
  expect((generated.match(/\bCONST robtarget\b/g) ?? []).length).toBe(1);
  await returnHome(page); const persisted = await readProject(page, projectId), saved = persisted.scene.models[MODEL];
  const uv = saved.program.paths.find(item => item.id === 'roll-uv')!, surfacePoint = uv.surface!.points[0], solved = saved.program.points.find(item => item.id === uv.pointIds[0])!;
  expect(surfacePoint.pick).toEqual(fixture.uv.surface!.points[0].pick);
  expect(surfacePoint.pose).toEqual(solved.pose); expectPose(solved.pose, after);
  expect(uv.surface!.resolvedRevision).toBe(uv.surface!.revision);
  expect(uv.pointIds).toEqual(fixture.uv.pointIds); expect(solved.motionRole).toBe('process');
  expectPose(baseFlangeToWorldTcp(saved.graph, forwardKinematics(getRobotModel(MODEL), solved.joints).pose), after, .01);
  const anchor = evaluateSurfaceAnchor(fixture.surface, surfacePoint.pick);
  expect(vectorError(after.position, anchor.position)).toBeLessThan(1e-5);
  expect(normal(after).distanceTo(new Vector3(...anchor.normal))).toBeLessThan(1e-8);
  expect(persisted.scene.surfaces).toEqual(fixture.updated.scene.surfaces);
  expect(saved.program.paths.find(item => item.id === 'roll-region')).toEqual(fixture.updated.scene.models[MODEL].program.paths.find(item => item.id === 'roll-region'));
  expect(persisted.sources[MODEL].files.some(file => file.text === generated)).toBe(true);
  expect(errors).toEqual([]);
});
