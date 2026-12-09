import { expect, test, type Page } from '@playwright/test';
import { Quaternion, Vector3 } from 'three';
import type { Pose, Vec3 } from '../../src/robot/types';
import type { SimulationProject } from '../../src/projects/schema';
import { forwardKinematics } from '../../src/robot/kinematics';
import { getRobotModel } from '../../src/robot/model';
import { evaluateSurfaceAnchor } from '../../src/surface/validation';
import { pathPointToWorld } from '../../src/workspace/frame-graph';
import { bodyCanvas, bodyPose, observeBrowser, openPathMenu, openScene, openWorkspace, pathObjects, runPathFromMenu } from './workspace-helpers';
import { generateSource, newSource, readSource } from './programming-helpers';
import { waitForProjectScene } from './project-helpers';

test.setTimeout(180_000);
const MODEL = 'irb1100-4-0.58';
const objects = (page: Page, kind: string) => page.locator(`[data-object-kind="${kind}"]`);
const panel = (page: Page) => page.getByRole('region', { name: '矩形投影路径', exact: true });
const gridStatus = (page: Page) => panel(page).getByRole('status', { name: '投影网格状态', exact: true });
interface SurfaceView { id: string; revision: number; triangles: number; minMm: number[]; maxMm: number[]; projected: { triangleIndex: number; barycentric: Vec3; position: Vec3; normal: Vec3; x: number; y: number }[] }
interface PathView { id: string; pointFrames: number; points: { id: string; position: Vec3; orientation: Pose['orientation'] }[] }
async function surfaces(page: Page): Promise<SurfaceView[]> { return JSON.parse((await bodyCanvas(page).getAttribute('data-scene-surfaces'))!); }
async function paths(page: Page): Promise<PathView[]> { return JSON.parse((await bodyCanvas(page).getAttribute('data-scene-paths'))!); }
function planeObj(pose: Pose): string {
  const [w, x, y, z] = pose.orientation, rotation = new Quaternion(x, y, z, w), center = new Vector3(...pose.position);
  const vertices = [[-15, -15], [15, -15], [15, 15], [-15, 15]].map(([u, v]) => new Vector3(u, v, 0).applyQuaternion(rotation).add(center));
  return vertices.map(vertex => 'v ' + vertex.toArray().map(n => n.toFixed(9)).join(' ')).join('\n') + '\nf 1 2 3\nf 1 3 4\n';
}
async function importPlane(page: Page, pose: Pose) {
  await page.getByRole('button', { name: '导入模型', exact: true }).click();
  const dialog = page.getByRole('dialog', { name: '导入模型', exact: true });
  await dialog.getByLabel('模型文件', { exact: true }).setInputFiles({ name: 'projection-fixture.obj', mimeType: 'text/plain', buffer: Buffer.from(planeObj(pose)) });
  await dialog.getByRole('button', { name: '导入场景', exact: true }).click();
  await expect(dialog).toHaveCount(0); await expect(objects(page, 'surface')).toHaveCount(1);
  const id = (await objects(page, 'surface').getAttribute('data-object-id'))!;
  await expect.poll(async () => (await surfaces(page)).find(item => item.id === id)?.triangles).toBe(2);
  await page.getByRole('button', { name: '聚焦模型', exact: true }).click();
  await expect.poll(async () => (await surfaces(page)).find(item => item.id === id)?.projected.length ?? 0).toBeGreaterThanOrEqual(8);
  return id;
}
async function beginProjection(page: Page, surfaceId: string, width = 10, height = 8, spacing = 4) {
  await page.getByRole('button', { name: '矩形投影路径', exact: true }).click();
  await expect(panel(page)).toBeVisible();
  for (const [label, value] of [['平面宽度', width], ['平面高度', height], ['横向点间距', spacing], ['纵向点间距', spacing]] as const) {
    await panel(page).getByRole('spinbutton', { name: label, exact: true }).fill(String(value));
  }
  await expect(bodyCanvas(page)).toHaveAttribute('data-surface-picking', 'true');
  // Coordinates are discovered by read-only diagnostics; the actual selection
  // still passes through pointer events, drag detection, and the real raycaster.
  const anchor = (await surfaces(page)).find(item => item.id === surfaceId)!.projected.find(item => item.triangleIndex === 0 && item.barycentric.every(n => Math.abs(n - 1 / 3) < 1e-5));
  expect(anchor).toBeTruthy();
  await page.mouse.click(anchor!.x, anchor!.y);
  await expect(bodyCanvas(page)).toHaveAttribute('data-surface-picking', 'false');
  return anchor!;
}
async function readProject(page: Page, id: string): Promise<SimulationProject> {
  return page.evaluate(projectId => new Promise<SimulationProject>((resolve, reject) => {
    const opening = indexedDB.open('emulation-simulation-projects', 2);
    opening.onerror = () => reject(opening.error);
    opening.onsuccess = () => {
      const db = opening.result, tx = db.transaction('projects', 'readonly'), request = tx.objectStore('projects').get(projectId);
      let value: SimulationProject;
      request.onsuccess = () => { value = request.result; };
      tx.oncomplete = () => { db.close(); resolve(value); };
      tx.onabort = () => { db.close(); reject(tx.error); };
    };
  }), id);
}
async function home(page: Page) {
  await page.getByRole('button', { name: '返回主页', exact: true }).click();
  await expect(page.getByRole('main', { name: '项目管理', exact: true })).toBeVisible();
}
function zAxis(pose: Pose) { const [w, x, y, z] = pose.orientation; return new Vector3(0, 0, 1).applyQuaternion(new Quaternion(x, y, z, w)); }

test('one surface click projects a rectangle, resolves and runs a Path with every frame, exports robtargets and persists surface anchors', async ({ page }) => {
  const errors = observeBrowser(page); await openWorkspace(page);
  const projectId = (await page.locator('[data-project-id]').getAttribute('data-project-id'))!, initialPose = await bodyPose(page);
  await objects(page, 'zone').first().click(); await page.getByRole('checkbox', { name: '显示干涉区域', exact: true }).uncheck();
  const originalSource = 'MODULE ProjectionUser\n  PROC Keep()\n  ENDPROC\nENDMODULE';
  await newSource(page, 'user.mod', originalSource); await openScene(page);
  const surfaceId = await importPlane(page, initialPose), anchor = await beginProjection(page, surfaceId);
  await expect(gridStatus(page)).toHaveAttribute('data-projection-points', '12', { timeout: 30_000 });
  await expect(bodyCanvas(page)).toHaveAttribute('data-surface-projection-visible', 'true');
  const preview = JSON.parse((await bodyCanvas(page).getAttribute('data-surface-projection'))!);
  expect(preview.points).toHaveLength(12);
  expect(zAxis(preview.pose).dot(new Vector3(...anchor.normal))).toBeGreaterThan(1 - 1e-8);
  expect(new Vector3(...preview.pose.position).sub(new Vector3(...anchor.position)).length()).toBeCloseTo(30, 4);
  await expect(pathObjects(page)).toHaveCount(0);
  await page.screenshot({ path: '/tmp/emulation-projection-grid.png' });
  await panel(page).getByRole('button', { name: '求解并创建 Path', exact: true }).click();
  await expect(pathObjects(page)).toHaveCount(1, { timeout: 90_000 });
  await expect(panel(page)).toHaveCount(0);
  const pathId = (await pathObjects(page).getAttribute('data-object-id'))!;
  await expect.poll(async () => (await paths(page)).find(item => item.id === pathId)?.pointFrames).toBe(12);
  const targets = (await paths(page)).find(item => item.id === pathId)!.points;
  expect(targets).toHaveLength(12);
  for (const target of targets) expect(zAxis({ position: target.position, orientation: target.orientation }).dot(new Vector3(...anchor.normal))).toBeGreaterThan(1 - 1e-8);
  await runPathFromMenu(page, pathId);
  await expect(page.locator('[data-run-phase]')).toHaveAttribute('data-run-phase', 'complete', { timeout: 60_000 });
  await expect.poll(async () => new Vector3(...(await bodyPose(page)).position).distanceTo(new Vector3(...targets.at(-1)!.position))).toBeLessThan(.1);
  await page.screenshot({ path: '/tmp/emulation-projection-run.png' });
  const generated = await generateSource(page, pathId);
  expect((generated.match(/\bCONST robtarget\b/g) ?? [])).toHaveLength(12);
  expect((generated.match(/^\s*MoveL\s/gm) ?? [])).toHaveLength(12);
  await home(page);
  const saved = await readProject(page, projectId), model = saved.scene.models[MODEL], path = model.program.paths.find(item => item.id === pathId)!;
  const surface = saved.scene.surfaces!.find(item => item.id === surfaceId)!;
  expect(model.program.paths).toHaveLength(1); expect(path.surface?.kind).toBe('projection');
  expect(path.surface?.resolvedRevision).toBe(path.surface?.revision); expect(path.pointIds).toHaveLength(12);
  expect(saved.sources[MODEL].files.find(item => item.name === 'user.mod')?.text).toBe(originalSource);
  for (const [index, point] of path.surface!.points.entries()) {
    const world = pathPointToWorld(model.graph, path.id, point.pose), actual = evaluateSurfaceAnchor(surface, point.pick);
    expect(new Vector3(...world.position).distanceTo(new Vector3(...actual.position))).toBeLessThan(1e-5);
    expect(zAxis(world).dot(new Vector3(...actual.normal))).toBeGreaterThan(1 - 1e-8);
    const solved = model.program.points.find(item => item.id === path.pointIds[index])!;
    const fk = forwardKinematics(getRobotModel(MODEL), solved.joints).pose;
    expect(solved.configuration).toHaveLength(4);
    expect(new Vector3(...fk.position).distanceTo(new Vector3(...world.position))).toBeLessThan(.1);
    expect(zAxis(fk).dot(zAxis(world))).toBeGreaterThan(.99999);
    if (index) expect(solved.configuration![3]).toBe(model.program.points.find(item => item.id === path.pointIds[index - 1])!.configuration![3]);
  }
  await page.locator(`[data-project-card="${projectId}"] .project-card-open`).click();
  expect(await readSource(page)).toBe(generated); await waitForProjectScene(page, MODEL);
  await expect(pathObjects(page)).toHaveCount(1);
  await expect.poll(async () => (await paths(page)).find(item => item.id === pathId)?.pointFrames).toBe(12);
  await objects(page, 'surface').click();
  await page.getByRole('spinbutton', { name: '工件模型位置 X', exact: true }).fill('20');
  await page.getByRole('button', { name: '应用工件模型位姿', exact: true }).click();
  await expect.poll(async () => (await surfaces(page)).find(item => item.id === surfaceId)?.revision).toBe(1);
  const menu = await openPathMenu(page, pathId);
  await expect(menu.getByRole('menuitem', { name: '运行', exact: true })).toBeDisabled();
  await expect(menu.getByRole('menuitem', { name: '转换为程序', exact: true })).toBeDisabled();
  await page.keyboard.press('Escape'); await home(page);
  const changed = await readProject(page, projectId), stale = changed.scene.models[MODEL].program.paths.find(item => item.id === pathId)!;
  expect(stale.surface?.invalidated).toBe(true); expect(stale.pointIds).toEqual([]);
  expect(stale.surface?.points).toEqual(path.surface?.points); expect(changed.sources).toEqual(saved.sources);
  expect(errors).toEqual([]);
});

test('excess density, projection misses and cancelling editing cannot create a partial Path', async ({ page }) => {
  const errors = observeBrowser(page); await openWorkspace(page);
  const surfaceId = await importPlane(page, await bodyPose(page));
  await beginProjection(page, surfaceId);
  await expect(gridStatus(page)).toHaveAttribute('data-projection-points', '12');
  await panel(page).getByRole('spinbutton', { name: '横向点间距', exact: true }).fill('.01');
  await expect(panel(page).getByRole('alert')).toContainText('256');
  await expect(gridStatus(page)).toHaveAttribute('data-projection-points', '0');
  await expect(panel(page).getByRole('button', { name: '求解并创建 Path', exact: true })).toBeDisabled();
  await panel(page).getByRole('spinbutton', { name: '横向点间距', exact: true }).fill('40');
  await panel(page).getByRole('spinbutton', { name: '平面宽度', exact: true }).fill('80');
  await expect(panel(page).getByRole('alert')).toContainText('矩形跨越网格孔洞、非流形边或表面边界');
  await expect(gridStatus(page)).toHaveAttribute('data-projection-points', '0');
  await expect(pathObjects(page)).toHaveCount(0);
  await panel(page).getByRole('button', { name: '关闭矩形投影', exact: true }).click();
  await expect(panel(page)).toHaveCount(0);
  await expect(bodyCanvas(page)).toHaveAttribute('data-surface-projection-visible', 'false');
  await expect(bodyCanvas(page)).toHaveAttribute('data-surface-picking', 'false');
  await expect(pathObjects(page)).toHaveCount(0); await expect(objects(page, 'surface')).toHaveCount(1);
  expect(errors).toEqual([]);
});

test('the built-in demonstration bus imports without a file, projects actual surface picks and runs the generated Path', async ({ page }) => {
  const errors = observeBrowser(page); await openWorkspace(page);
  await objects(page, 'zone').first().click(); await page.getByRole('checkbox', { name: '显示干涉区域', exact: true }).uncheck();
  await page.getByRole('button', { name: '导入模型', exact: true }).click();
  const dialog = page.getByRole('dialog', { name: '导入模型', exact: true });
  await dialog.getByRole('combobox', { name: '模型来源', exact: true }).selectOption('bus');
  await expect(dialog).toContainText('1:20'); await expect(dialog.getByLabel('模型文件', { exact: true })).toHaveCount(0);
  await dialog.getByRole('button', { name: '导入场景', exact: true }).click();
  await expect(dialog).toHaveCount(0); await expect(objects(page, 'surface')).toHaveCount(1);
  await expect(objects(page, 'surface')).toContainText('内置大巴');
  const surfaceId = (await objects(page, 'surface').getAttribute('data-object-id'))!;
  await expect.poll(async () => (await surfaces(page)).find(item => item.id === surfaceId)?.triangles ?? 0).toBeGreaterThan(100);
  await page.getByRole('button', { name: '聚焦模型', exact: true }).click();
  await expect.poll(async () => (await surfaces(page)).find(item => item.id === surfaceId)?.projected.some(item => item.triangleIndex === 0)).toBe(true);
  await beginProjection(page, surfaceId, 40, 20, 10);
  await expect(gridStatus(page)).toHaveAttribute('data-projection-points', '15', { timeout: 30_000 });
  await page.screenshot({ path: '/tmp/emulation-bus-projection.png' });
  await expect(pathObjects(page)).toHaveCount(0);
  await panel(page).getByRole('button', { name: '求解并创建 Path', exact: true }).click();
  await expect(pathObjects(page)).toHaveCount(1, { timeout: 90_000 });
  await expect(panel(page)).toHaveCount(0);
  const pathId = (await pathObjects(page).getAttribute('data-object-id'))!;
  await expect.poll(async () => (await paths(page)).find(item => item.id === pathId)?.pointFrames).toBe(15);
  const targets = (await paths(page)).find(item => item.id === pathId)!.points;
  await runPathFromMenu(page, pathId);
  await expect(page.locator('[data-run-phase]')).toHaveAttribute('data-run-phase', 'complete', { timeout: 60_000 });
  await expect.poll(async () => new Vector3(...(await bodyPose(page)).position).distanceTo(new Vector3(...targets.at(-1)!.position))).toBeLessThan(.1);
  await page.screenshot({ path: '/tmp/emulation-bus-run.png' });
  expect(errors).toEqual([]);
});
