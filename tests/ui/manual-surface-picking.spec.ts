import { expect, test, type Page } from '@playwright/test';
import { Quaternion, Vector3 } from 'three';
import type { Pose, Vec3 } from '../../src/robot/types';
import type { SimulationProject } from '../../src/projects/schema';
import { evaluateSurfaceAnchor } from '../../src/surface/validation';
import { pathPointToWorld } from '../../src/workspace/frame-graph';
import { bodyCanvas, bodyPose, createPath, observeBrowser, openPathMenu, openWorkspace, pathObjects, runPathFromMenu, selectPath } from './workspace-helpers';
import { waitForProjectScene } from './project-helpers';

test.setTimeout(120_000);
const MODEL = 'irb1100-4-0.58';
const objects = (page: Page, kind: string) => page.locator(`[data-object-kind="${kind}"]`);
const pathObject = (page: Page, id: string) => page.locator(`[data-object-kind="path"][data-object-id="${id}"]`);
const inspector = (page: Page, id: string) => page.locator(`[data-surface-path-id="${id}"]`);
interface Anchor { triangleIndex: number; barycentric: Vec3; position: Vec3; normal: Vec3; x: number; y: number }
interface SurfaceView { id: string; projected: Anchor[] }
interface PathView { id: string; pointFrames: number; points: (Pose & { id: string })[] }
async function surfaces(page: Page): Promise<SurfaceView[]> { return JSON.parse((await bodyCanvas(page).getAttribute('data-scene-surfaces'))!); }
async function paths(page: Page): Promise<PathView[]> { return JSON.parse((await bodyCanvas(page).getAttribute('data-scene-paths'))!); }
function toolZ(pose: Pose): Vector3 { const [w, x, y, z] = pose.orientation; return new Vector3(0, 0, 1).applyQuaternion(new Quaternion(x, y, z, w)); }

async function importSmoothPlane(page: Page, pose: Pose): Promise<string> {
  const [w, x, y, z] = pose.orientation, rotation = new Quaternion(x, y, z, w), center = new Vector3(...pose.position);
  const vertices = [[-15, -15], [15, -15], [15, 15], [-15, 15]]
    .map(([u, v]) => new Vector3(u, v, 0).applyQuaternion(rotation).add(center));
  // Compatible shading normals intentionally differ from the actual plane.
  // A manual tool Z must use the cross product of triangle edges, even when
  // the import preserves these valid source normals for smooth rendering.
  const normals = [[.4, 0, 1], [.1, .3, 1], [.3, -.2, 1], [.2, .2, 1]]
    .map(values => new Vector3(...values).normalize().applyQuaternion(rotation));
  const obj = vertices.map(vertex => 'v ' + vertex.toArray().map(value => value.toFixed(9)).join(' ')).join('\n')
    + '\n' + normals.map(normal => 'vn ' + normal.toArray().map(value => value.toFixed(9)).join(' ')).join('\n')
    + '\nf 1//1 2//2 3//3\nf 1//1 3//3 4//4\n';
  await page.getByRole('button', { name: '导入模型', exact: true }).click();
  const dialog = page.getByRole('dialog', { name: '导入模型', exact: true });
  await dialog.getByLabel('模型文件', { exact: true }).setInputFiles({ name: 'manual-smooth-plane.obj', mimeType: 'text/plain', buffer: Buffer.from(obj) });
  await dialog.getByRole('button', { name: '导入场景', exact: true }).click();
  await expect(dialog).toHaveCount(0);
  await expect(objects(page, 'surface')).toHaveCount(1);
  const id = (await objects(page, 'surface').getAttribute('data-object-id'))!;
  await page.getByRole('button', { name: '聚焦模型', exact: true }).click();
  await expect.poll(async () => (await surfaces(page)).find(surface => surface.id === id)?.projected.length ?? 0).toBeGreaterThanOrEqual(8);
  return id;
}
async function pick(page: Page, surfaceId: string, index: number, pathId: string, count: number) {
  // Renderer diagnostics only discover screen coordinates. Pointer events and
  // the actual raycaster still perform every user-facing mutation.
  const anchor = (await surfaces(page)).find(surface => surface.id === surfaceId)!.projected[index];
  expect(anchor).toBeTruthy();
  await page.mouse.click(anchor.x, anchor.y);
  await expect(inspector(page, pathId).getByLabel('表面点列表').locator('li')).toHaveCount(count);
  await expect(pathObject(page, pathId)).toHaveClass(/selected/);
  await expect.poll(async () => (await paths(page)).find(path => path.id === pathId)?.pointFrames).toBe(count);
  return anchor;
}
async function saveHome(page: Page, projectId: string): Promise<SimulationProject> {
  await page.getByRole('button', { name: '返回主页', exact: true }).click();
  await expect(page.getByRole('main', { name: '项目管理', exact: true })).toBeVisible();
  return page.evaluate(id => new Promise<SimulationProject>((resolve, reject) => {
    const opening = indexedDB.open('emulation-simulation-projects', 2);
    opening.onerror = () => reject(opening.error);
    opening.onsuccess = () => {
      const db = opening.result, tx = db.transaction('projects', 'readonly'), request = tx.objectStore('projects').get(id);
      let value: SimulationProject;
      request.onsuccess = () => { value = request.result; };
      tx.oncomplete = () => { db.close(); resolve(value); };
      tx.onabort = () => { db.close(); reject(tx.error); };
    };
  }), projectId);
}

test('selecting a Path adds manual model clicks in order with triangle-face Z, isolates Paths, rejects drags and persists unsolved geometry', async ({ page }) => {
  const errors = observeBrowser(page); await openWorkspace(page);
  const projectId = (await page.locator('[data-project-id]').getAttribute('data-project-id'))!;
  const initialPose = await bodyPose(page), surfaceId = await importSmoothPlane(page, initialPose);
  const firstPath = await createPath(page);
  await expect(bodyCanvas(page)).toHaveAttribute('data-surface-picking', 'true');
  await pick(page, surfaceId, 1, firstPath, 1);
  await pick(page, surfaceId, 2, firstPath, 2);
  const secondPath = await createPath(page);
  await pick(page, surfaceId, 5, secondPath, 1);
  expect((await paths(page)).find(path => path.id === firstPath)!.points).toHaveLength(2);
  await selectPath(page, firstPath);
  await pick(page, surfaceId, 3, firstPath, 3);
  expect((await paths(page)).find(path => path.id === secondPath)!.points).toHaveLength(1);
  const before = (await paths(page)).map(path => ({ id: path.id, points: path.points }));
  const box = (await bodyCanvas(page).boundingBox())!;
  await page.mouse.click(box.x + 8, box.y + box.height - 8);
  const anchor = (await surfaces(page)).find(surface => surface.id === surfaceId)!.projected[0];
  await page.mouse.move(anchor.x, anchor.y); await page.mouse.down();
  await page.mouse.move(anchor.x + 50, anchor.y + 25, { steps: 8 }); await page.mouse.up();
  expect((await paths(page)).map(path => ({ id: path.id, points: path.points }))).toEqual(before);
  expect(await bodyPose(page)).toEqual(initialPose);
  await page.screenshot({ path: '/tmp/emulation-manual-surface-points.png' });
  const saved = await saveHome(page, projectId), model = saved.scene.models[MODEL], surface = saved.scene.surfaces![0];
  expect(model.program.paths).toHaveLength(2); expect(model.program.points).toEqual([]);
  for (const path of model.program.paths) {
    expect(path.surface?.kind).toBe('manual'); expect(path.pointIds).toEqual([]);
    expect(path.surface?.resolvedRevision).toBeUndefined(); expect(path.surface?.controlPointIds).toEqual([]);
    for (const point of path.surface!.points) {
      const world = pathPointToWorld(model.graph, path.id, point.pose), actual = evaluateSurfaceAnchor(surface, point.pick);
      const offset = point.pick.triangleIndex * 9, a = new Vector3().fromArray(surface.mesh.positions, offset);
      const b = new Vector3().fromArray(surface.mesh.positions, offset + 3), c = new Vector3().fromArray(surface.mesh.positions, offset + 6);
      const faceNormal = b.sub(a).cross(c.sub(a)).normalize();
      const [w, x, y, z] = surface.pose.orientation;
      faceNormal.applyQuaternion(new Quaternion(x, y, z, w));
      expect(new Vector3(...world.position).distanceTo(new Vector3(...actual.position))).toBeLessThan(1e-5);
      expect(toolZ(world).distanceTo(faceNormal)).toBeLessThan(1e-6);
      expect(toolZ(world).distanceTo(new Vector3(...point.pick.normal))).toBeGreaterThan(.1);
    }
  }
  await page.reload();
  await page.locator(`[data-project-card="${projectId}"] .project-card-open`).click();
  await waitForProjectScene(page, MODEL);
  await expect(pathObjects(page)).toHaveCount(2);
  await expect.poll(async () => (await paths(page)).find(path => path.id === firstPath)?.pointFrames).toBe(3);
  const menu = await openPathMenu(page, firstPath);
  await expect(menu.getByRole('menuitem', { name: '运行', exact: true })).toBeDisabled();
  await expect(menu.getByRole('menuitem', { name: '转换为程序', exact: true })).toBeDisabled();
  await page.keyboard.press('Escape');
  await selectPath(page, firstPath);
  await expect(inspector(page, firstPath).getByLabel('表面点列表').locator('li')).toHaveCount(3);
  await expect(inspector(page, firstPath).getByRole('button', { name: '求解路径', exact: true })).toBeEnabled();
  expect(errors).toEqual([]);
});

test('manual points solve and run without changing targets and a new click clears the old robot solution', async ({ page }) => {
  const errors = observeBrowser(page); await openWorkspace(page);
  const projectId = (await page.locator('[data-project-id]').getAttribute('data-project-id'))!;
  const initialPose = await bodyPose(page);
  await objects(page, 'zone').first().click(); await page.getByRole('checkbox', { name: '显示干涉区域', exact: true }).uncheck();
  const surfaceId = await importSmoothPlane(page, initialPose), pathId = await createPath(page);
  await pick(page, surfaceId, 1, pathId, 1); await pick(page, surfaceId, 2, pathId, 2);
  const targets = (await paths(page)).find(path => path.id === pathId)!.points;
  await inspector(page, pathId).getByRole('button', { name: '求解路径', exact: true }).click();
  await expect(inspector(page, pathId)).toContainText('已保存表面目标及对应机器人姿态', { timeout: 60_000 });
  expect((await paths(page)).find(path => path.id === pathId)!.points).toEqual(targets);
  await runPathFromMenu(page, pathId);
  await expect(page.locator('[data-run-phase]')).toHaveAttribute('data-run-phase', 'complete', { timeout: 60_000 });
  await expect.poll(async () => new Vector3(...(await bodyPose(page)).position).distanceTo(new Vector3(...targets.at(-1)!.position))).toBeLessThan(.1);
  await selectPath(page, pathId);
  await pick(page, surfaceId, 3, pathId, 3);
  const menu = await openPathMenu(page, pathId);
  await expect(menu.getByRole('menuitem', { name: '运行', exact: true })).toBeDisabled();
  await expect(menu.getByRole('menuitem', { name: '转换为程序', exact: true })).toBeDisabled();
  await page.keyboard.press('Escape');
  const saved = await saveHome(page, projectId), path = saved.scene.models[MODEL].program.paths[0];
  expect(path.surface?.kind).toBe('manual'); expect(path.surface?.points).toHaveLength(3);
  expect(path.surface?.resolvedRevision).toBeUndefined(); expect(path.pointIds).toEqual([]);
  expect(saved.scene.models[MODEL].program.points).toEqual([]);
  expect(errors).toEqual([]);
});
