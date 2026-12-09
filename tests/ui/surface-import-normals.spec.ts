import { expect, test, type Page } from '@playwright/test';
import { Quaternion, Vector3 } from 'three';
import type { SimulationProject } from '../../src/projects/schema';
import type { SceneSurface } from '../../src/surface/types';
import { validateSceneSurface } from '../../src/surface/validation';
import { bodyCanvas, bodyPose, observeBrowser, openWorkspace } from './workspace-helpers';
import { waitForProjectScene } from './project-helpers';

async function readSurface(page: Page, projectId: string): Promise<SceneSurface> {
  return page.evaluate(id => new Promise<SceneSurface>((resolve, reject) => {
    const opening = indexedDB.open('emulation-simulation-projects', 2);
    opening.onerror = () => reject(opening.error);
    opening.onsuccess = () => {
      const db = opening.result, tx = db.transaction('projects', 'readonly'), request = tx.objectStore('projects').get(id);
      let project: SimulationProject;
      request.onsuccess = () => { project = request.result; };
      tx.oncomplete = () => { db.close(); resolve(project.scene.surfaces![0]); };
      tx.onabort = () => { db.close(); reject(tx.error); };
    };
  }), projectId);
}

test('repairs OBJ normals opposed to winding, persists the mesh and projects real surface picks after reopening', async ({ page }) => {
  test.setTimeout(120_000);
  const errors = observeBrowser(page);
  await openWorkspace(page);
  const projectId = (await page.locator('[data-project-id]').getAttribute('data-project-id'))!;
  const pose = await bodyPose(page), [w, x, y, z] = pose.orientation;
  const rotation = new Quaternion(x, y, z, w), center = new Vector3(...pose.position);
  const vertices = [[-15, -15], [15, -15], [15, 15], [-15, 15]]
    .map(([u, v]) => new Vector3(u, v, 0).applyQuaternion(rotation).add(center));
  const reversedNormal = new Vector3(0, 0, -1).applyQuaternion(rotation);
  const obj = vertices.map(vertex => 'v ' + vertex.toArray().map(value => value.toFixed(9)).join(' ')).join('\n')
    + '\nvn ' + reversedNormal.toArray().map(value => value.toFixed(9)).join(' ') + '\nf 1//1 2//1 3//1\nf 1//1 3//1 4//1\n';
  await page.getByRole('button', { name: '导入模型', exact: true }).click();
  const dialog = page.getByRole('dialog', { name: '导入模型', exact: true });
  await dialog.getByLabel('模型文件', { exact: true }).setInputFiles({ name: 'reversed-normals.obj', mimeType: 'text/plain', buffer: Buffer.from(obj) });
  await dialog.getByRole('button', { name: '导入场景', exact: true }).click();
  await expect(dialog).toHaveCount(0);
  const surfaces = page.locator('[data-object-kind="surface"]');
  await expect(surfaces).toHaveCount(1);
  const surfaceId = (await surfaces.getAttribute('data-object-id'))!;
  await page.getByRole('button', { name: '返回主页', exact: true }).click();
  await expect(page.getByRole('main', { name: '项目管理', exact: true })).toBeVisible();
  const saved = await readSurface(page, projectId);
  expect(saved.id).toBe(surfaceId);
  expect(saved.mesh.positions).toHaveLength(18);
  expect(saved.mesh.normals).toHaveLength(18);
  expect(() => validateSceneSurface(saved)).not.toThrow();
  for (let face = 0; face < saved.mesh.positions.length; face += 9) {
    const a = new Vector3().fromArray(saved.mesh.positions, face);
    const b = new Vector3().fromArray(saved.mesh.positions, face + 3);
    const c = new Vector3().fromArray(saved.mesh.positions, face + 6);
    const geometricNormal = b.sub(a).cross(c.sub(a)).normalize();
    for (let corner = 0; corner < 9; corner += 3) {
      const normal = new Vector3().fromArray(saved.mesh.normals, face + corner);
      expect(normal.length()).toBeCloseTo(1, 6);
      expect(normal.dot(geometricNormal)).toBeGreaterThan(.99999);
    }
  }
  await page.reload();
  await page.locator(`[data-project-card="${projectId}"] .project-card-open`).click();
  await waitForProjectScene(page, 'irb1100-4-0.58');
  await expect(surfaces).toHaveCount(1);
  expect((await readSurface(page, projectId)).mesh).toEqual(saved.mesh);
  await surfaces.click();
  await page.getByRole('button', { name: '聚焦模型', exact: true }).click();
  const surfaceView = async () => {
    const views = JSON.parse((await bodyCanvas(page).getAttribute('data-scene-surfaces'))!);
    return views.find((value: { id: string }) => value.id === surfaceId);
  };
  await expect.poll(async () => (await surfaceView())?.triangles).toBe(2);
  await expect.poll(async () => (await surfaceView())?.projected.length ?? 0).toBeGreaterThanOrEqual(8);
  await page.getByRole('button', { name: '矩形投影路径', exact: true }).click();
  const panel = page.getByRole('region', { name: '矩形投影路径', exact: true });
  for (const [label, value] of [['平面宽度', 10], ['平面高度', 8], ['横向点间距', 4], ['纵向点间距', 4]] as const) {
    await panel.getByRole('spinbutton', { name: label, exact: true }).fill(String(value));
  }
  const anchor = (await surfaceView()).projected.find((value: { triangleIndex: number; barycentric: number[] }) =>
    value.triangleIndex === 0 && value.barycentric.every(n => Math.abs(n - 1 / 3) < 1e-5));
  expect(anchor).toBeTruthy();
  await page.mouse.click(anchor.x, anchor.y);
  await expect(bodyCanvas(page)).toHaveAttribute('data-surface-picking', 'false');
  await expect(panel.getByRole('status', { name: '投影网格状态', exact: true })).toHaveAttribute('data-projection-points', '12', { timeout: 30_000 });
  await expect(panel.getByRole('alert')).toHaveCount(0);
  expect(errors).toEqual([]);
});
