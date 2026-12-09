import { readFile } from 'node:fs/promises';
import { gunzipSync, gzipSync } from 'node:zlib';
import { expect, test, type Page } from '@playwright/test';
import type { SimulationProject } from '../../src/projects/schema';
import { enterProject, waitForProjectScene } from './project-helpers';
import { newSource, openCode, readSource } from './programming-helpers';
import { bodyCanvas, bodyJoints, captureCurrent, expectBodyJoints, observeBrowser, selectRobotObject, setJoint } from './workspace-helpers';

test.setTimeout(180_000);
test.beforeEach(async ({ page }) => {
  if (process.env.EMULATION_UI_PREVIEW !== '1') return;
  const config = JSON.parse(await readFile(new URL('../../src-tauri/tauri.conf.json', import.meta.url), 'utf8'));
  // The HTTP preview normally has no CSP. Exercise the packaged desktop policy,
  // including the blob worker used to compress and decompress epkg documents.
  await page.route('**/*', async route => {
    if (route.request().resourceType() !== 'document') { await route.continue(); return; }
    const response = await route.fetch();
    await route.fulfill({ response, headers: { ...response.headers(), 'content-security-policy': config.app.security.csp } });
  });
});
const MODEL = 'irb1100-4-0.58';
const production = process.env.EMULATION_UI_PREVIEW === '1';
const home = (page: Page) => page.getByRole('main', { name: '项目管理', exact: true });
const cards = (page: Page) => page.locator('[data-project-card]');
const card = (page: Page, id: string) => page.locator(`[data-project-card="${id}"]`);
const importButton = (page: Page) => home(page).getByRole('button', { name: '导入项目', exact: true });

async function projects(page: Page): Promise<SimulationProject[]> {
  return page.evaluate(() => new Promise<SimulationProject[]>((resolve, reject) => {
    const opening = indexedDB.open('emulation-simulation-projects', 2);
    opening.onerror = () => reject(opening.error);
    opening.onsuccess = () => {
      const db = opening.result, tx = db.transaction('projects', 'readonly');
      const request = tx.objectStore('projects').getAll();
      let rows: SimulationProject[];
      request.onsuccess = () => { rows = request.result; };
      tx.oncomplete = () => { db.close(); resolve(rows); };
      tx.onabort = () => { db.close(); reject(tx.error); };
    };
  }));
}
async function returnHome(page: Page) {
  await page.getByRole('navigation', { name: '项目导航', exact: true }).getByRole('button', { name: '返回主页', exact: true }).click();
  await expect(home(page)).toBeVisible({ timeout: 20_000 });
}
async function importBytes(page: Page, bytes: Buffer, name = '项目.epkg') {
  const pending = page.waitForEvent('filechooser');
  await importButton(page).click();
  const chooser = await pending;
  expect(await chooser.element().getAttribute('accept')).toContain('.epkg');
  await chooser.setFiles({ name, mimeType: 'application/octet-stream', buffer: bytes });
}
function payload(project: SimulationProject, version = 1) {
  return gzipSync(JSON.stringify({ format: 'emulation-project', version, project }));
}
function emptyProject(name: string, modelId = MODEL): SimulationProject {
  return {
    schemaVersion: 2, id: 'external-original', name, revision: 0,
    createdAt: '2026-12-09T00:00:00.000Z', updatedAt: '2026-12-09T00:00:00.000Z',
    thumbnail: null, sources: {},
    scene: { activeModelId: modelId, models: {}, zones: [], surfaces: [], activeView: 'scene',
      leftCollapsed: false, view: 'iso', showFrames: false, loop: false, speed: 100, camera: null },
  };
}

async function readableNotice(page: Page) {
  const contrast = await home(page).getByRole('status').evaluate(element => {
    const rgb = (value: string) => value.match(/[\d.]+/g)!.slice(0, 3).map(Number);
    const luminance = (color: number[]) => color.map(value => value / 255)
      .map(value => value <= .04045 ? value / 12.92 : ((value + .055) / 1.055) ** 2.4)
      .reduce((sum, value, axis) => sum + value * [.2126, .7152, .0722][axis], 0);
    const style = getComputedStyle(element), text = luminance(rgb(style.color)), background = luminance(rgb(style.backgroundColor));
    return (Math.max(text, background) + .05) / (Math.min(text, background) + .05);
  });
  expect(contrast).toBeGreaterThanOrEqual(4.5);
}

test('downloads the latest complete project and imports independent durable copies with real geometry, paths, cover and source', async ({ page }) => {
  const errors = observeBrowser(page);
  await page.goto('/');
  const name = '工位打包验证', originalId = await enterProject(page, name);
  await waitForProjectScene(page, MODEL);
  await setJoint(page, 1, 12);
  await expect(page.getByRole('spinbutton', { name: '机器人关节 J1', exact: true })).toHaveValue('12');
  if (!production) await expect.poll(async () => (await bodyJoints(page))[0]).toBe(12);
  const joints = await Promise.all(Array.from({ length: 6 }, async (_, index) => Number(await page.getByRole('spinbutton', { name: `机器人关节 J${index + 1}`, exact: true }).inputValue())));
  const point = await captureCurrent(page);
  await page.getByRole('button', { name: '导入模型', exact: true }).click();
  const modelDialog = page.getByRole('dialog', { name: '导入模型', exact: true });
  await modelDialog.getByLabel('模型文件', { exact: true }).setInputFiles({
    name: '随项目携带.obj', mimeType: 'text/plain',
    buffer: Buffer.from('v 300 0 100\nv 340 0 100\nv 340 40 100\nv 300 40 100\nf 1 2 3\nf 1 3 4\n'),
  });
  await modelDialog.getByRole('button', { name: '导入场景', exact: true }).click();
  await expect(modelDialog).toHaveCount(0);
  const surfaces = page.locator('[data-object-kind="surface"]');
  await expect(surfaces).toHaveCount(1);
  await expect(page.locator('.surface-properties > div').filter({ has: page.getByText('三角面', { exact: true }) }).locator('dd')).toHaveText('2');
  if (!production) await expect.poll(async () => JSON.parse((await bodyCanvas(page).getAttribute('data-scene-surfaces'))!)[0]?.triangles).toBe(2);
  const text = 'MODULE PackedCell\n  ! 最新编辑随返回主页保存\n  PROC Keep()\n  ENDPROC\nENDMODULE';
  await newSource(page, 'cell.mod', text);
  await returnHome(page);
  const original = (await projects(page)).find(project => project.id === originalId)!;
  expect(original.sources[MODEL].files[0].text).toBe(text);
  expect(original.scene.surfaces![0].mesh.positions).toHaveLength(18);
  expect(original.scene.models[MODEL].joints).toEqual(joints);
  expect(original.scene.models[MODEL].program.paths[0].id).toBe(point.pathId);
  expect(original.thumbnail).toMatch(/^data:image\/jpeg;base64,/);
  expect(original.thumbnail!.length).toBeGreaterThan(1000);

  const pending = page.waitForEvent('download');
  await card(page, originalId).getByRole('button', { name: '导出项目 ' + name, exact: true }).click();
  const download = await pending, path = await download.path();
  expect(download.suggestedFilename()).toBe(name + '.epkg');
  expect(path).not.toBeNull();
  const bytes = await readFile(path!);
  const archived = JSON.parse(gunzipSync(bytes).toString('utf8'));
  expect(archived).toEqual({ format: 'emulation-project', version: 1, project: original });
  await expect(home(page).getByRole('status')).toContainText(/下载/);

  await importBytes(page, bytes, download.suggestedFilename());
  await expect(cards(page)).toHaveCount(2);
  await expect(home(page)).toBeVisible();
  await expect(home(page).getByRole('status')).toContainText(/导入/);
  const firstCopy = (await projects(page)).find(project => project.id !== originalId)!;
  expect(firstCopy).toEqual({ ...original, id: firstCopy.id, createdAt: firstCopy.createdAt, updatedAt: firstCopy.updatedAt, revision: 0 });
  expect(firstCopy.id).not.toBe(originalId);
  expect(await card(page, firstCopy.id).getByRole('img').getAttribute('src')).toBe(original.thumbnail);

  await importBytes(page, bytes, '重复导入.EPKG');
  await expect(cards(page)).toHaveCount(3);
  const rows = await projects(page);
  expect(new Set(rows.map(project => project.id)).size).toBe(3);
  expect(rows.find(project => project.id === originalId)).toEqual(original);
  for (const copy of rows.filter(project => project.id !== originalId)) {
    expect(copy.scene).toEqual(original.scene);
    expect(copy.sources).toEqual(original.sources);
    expect(copy.thumbnail).toBe(original.thumbnail);
  }
  await page.reload();
  await expect(cards(page)).toHaveCount(3);
  expect(await projects(page)).toEqual(rows);
  await card(page, firstCopy.id).getByRole('button', { name: '打开项目 ' + name, exact: true }).click();
  await waitForProjectScene(page, MODEL);
  await selectRobotObject(page);
  for (let index = 0; index < joints.length; index++) await expect(page.getByRole('spinbutton', { name: `机器人关节 J${index + 1}`, exact: true })).toHaveValue(String(joints[index]));
  if (!production) await expectBodyJoints(page, joints);
  await expect(surfaces).toHaveCount(1);
  await expect(page.locator(`[data-object-kind="path"][data-object-id="${point.pathId}"]`)).toBeVisible();
  await surfaces.click();
  await expect(page.locator('.surface-properties > div').filter({ has: page.getByText('三角面', { exact: true }) }).locator('dd')).toHaveText('2');
  await expect(page.getByRole('checkbox', { name: '显示工件模型', exact: true })).toBeChecked();
  if (!production) await expect.poll(async () => JSON.parse((await bodyCanvas(page).getAttribute('data-scene-surfaces'))!)[0]?.triangles).toBe(2);
  await openCode(page);
  expect(await readSource(page)).toBe(text);
  expect(errors).toEqual([]);
});

test('invalid packages and failed writes leave the project library unchanged and allow retry', async ({ page }) => {
  const errors = observeBrowser(page);
  await page.goto('/');
  await expect(importButton(page)).toBeEnabled();
  const fixture = emptyProject('外部项目', 'yaskawa-gp7');
  const malformed = [
    Buffer.from('not a gzip package'),
    gzipSync('{broken JSON'),
    payload(fixture, 999),
    payload({ ...fixture, scene: { ...fixture.scene, activeModelId: 'unknown-robot' } }),
  ];
  for (const bytes of malformed) {
    await importBytes(page, bytes);
    await expect(home(page).getByRole('alert')).toBeVisible();
    await expect(importButton(page)).toBeEnabled();
    await expect(cards(page)).toHaveCount(0);
    expect(await projects(page)).toEqual([]);
  }
  await page.evaluate(() => {
    const put = IDBObjectStore.prototype.put;
    IDBObjectStore.prototype.put = function (...args: Parameters<IDBObjectStore['put']>) {
      if (this.name === 'projects') {
        IDBObjectStore.prototype.put = put;
        throw new DOMException('epkg storage retry regression', 'QuotaExceededError');
      }
      return Reflect.apply(put, this, args);
    };
  });
  await importBytes(page, payload(fixture));
  await expect(home(page).getByRole('alert')).toContainText('epkg storage retry regression');
  await expect(importButton(page)).toBeEnabled();
  await expect(cards(page)).toHaveCount(0);
  expect(await projects(page)).toEqual([]);
  await importBytes(page, payload(fixture));
  await expect(cards(page)).toHaveCount(1);
  await expect(home(page).getByRole('alert')).toHaveCount(0);
  const restored = (await projects(page))[0];
  expect(restored.id).not.toBe(fixture.id);
  expect(restored.scene.activeModelId).toBe('yaskawa-gp7');
  await page.reload();
  await expect(cards(page)).toHaveCount(1);
  expect(await projects(page)).toEqual([restored]);
  expect(errors).toEqual([]);
});

test('file selection and slow import disable competing actions, and cancel restores the homepage', async ({ page }) => {
  const errors = observeBrowser(page);
  await page.goto('/');
  await expect(importButton(page)).toBeEnabled();
  let pending = page.waitForEvent('filechooser');
  await importButton(page).click();
  const cancelled = await pending;
  await expect(importButton(page)).toBeDisabled();
  await cancelled.element().evaluate(input => input.dispatchEvent(new Event('cancel')));
  await expect(importButton(page)).toBeEnabled();
  await expect(cards(page)).toHaveCount(0);
  await expect(home(page).getByRole('alert')).toHaveCount(0);

  await page.evaluate(() => {
    const read = File.prototype.arrayBuffer;
    File.prototype.arrayBuffer = async function () {
      File.prototype.arrayBuffer = read;
      await new Promise<void>(resolve => { (window as any).__releasePackageRead = resolve; });
      return Reflect.apply(read, this, []);
    };
  });
  const fixture = emptyProject('等待读取');
  await importBytes(page, payload(fixture));
  await expect.poll(() => page.evaluate(() => typeof (window as any).__releasePackageRead)).toBe('function');
  await expect(importButton(page)).toBeDisabled();
  for (const create of await home(page).getByRole('button', { name: '新建项目', exact: true }).all()) await expect(create).toBeDisabled();
  await expect(home(page).getByRole('status')).toContainText(/导入|读取/);
  await expect(cards(page)).toHaveCount(0);
  await page.evaluate(() => (window as any).__releasePackageRead());
  await expect(cards(page)).toHaveCount(1);
  await expect(importButton(page)).toBeEnabled();
  expect(errors).toEqual([]);
});

test('project import and export stay usable in both homepage themes', async ({ page }) => {
  const errors = observeBrowser(page);
  await page.setViewportSize({ width: 1000, height: 720 });
  await page.goto('/');
  await expect(importButton(page)).toBeEnabled();
  for (const theme of ['light', 'dark']) {
    if (await page.locator('html').getAttribute('data-theme') !== theme) await page.getByRole('button', { name: '切换主题', exact: true }).click();
    await expect(page.locator('html')).toHaveAttribute('data-theme', theme);
    const fixture = emptyProject('主题项目 ' + theme);
    await importBytes(page, payload(fixture));
    await expect(home(page).getByRole('button', { name: '打开项目 ' + fixture.name, exact: true })).toBeVisible();
    const project = (await projects(page)).find(row => row.name === fixture.name)!;
    await expect(card(page, project.id)).toBeVisible();
    await readableNotice(page);
    const pending = page.waitForEvent('download');
    await card(page, project.id).getByRole('button', { name: '导出项目 ' + fixture.name, exact: true }).click();
    const download = await pending;
    expect(download.suggestedFilename()).toBe(fixture.name + '.epkg');
    expect(JSON.parse(gunzipSync(await readFile((await download.path())!)).toString('utf8')).project).toEqual(project);
    await expect(home(page).getByRole('status')).toContainText('下载');
    await readableNotice(page);
    expect(await page.evaluate(() => Math.max(document.documentElement.scrollWidth - innerWidth, document.documentElement.scrollHeight - innerHeight))).toBeLessThanOrEqual(1);
    await page.screenshot({ path: test.info().outputPath('project-package-' + theme + '.png') });
  }
  await page.reload();
  await expect(page.locator('html')).toHaveAttribute('data-theme', 'dark');
  await expect(cards(page)).toHaveCount(2);
  expect(errors).toEqual([]);
});
