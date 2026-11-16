import { expect, test, type Page } from '@playwright/test';
import type { Pose } from '../../src/robot/types';
import { prepareCatalogFixtures, readCatalog } from './catalog-fixtures';
import { enterProject, waitForProjectScene } from './project-helpers';
import { codeEditor, downloadSource, generateSource, moduleList, openCode, readSource, replaceSource } from './programming-helpers';
import { captureCurrent, observeBrowser, openPathMenu, openScene, pathObjects, pathPoints, selectPoint, selectRobotObject, setJoint, type CapturedPoint } from './workspace-helpers';

test.setTimeout(180_000);
test.use({ actionTimeout: 15_000 });

let fixtures: Map<string, Buffer>;
test.beforeAll(async () => {
  test.setTimeout(180_000);
  fixtures = await prepareCatalogFixtures(await readCatalog());
});

const sourceDialog = (page: Page) => page.getByRole('dialog', { name: '从源码生成 Path', exact: true });
const extractButton = (page: Page) => page.getByRole('button', { name: '提取目标点生成 Path', exact: true });
const jointDialog = (page: Page) => page.getByRole('dialog', { name: '导出 Joint Target', exact: true });
const jointText = (page: Page) => jointDialog(page).getByRole('textbox', { name: 'Joint Target 文本', exact: true });

async function enterModel(page: Page, modelId: string, projectName: string) {
  await page.route(url => fixtures.has(url.href), async route => {
    const bytes = fixtures.get(route.request().url());
    if (!bytes) throw new Error(`Unexpected pinned model asset: ${route.request().url()}`);
    await route.fulfill({ status: 200, contentType: 'application/octet-stream', headers: { 'access-control-allow-origin': '*' }, body: bytes });
  });
  await page.goto('/');
  await enterProject(page, projectName, modelId);
  await waitForProjectScene(page, modelId);
  await selectRobotObject(page);
  await page.getByRole('button', { name: '示例起始姿态', exact: true }).click();
  await expect(page.getByRole('status', { name: '记录姿态提示', exact: true })).toContainText('摆好机器人');
}

async function jointInputs(page: Page): Promise<number[]> {
  await selectRobotObject(page);
  return Promise.all(Array.from({ length: 6 }, (_, i) => page.getByRole('spinbutton', { name: `机器人关节 J${i + 1}`, exact: true }).inputValue().then(Number)));
}

async function pointPose(page: Page, point: CapturedPoint): Promise<Pose> {
  await selectPoint(page, point);
  return JSON.parse((await page.locator('[data-target-point-id]').getAttribute('data-world-pose'))!) as Pose;
}

async function pathSnapshots(page: Page, pathId: string): Promise<{ point: CapturedPoint; pose: Pose }[]> {
  await openScene(page);
  const rows = await pathPoints(page, pathId).evaluateAll(elements => elements.map(element => ({
    id: element.getAttribute('data-object-id')!, name: element.getAttribute('data-point-name')!, pathId: element.getAttribute('data-path-id')!,
  })));
  const result: { point: CapturedPoint; pose: Pose }[] = [];
  for (const point of rows) result.push({ point, pose: await pointPose(page, point) });
  return result;
}

function expectPoseNear(actual: Pose, expected: Pose) {
  expect(Math.max(...actual.position.map((value, i) => Math.abs(value - expected.position[i])))).toBeLessThan(0.01);
  const dot = Math.abs(actual.orientation.reduce((sum, value, i) => sum + value * expected.orientation[i], 0));
  expect(2 * Math.acos(Math.min(1, dot)) * 180 / Math.PI).toBeLessThan(0.02);
}

/** Real keyboard selection: no DOM ranges, private editor state or mocked extraction. */
async function selectLines(page: Page, fromLine: number, lineCount: number) {
  const editor = codeEditor(page);
  await editor.click();
  await editor.press('ControlOrMeta+Home');
  for (let i = 0; i < fromLine; i++) await editor.press('ArrowDown');
  // Keep column zero: CM's smart Home would move to the indentation and
  // Shift+Down could then include part of the following ENDPROC token.
  for (let i = 0; i < lineCount; i++) await editor.press('Shift+ArrowDown');
  await expect(page.getByRole('region', { name: '机器人源码工作区', exact: true }).locator('.robot-code-statusbar code')).toHaveText(new RegExp(` · ${fromLine + lineCount + 1}:1$`));
  await expect(extractButton(page)).toBeEnabled();
}

async function selectMotions(page: Page, source: string, brand: string) {
  const lines = source.split('\n');
  const pattern = brand === 'ABB' ? /^\s*MoveL\s/i : brand === 'FANUC' ? /^\s*\d*:\s*L P\[/ : /^MOVL C\d{5}\b/;
  const indices = lines.flatMap((line, index) => pattern.test(line) ? [index] : []);
  expect(indices.length).toBeGreaterThan(0);
  expect(indices.at(-1)! - indices[0] + 1).toBe(indices.length);
  await selectLines(page, indices[0], indices.length);
}

async function fillMappings(page: Page) {
  const dialog = sourceDialog(page);
  const references = dialog.getByRole('combobox', { name: /^参考坐标系 / });
  const tools = dialog.getByRole('combobox', { name: /^源工具 / });
  if (await references.count() || await tools.count()) {
    await expect(dialog.getByRole('button', { name: '生成 Path', exact: true })).toBeDisabled();
  }
  for (const field of await references.all()) { await expect(field).toHaveValue(''); await field.selectOption('base'); }
  for (const field of await tools.all()) { await expect(field).toHaveValue(''); await field.selectOption('flange'); }
  const mapping = dialog.getByRole('checkbox', { name: '按当前仿真模型的轴角约定解释源程序关节值', exact: true });
  if (await mapping.count()) { await expect(mapping).not.toBeChecked(); await mapping.check(); }
}

async function createExtractedPath(page: Page, name: string, expectedCount: number, previousPathCount: number): Promise<string> {
  const dialog = sourceDialog(page);
  await expect(dialog).toBeVisible();
  await expect(dialog.getByRole('region', { name: '提取的目标点', exact: true }).locator('tbody tr')).toHaveCount(expectedCount);
  await dialog.getByRole('textbox', { name: '新 Path 名称', exact: true }).fill(name);
  await fillMappings(page);
  await dialog.getByRole('button', { name: '生成 Path', exact: true }).click();
  const outcome = await Promise.race([
    dialog.waitFor({ state: 'hidden', timeout: 30_000 }).then(() => 'created'),
    dialog.getByRole('alert').waitFor({ state: 'visible', timeout: 30_000 }).then(() => 'error'),
  ]);
  if (outcome === 'error') throw new Error('Source target creation failed: ' + await dialog.getByRole('alert').innerText());
  await expect(dialog).toHaveCount(0, { timeout: 30_000 });
  await expect(page.getByRole('region', { name: '机器人视口', exact: true })).toBeVisible();
  await expect(pathObjects(page)).toHaveCount(previousPathCount + 1);
  const added = pathObjects(page).filter({ hasText: name });
  await expect(added).toHaveCount(1);
  const id = (await added.getAttribute('data-object-id'))!;
  await expect(pathPoints(page, id)).toHaveCount(expectedCount);
  return id;
}

async function openJointExport(page: Page, pathId: string) {
  const menu = await openPathMenu(page, pathId);
  await menu.getByRole('menuitem', { name: '导出 Joint Target', exact: true }).click();
  await expect(jointDialog(page)).toBeVisible({ timeout: 30_000 });
  await expect(jointText(page)).toHaveAttribute('readonly', '');
}

async function exportedRows(page: Page): Promise<{ name: string; joints: number[] }[]> {
  return jointDialog(page).getByRole('table', { name: '关节角列表', exact: true }).locator('tbody tr').evaluateAll(rows => rows.map(row => ({
    name: row.querySelector('th')!.textContent!, joints: [...row.querySelectorAll('td')].map(cell => Number(cell.textContent)),
  })));
}

for (const model of [
  { id: 'irb1100-4-0.475', brand: 'ABB', theme: 'light', definitions: true },
  { id: 'irb1100-4-0.58', brand: 'ABB', theme: 'dark', definitions: false },
  { id: 'fanuc-crx10ia-l', brand: 'FANUC', theme: 'light', definitions: false },
  { id: 'fanuc-r2000ib-165f', brand: 'FANUC', theme: 'dark', definitions: false },
  { id: 'yaskawa-gp7', brand: 'Yaskawa', theme: 'light', definitions: false },
  { id: 'yaskawa-gp110', brand: 'Yaskawa', theme: 'dark', definitions: false },
] as const) {
  test(`${model.id} selected source creates an independent Path and exports verified joint targets`, async ({ page }) => {
    const browserErrors = observeBrowser(page);
    await enterModel(page, model.id, `${model.id} source targets`);
    if (await page.locator('html').getAttribute('data-theme') !== model.theme) await page.getByRole('button', { name: '切换主题', exact: true }).click();
    if (model.brand === 'ABB') {
      // Precision export does not snap a rounded target back across a cf boundary.
      // Keep this successful roundtrip away from zero-degree axis boundaries.
      await setJoint(page, 1, 15);
      await setJoint(page, 4, 20);
      await setJoint(page, 6, -20);
    }
    const initialJoints = await jointInputs(page);
    const first = await captureCurrent(page);
    const firstPose = await pointPose(page, first);
    await setJoint(page, 1, initialJoints[0] + 5);
    await expect(page.getByRole('spinbutton', { name: '机器人关节 J1', exact: true })).toHaveValue(String(initialJoints[0] + 5));
    const secondJoints = await jointInputs(page);
    const second = await captureCurrent(page, first.pathId);
    const secondPose = await pointPose(page, second);
    if (model.id === 'irb1100-4-0.475') {
      // Scene-only teaching must export without first loading the code editor.
      await expect(codeEditor(page)).toHaveCount(0);
      await openJointExport(page, first.pathId);
      const sceneRows = await exportedRows(page);
      expect(sceneRows.map(row => row.name)).toEqual([first.name, second.name]);
      for (const [index, expected] of [initialJoints, secondJoints].entries()) {
        expect(Math.max(...sceneRows[index].joints.map((value, axis) => Math.abs(value - expected[axis])))).toBeLessThan(0.001);
      }
      expect(await jointText(page).inputValue()).toContain('CONST jointtarget J_P001');
      await jointDialog(page).getByRole('button', { name: '关闭', exact: true }).click();
      await expect(jointDialog(page)).toHaveCount(0);
      await expect(page.getByRole('region', { name: '机器人视口', exact: true })).toBeVisible();
    }
    // The scene tree is replaced by the module list in program view, so take
    // this baseline while the actual object tree is mounted.
    const originalPathCount = await pathObjects(page).count();
    expect(originalPathCount).toBe(1);
    let generated = await generateSource(page, first.pathId);
    const rawImported = model.id === 'irb1100-4-0.58';
    if (rawImported) {
      // Exercise raw UTF-16 selection offsets with a BOM, CRLF and non-BMP
      // text before the motion, using the user's actual file import action.
      generated = '\ufeff' + generated.replace('\n', '\n  ! 中文目标 😀\n').replace(/\n/g, '\r\n');
      const chooser = page.waitForEvent('filechooser');
      await page.getByRole('button', { name: '导入源码', exact: true }).click();
      await (await chooser).setFiles({ name: 'selected.mod', mimeType: 'text/plain', buffer: Buffer.from(generated) });
      await expect(moduleList(page).getByRole('option', { name: 'selected.mod', exact: true })).toHaveAttribute('aria-selected', 'true');
    }
    await codeEditor(page).press('ControlOrMeta+Home');
    await expect(extractButton(page)).toBeDisabled();
    if (model.definitions) {
      const lines = generated.split('\n'), firstDefinition = lines.findIndex(line => /CONST robtarget P001\b/.test(line));
      expect(firstDefinition).toBeGreaterThanOrEqual(0);
      await selectLines(page, firstDefinition, 2);
    } else await selectMotions(page, generated, model.brand);

    // Both the toolbar and the actual right-click menu preserve the selection.
    if (model.theme === 'dark') {
      const selectedLine = codeEditor(page).locator('.cm-line').filter({ hasText: model.brand === 'ABB' ? /MoveL\s/ : model.brand === 'FANUC' ? /L P\[/ : /MOVL C\d/ }).first();
      await selectedLine.click({ button: 'right', position: { x: 20, y: 5 } });
      const menu = page.getByRole('menu', { name: '源码右键菜单', exact: true });
      await menu.getByRole('menuitem', { name: '提取目标点生成 Path', exact: true }).click();
    } else await extractButton(page).click();
    const importedId = await createExtractedPath(page, 'Selected targets', 2, originalPathCount);
    expect(importedId).not.toBe(first.pathId);
    const original = await pathSnapshots(page, first.pathId), imported = await pathSnapshots(page, importedId);
    expect(original.map(item => item.point.id)).toEqual([first.id, second.id]);
    for (const [index, expected] of [firstPose, secondPose].entries()) {
      expectPoseNear(original[index].pose, expected);
      expectPoseNear(imported[index].pose, expected);
    }
    expect(new Set(imported.map(item => item.point.id)).size).toBe(2);
    await openCode(page);
    if (rawImported) expect((await downloadSource(page)).bytes.equals(Buffer.from(generated))).toBe(true);
    else expect(await readSource(page)).toBe(generated);

    await openJointExport(page, importedId);
    const rows = await exportedRows(page), text = await jointText(page).inputValue();
    expect(rows.map(row => row.name)).toEqual(imported.map(item => item.point.name));
    for (const [index, expected] of [initialJoints, secondJoints].entries()) {
      expect(rows[index].joints).toHaveLength(6);
      expect(Math.max(...rows[index].joints.map((value, axis) => Math.abs(value - expected[axis])))).toBeLessThan(model.brand === 'ABB' ? 0.001 : 0.2);
    }
    if (model.brand === 'ABB') {
      const reach = model.id.endsWith('0.475') ? '0.475' : '0.58';
      const modelComment = `! Robot model: ABB IRB 1100-4/${reach} (${model.id})`;
      expect(text.startsWith(modelComment + '\n')).toBe(true);
      expect(generated).toContain(modelComment);
      expect(text.match(/^CONST jointtarget J_P\d+ :=/gm)).toHaveLength(2);
      expect(text).toContain('[9E9,9E9,9E9,9E9,9E9,9E9]');
    } else if (model.brand === 'FANUC') {
      expect(text).toContain('/POS');
      expect(text.match(/^P\[\d+\]\{/gm)).toHaveLength(2);
      expect(text).toContain('UF : {{UF}}, UT : {{UT}}');
    } else {
      const data = JSON.parse(text);
      expect(data).toMatchObject({ format: 'emulation-joint-targets', modelId: model.id, units: 'deg', controllerReady: false });
      expect(data.points).toEqual(rows.map(row => ({ name: row.name, joints: row.joints })));
      expect(text).not.toContain('///PULSE');
    }
    await page.context().grantPermissions(['clipboard-read', 'clipboard-write']);
    await jointDialog(page).getByRole('button', { name: '复制 Joint Target', exact: true }).click();
    await expect(jointDialog(page).getByRole('status', { name: 'Joint Target 复制状态', exact: true })).toContainText('已复制');
    expect(await page.evaluate(() => navigator.clipboard.readText())).toBe(text);
    await expect(page.locator('html')).toHaveAttribute('data-theme', model.theme);
    await page.screenshot({ path: `/tmp/emulation-source-path-joints-${model.id}.png` });
    await jointDialog(page).getByRole('button', { name: '关闭', exact: true }).click();
    await expect(jointDialog(page)).toHaveCount(0);
    const afterExport = await pathSnapshots(page, importedId);
    expect(afterExport).toEqual(imported);
    expect(browserErrors).toEqual([]);
  });
}

test('irb1100 joint export reports rounded configuration boundaries without changing the Path', async ({ page }) => {
  const browserErrors = observeBrowser(page);
  await enterModel(page, 'irb1100-4-0.58', 'Joint export configuration boundary');
  await setJoint(page, 1, 5);
  const point = await captureCurrent(page);
  const original = await pathSnapshots(page, point.pathId);
  const menu = await openPathMenu(page, point.pathId);
  await menu.getByRole('menuitem', { name: '导出 Joint Target', exact: true }).click();
  await expect(page.locator('.workspace-message[role="status"]')).toContainText('没有满足原 robconf 的精确逆解');
  await expect(jointDialog(page)).toHaveCount(0);
  expect(await pathSnapshots(page, point.pathId)).toEqual(original);
  expect(browserErrors).toEqual([]);
});

test('selection extraction cancels without editing, rejects partial and unreachable targets atomically, and preserves repeated motion order', async ({ page }) => {
  const browserErrors = observeBrowser(page);
  await enterModel(page, 'irb1100-4-0.58', 'Source selection boundaries');
  const first = await captureCurrent(page), firstPose = await pointPose(page, first);
  const joints = await jointInputs(page);
  await setJoint(page, 1, joints[0] + 5);
  const second = await captureCurrent(page, first.pathId), secondPose = await pointPose(page, second);
  const originalPoints = await pathSnapshots(page, first.pathId);
  const originalPathCount = await pathObjects(page).count();
  expect(originalPathCount).toBe(1);
  const source = await generateSource(page, first.pathId);
  async function expectOriginalPathOnly() {
    // Closing the dialog is not enough: program view unmounts the object tree.
    await openScene(page);
    await expect(pathObjects(page)).toHaveCount(originalPathCount);
    expect(await pathSnapshots(page, first.pathId)).toEqual(originalPoints);
    await openCode(page);
  }

  const marked = source + '\n! selection cancellation must not consume Undo';
  await replaceSource(page, marked);
  await selectMotions(page, marked, 'ABB');
  await extractButton(page).click();
  await expect(sourceDialog(page)).toBeVisible();
  await sourceDialog(page).getByRole('button', { name: '取消', exact: true }).click();
  expect(await readSource(page)).toBe(marked);
  await codeEditor(page).press('ControlOrMeta+z');
  expect(await readSource(page)).toBe(source);
  await expectOriginalPathOnly();

  // Select all but the semicolon of one motion: this must not silently turn
  // a partly selected instruction into a complete target import.
  const firstMotion = source.split('\n').findIndex(line => /^\s*MoveL\b/.test(line));
  await selectLines(page, firstMotion, 1);
  await codeEditor(page).press('Shift+ArrowLeft');
  await codeEditor(page).press('Shift+ArrowLeft');
  await extractButton(page).click();
  await expect(page.getByRole('status', { name: '源码状态', exact: true })).toContainText(/完整|截断/);
  await expect(sourceDialog(page)).toHaveCount(0);
  await expectOriginalPathOnly();

  const dynamic = source.replace('MoveL P001,', 'MoveL Offs(P001,0,0,0),');
  expect(dynamic).not.toBe(source);
  await replaceSource(page, dynamic);
  await selectMotions(page, dynamic, 'ABB');
  await extractButton(page).click();
  await expect(page.getByRole('status', { name: '源码状态', exact: true })).toContainText(/字面量|静态|动态|表达式|Offs|仅支持/);
  await expect(sourceDialog(page)).toHaveCount(0);
  await expectOriginalPathOnly();

  const unreachable = source.replace(/(CONST robtarget P002\s*:=\s*\[\[)[^,]+/, (_match, prefix: string) => prefix + '100000');
  expect(unreachable).not.toBe(source);
  await replaceSource(page, unreachable);
  await selectMotions(page, unreachable, 'ABB');
  await extractButton(page).click();
  await expect(sourceDialog(page)).toBeVisible();
  await fillMappings(page);
  await sourceDialog(page).getByRole('button', { name: '生成 Path', exact: true }).click();
  await expect(sourceDialog(page).getByRole('alert')).toContainText(/无法|可达|逆解|求解/, { timeout: 30_000 });
  await sourceDialog(page).getByRole('button', { name: '取消', exact: true }).click();
  await expectOriginalPathOnly();

  const motions = source.match(/^[ \t]*MoveL[^\r\n]+/gm)!;
  expect(motions).toHaveLength(2);
  const reordered = source.replace(motions.join('\n'), [motions[1], motions[0], motions[1]].join('\n'));
  expect(reordered).not.toBe(source);
  await replaceSource(page, reordered);
  await selectMotions(page, reordered, 'ABB');
  await extractButton(page).click();
  const created = await createExtractedPath(page, 'Repeated sequence', 3, originalPathCount);
  const imported = await pathSnapshots(page, created);
  expect(imported.map(point => point.point.name)).toEqual(['P003', 'P004', 'P005']);
  for (const [index, expected] of [secondPose, firstPose, secondPose].entries()) expectPoseNear(imported[index].pose, expected);
  await openCode(page);
  expect(await readSource(page)).toBe(reordered);
  expect(browserErrors).toEqual([]);
});
