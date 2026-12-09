import { expect, test, type Page } from '@playwright/test';
import {
  bodyJoints as renderedJoints, captureCurrent, createPath, expectBodyJoints as expectRenderedJoints, observeBrowser,
  openPathMenu, runPathFromMenu, selectPath, selectRobotObject, setJoint,
} from './workspace-helpers';
import { openDefaultProject, waitForProjectScene } from './project-helpers';

test.setTimeout(180_000);
const MODEL = 'irb1100-4-0.58';
const production = process.env.EMULATION_UI_PREVIEW === '1';
const ready = [0, 20, -30, 0, 40, 0];
const obstacleName = 'path-obstacle';
const objects = (page: Page, kind: string) => page.locator(`[data-object-kind="${kind}"]`);
const robotChoice = (page: Page) => page.getByRole('checkbox', { name: '机器人', exact: true });
const modelChoice = (page: Page) => page.getByRole('checkbox', { name: '检测模型 ' + obstacleName, exact: true });
const runState = (page: Page) => page.locator('[data-run-phase]');

async function openWorkspace(page: Page) {
  await openDefaultProject(page); await waitForProjectScene(page, MODEL);
}
async function bodyJoints(page: Page): Promise<number[]> {
  if (!production) return renderedJoints(page);
  return objects(page, 'joint').locator('small').evaluateAll(nodes => nodes.map(node => Number(node.textContent!.replace('°', ''))));
}
async function expectBodyJoints(page: Page, joints: number[], epsilon = 1e-5) {
  if (!production) return expectRenderedJoints(page, joints, epsilon);
  // Production intentionally omits canvas diagnostics. Read the actual robot
  // inspector inputs for endpoint precision; frame samples below use tree UI.
  await selectRobotObject(page);
  await expect.poll(async () => {
    const actual = await Promise.all(joints.map((_, index) => page.getByRole('spinbutton', { name: `机器人关节 J${index + 1}`, exact: true }).inputValue()));
    return Math.max(...actual.map((value, index) => Math.abs(Number(value) - joints[index])));
  }).toBeLessThanOrEqual(epsilon);
}

async function importObstacle(page: Page): Promise<string> {
  // A thin closed box crossing the stationary base at z=40..60 mm. Its
  // horizontal faces cut actual base triangles; this is not an OBB-only hit.
  const positions = [[-180, -180, 40], [180, -180, 40], [180, 180, 40], [-180, 180, 40],
    [-180, -180, 60], [180, -180, 60], [180, 180, 60], [-180, 180, 60]];
  const faces = [[1, 3, 2], [1, 4, 3], [5, 6, 7], [5, 7, 8], [1, 2, 6], [1, 6, 5],
    [2, 3, 7], [2, 7, 6], [3, 4, 8], [3, 8, 7], [4, 1, 5], [4, 5, 8]];
  const obj = positions.map(p => 'v ' + p.join(' ')).join('\n') + '\n' + faces.map(face => 'f ' + face.join(' ')).join('\n');
  await page.getByRole('button', { name: '导入模型', exact: true }).click();
  const dialog = page.getByRole('dialog', { name: '导入模型', exact: true });
  await dialog.getByLabel('模型文件', { exact: true }).setInputFiles({ name: obstacleName + '.obj', mimeType: 'text/plain', buffer: Buffer.from(obj) });
  await dialog.getByRole('button', { name: '导入场景', exact: true }).click();
  await expect(dialog).toHaveCount(0); await expect(objects(page, 'surface')).toHaveCount(1);
  return (await objects(page, 'surface').getAttribute('data-object-id'))!;
}
async function preparePath(page: Page): Promise<string> {
  const pathId = await createPath(page);
  await setJoint(page, 1, 3);
  await expectBodyJoints(page, [3, ...ready.slice(1)]);
  await captureCurrent(page, pathId);
  await setJoint(page, 1, 0); await expectBodyJoints(page, ready);
  await selectPath(page, pathId);
  return pathId;
}
async function disableDemoZone(page: Page) {
  await objects(page, 'zone').first().click();
  await page.getByRole('checkbox', { name: '显示干涉区域', exact: true }).uncheck();
}
async function startSampling(page: Page) {
  await page.evaluate(() => {
    const scope = window as unknown as { collisionRunSampling: boolean; collisionRunSamples: { phase: string; joints: number[] }[] };
    scope.collisionRunSampling = true; scope.collisionRunSamples = [];
    const sample = () => {
      const canvas = document.querySelector<HTMLElement>('canvas[data-robot-joints]');
      const status = document.querySelector<HTMLElement>('[data-run-phase]');
      const joints = canvas?.dataset.robotJoints ? JSON.parse(canvas.dataset.robotJoints) : [...document.querySelectorAll('[data-object-kind="joint"] small')].map(node => Number(node.textContent!.replace('°', '')));
      if (joints.length === 6) scope.collisionRunSamples.push({ phase: status?.dataset.runPhase ?? '', joints });
      if (scope.collisionRunSampling) requestAnimationFrame(sample);
    };
    requestAnimationFrame(sample);
  });
}
async function assertNeverMoved(page: Page, before: number[]) {
  await expectBodyJoints(page, before);
  const samples = await page.evaluate(() => {
    const scope = window as unknown as { collisionRunSampling: boolean; collisionRunSamples: { phase: string; joints: number[] }[] };
    scope.collisionRunSampling = false; return scope.collisionRunSamples;
  });
  expect(samples.length).toBeGreaterThan(0);
  expect(samples.some(sample => sample.phase === 'running')).toBe(false);
  for (const sample of samples) expect(Math.max(...sample.joints.map((value, i) => Math.abs(value - before[i])))).toBeLessThan(1e-7);
}
async function expectCollisionBlock(page: Page, pathId: string) {
  const before = await bodyJoints(page);
  await startSampling(page); await runPathFromMenu(page, pathId);
  await expect(runState(page)).toHaveAttribute('data-run-phase', 'error', { timeout: 60_000 });
  await expect(runState(page)).toContainText('发生碰撞');
  await expect(runState(page)).toContainText(obstacleName);
  await assertNeverMoved(page, before);
}
async function home(page: Page) {
  await page.getByRole('button', { name: '返回主页', exact: true }).click();
  await expect(page.getByRole('main', { name: '项目管理', exact: true })).toBeVisible({ timeout: 30_000 });
}

test('each Path persists its robot/model collision selection, including hidden models, and a deleted selected model blocks running clearly', async ({ page }) => {
  const errors = observeBrowser(page); await openWorkspace(page); await disableDemoZone(page);
  const projectId = (await page.locator('[data-project-id]').getAttribute('data-project-id'))!;
  const surfaceId = await importObstacle(page), firstPath = await preparePath(page);
  await expect(robotChoice(page)).toBeChecked(); await expect(modelChoice(page)).not.toBeChecked();
  await modelChoice(page).check();
  const secondPath = await preparePath(page);
  await expect(robotChoice(page)).toBeChecked(); await expect(modelChoice(page)).not.toBeChecked();
  await robotChoice(page).uncheck();
  await selectPath(page, firstPath);
  await expect(robotChoice(page)).toBeChecked(); await expect(modelChoice(page)).toBeChecked();
  await objects(page, 'surface').click();
  await page.getByRole('checkbox', { name: '显示工件模型', exact: true }).uncheck();
  await home(page); await page.reload();
  await page.locator(`[data-project-card="${projectId}"] .project-card-open`).click();
  await waitForProjectScene(page, MODEL);
  await selectPath(page, firstPath);
  await expect(robotChoice(page)).toBeChecked(); await expect(modelChoice(page)).toBeChecked();
  await selectPath(page, secondPath);
  await expect(robotChoice(page)).not.toBeChecked(); await expect(modelChoice(page)).not.toBeChecked();
  await objects(page, 'surface').click();
  await expect(page.getByRole('checkbox', { name: '显示工件模型', exact: true })).not.toBeChecked();
  await objects(page, 'surface').click({ button: 'right' });
  await page.getByRole('menuitem', { name: '删除工件模型', exact: true }).click();
  await page.getByRole('dialog', { name: '删除工件模型', exact: true }).getByRole('button', { name: '删除', exact: true }).click();
  await expect(objects(page, 'surface')).toHaveCount(0);
  await selectPath(page, firstPath);
  const before = await bodyJoints(page);
  await startSampling(page);
  const menu = await openPathMenu(page, firstPath), run = menu.getByRole('menuitem', { name: '运行', exact: true });
  if (await run.isDisabled()) {
    await expect(run).toHaveAttribute('title', /已删除|不存在|缺失/);
    await page.keyboard.press('Escape');
  } else {
    await run.click();
    await expect(runState(page)).toHaveAttribute('data-run-phase', 'error', { timeout: 60_000 });
    await expect(runState(page)).toContainText(/已删除|不存在|缺失/);
  }
  await assertNeverMoved(page, before);
  await selectPath(page, firstPath);
  const missingModel = page.getByRole('checkbox', { name: '已删除模型 ' + surfaceId, exact: true });
  // Removing a stale selection removes its checkbox in the same render.
  // Assert disappearance instead of asking uncheck() to inspect the old node.
  await missingModel.click();
  await expect(missingModel).toHaveCount(0);
  await runPathFromMenu(page, firstPath);
  await expect(runState(page)).toHaveAttribute('data-run-phase', 'complete', { timeout: 60_000 });
  await expectBodyJoints(page, [3, ...ready.slice(1)], .001);
  expect(errors).toEqual([]);
});

test('selected actual model meshes block before animation even when hidden, while deselecting either collision participant allows the Path', async ({ page }) => {
  const errors = observeBrowser(page), workers: string[] = [];
  page.on('worker', worker => workers.push(worker.url()));
  await openWorkspace(page); await disableDemoZone(page);
  await importObstacle(page); const pathId = await preparePath(page);
  await modelChoice(page).check();
  await expectCollisionBlock(page, pathId);
  if (production) expect(workers.some(url => /\/assets\/path-collision\.worker-[^/]+\.js$/.test(new URL(url).pathname))).toBe(true);
  await objects(page, 'surface').click();
  await page.getByRole('checkbox', { name: '显示工件模型', exact: true }).uncheck();
  await selectPath(page, pathId);
  await expect(modelChoice(page)).toBeChecked();
  await expectCollisionBlock(page, pathId);
  await selectPath(page, pathId); await modelChoice(page).uncheck();
  await runPathFromMenu(page, pathId);
  await expect(runState(page)).toHaveAttribute('data-run-phase', 'complete', { timeout: 60_000 });
  await expectBodyJoints(page, [3, ...ready.slice(1)], .001);
  await setJoint(page, 1, 0); await expectBodyJoints(page, ready);
  await selectPath(page, pathId); await modelChoice(page).check(); await robotChoice(page).uncheck();
  await runPathFromMenu(page, pathId);
  await expect(runState(page)).toHaveAttribute('data-run-phase', 'complete', { timeout: 60_000 });
  await expectBodyJoints(page, [3, ...ready.slice(1)], .001);
  await selectPath(page, pathId);
  await page.screenshot({ path: '/tmp/emulation-path-collision-selection.png' });
  expect(errors).toEqual([]);
});
