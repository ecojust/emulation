import { expect, test, type Page } from '@playwright/test';
import { readFile } from 'node:fs/promises';
import { Quaternion, Vector3 } from 'three';
import { forwardKinematics } from '../../src/robot/kinematics';
import { getRobotModel } from '../../src/robot/model';
import type { Pose } from '../../src/robot/types';
import type { GrindingDiagnostics } from '../../src/robot/grinding-types';
import { openDefaultProject, waitForProjectScene } from './project-helpers';
import { captureCurrent, observeBrowser, openPathMenu, openScene, pathPoints, runPathFromMenu, selectRobotObject } from './workspace-helpers';
import { codeWorkspace, readSource } from './programming-helpers';

test.setTimeout(180_000);
const planner = (page: Page) => page.getByRole('dialog', { name: '打磨路径规划', exact: true });
async function importPlane(page: Page, name: string, pose: Pose) {
  const [w, x, y, z] = pose.orientation, rotation = new Quaternion(x, y, z, w), center = new Vector3(...pose.position);
  const vertices = [[-50, -50], [50, -50], [50, 50], [-50, 50]].map(([u, v]) => new Vector3(u, v, 0).applyQuaternion(rotation).add(center));
  const obj = vertices.map(vertex => 'v ' + vertex.toArray().map(value => value.toFixed(9)).join(' ')).join('\n') + '\nf 1 2 3\nf 1 3 4\n';
  await page.getByRole('button', { name: '导入模型', exact: true }).click();
  const dialog = page.getByRole('dialog', { name: '导入模型', exact: true });
  await dialog.getByLabel('模型文件', { exact: true }).setInputFiles({ name: name + '.obj', mimeType: 'text/plain', buffer: Buffer.from(obj) });
  await dialog.getByRole('button', { name: '导入场景', exact: true }).click();
  await expect(dialog).toHaveCount(0);
}
async function openPlanner(page: Page, pathId: string) {
  await (await openPathMenu(page, pathId)).getByRole('menuitem', { name: '路径规划', exact: true }).click();
  await expect(planner(page)).toBeVisible();
  await planner(page).getByRole('spinbutton', { name: '最小安全间距', exact: true }).fill('0');
}

// Uses only production-visible controls and point inspector data. This same
// case runs against the bundled Worker in check.yml, without DEV canvas hooks.
test('bundled auto planner applies a saved robtarget and rejects a selected TCP triangle without partial updates', async ({ page }) => {
  const errors = observeBrowser(page);
  await openDefaultProject(page); await waitForProjectScene(page, 'irb1100-4-0.58');
  await expect(page.getByText('机器人模型已加载 · 7/7', { exact: true })).toBeVisible();
  for (const zone of await page.locator('[data-object-kind="zone"]').all()) {
    await zone.click(); await page.getByRole('checkbox', { name: '显示干涉区域', exact: true }).uncheck();
  }
  const robot = getRobotModel('irb1100-4-0.58'), originalPose = forwardKinematics(robot, robot.readyJoints).pose;
  const point = await captureCurrent(page);
  await importPlane(page, 'distant-production-model', { position: [5000, 0, 0], orientation: [1, 0, 0, 0] });
  await openPlanner(page, point.pathId);
  await planner(page).getByRole('checkbox', { name: /^碰撞模型 distant-production-model/ }).check();
  await expect(planner(page).getByRole('checkbox', { name: '工具与模型', exact: true })).not.toBeChecked();
  await planner(page).getByRole('checkbox', { name: '工具与模型', exact: true }).check();
  await page.screenshot({ path: '/tmp/emulation-auto-adjust-dialog.png' });
  await planner(page).getByRole('button', { name: '一键自动规划并应用', exact: true }).click();
  await expect(planner(page)).toHaveCount(0, { timeout: 60_000 });
  await expect(pathPoints(page, point.pathId)).toHaveCount(1);
  await pathPoints(page, point.pathId).click();
  const inspector = page.locator('[data-target-point-id]');
  const savedPose = await inspector.getAttribute('data-world-pose');
  const savedConfiguration = await page.getByLabel('目标 robconf', { exact: true }).textContent();
  const pose = JSON.parse(savedPose!) as Pose;
  expect(new Vector3(...pose.position).distanceTo(new Vector3(...originalPose.position))).toBeLessThan(.001);
  expect(JSON.parse(savedConfiguration!)).toHaveLength(4);
  await runPathFromMenu(page, point.pathId);
  await expect(page.locator('[data-run-phase]')).toHaveAttribute('data-run-phase', 'complete', { timeout: 30_000 });
  await (await openPathMenu(page, point.pathId)).getByRole('menuitem', { name: '转换为程序', exact: true }).click();
  await expect(codeWorkspace(page)).toBeVisible({ timeout: 30_000 });
  const source = await readSource(page);
  expect(source.match(/\bCONST robtarget\b/g)).toHaveLength(1);
  await openScene(page);
  await importPlane(page, 'blocking-production-model', originalPose);
  await openPlanner(page, point.pathId);
  await expect(planner(page).getByRole('checkbox', { name: /^碰撞模型 distant-production-model/ })).toBeChecked();
  await expect(planner(page).getByRole('checkbox', { name: '工具与模型', exact: true })).toBeChecked();
  await planner(page).getByRole('checkbox', { name: '检查机器人包络', exact: true }).uncheck();
  await planner(page).getByRole('checkbox', { name: /^碰撞模型 blocking-production-model/ }).check();
  await planner(page).getByRole('button', { name: '一键自动规划并应用', exact: true }).click();
  await expect(planner(page).getByRole('status', { name: '路径规划结果', exact: true })).toHaveAttribute('data-grinding-status', 'failure', { timeout: 60_000 });
  const diagnostics = planner(page).getByRole('region', { name: '规划过程', exact: true });
  await expect(diagnostics).toBeVisible();
  await expect(diagnostics.getByRole('table', { name: '逐点筛选统计', exact: true }).locator('tbody tr')).toHaveCount(1);
  const pair = diagnostics.locator('.planning-event-list .planning-pair').first();
  await expect(pair).toContainText('工具包络');
  await expect(pair).toContainText('blocking-production-model');
  const pairText = await pair.textContent();
  await diagnostics.getByRole('heading', { name: '第 1 点的筛选明细', exact: true }).scrollIntoViewIfNeeded();
  await page.screenshot({ path: '/tmp/emulation-planning-diagnostics-production.png' });
  const downloading = page.waitForEvent('download');
  await diagnostics.getByRole('button', { name: '导出规划记录', exact: true }).click();
  const downloaded = await downloading;
  const report = JSON.parse(await readFile((await downloaded.path())!, 'utf8')) as { diagnostics: GrindingDiagnostics; objectNames: Record<string, string>; outcome: { status: string; failedTarget?: number } };
  expect(report.outcome).toMatchObject({ status: 'failure', failedTarget: 0 });
  expect(report.diagnostics.mode).toBe('auto');
  expect(report.diagnostics.targets).toHaveLength(1);
  expect(report.diagnostics.targets[0].attempts).toBeGreaterThan(1);
  expect(report.diagnostics.targets[0].ikSolutions).toBeGreaterThan(0);
  expect(report.diagnostics.targets[0].accepted).toBe(0);
  const collision = report.diagnostics.events.find(event => event.stage === 'candidate' && event.targetIndex === 0 && event.collision)?.collision;
  expect(collision).toMatchObject({ kind: 'model', bodyKind: 'tool', paddingMm: 0 });
  expect(report.objectNames[collision!.objectId]).toContain('blocking-production-model');
  expect(pairText).toContain(collision!.reason === 'hit' ? '包络相交、接触或包含' : '模型内外关系无法确定，未证明分离');
  expect(report.diagnostics.events.some(event => event.rollDeg === 15)).toBe(true);
  expect(report.diagnostics.events.at(-1)).toMatchObject({ stage: 'result', outcome: 'rejected' });
  await expect(planner(page).getByRole('button', { name: '应用到路径', exact: true })).toBeDisabled();
  await planner(page).getByRole('button', { name: '关闭路径规划', exact: true }).click();
  await pathPoints(page, point.pathId).click();
  expect(await page.locator('[data-target-point-id]').getAttribute('data-world-pose')).toBe(savedPose);
  expect(await page.getByLabel('目标 robconf', { exact: true }).textContent()).toBe(savedConfiguration);
  // Explicitly disable both imported collision pairs: the same geometry may
  // now contact the TCP. This is an option, never an implicit mesh exemption.
  await openPlanner(page, point.pathId);
  await planner(page).getByRole('checkbox', { name: '检查机器人包络', exact: true }).uncheck();
  await planner(page).getByRole('checkbox', { name: '工具与模型', exact: true }).uncheck();
  await planner(page).getByRole('checkbox', { name: /^碰撞模型 blocking-production-model/ }).check();
  await planner(page).getByRole('button', { name: '一键自动规划并应用', exact: true }).click();
  await expect(planner(page)).toHaveCount(0, { timeout: 60_000 });
  await expect(pathPoints(page, point.pathId)).toHaveCount(1);
  await selectRobotObject(page);
  for (const [index, joint] of robot.readyJoints.entries()) expect(Math.abs(Number(await page.getByRole('spinbutton', { name: `机器人关节 J${index + 1}`, exact: true }).inputValue()) - joint)).toBeLessThan(.001);
  expect(errors).toEqual([]);
});
