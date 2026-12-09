import { expect, test, type Page } from '@playwright/test';
import { readFile } from 'node:fs/promises';
import { Quaternion, Vector3 } from 'three';
import { forwardKinematics, quaternionDistanceDeg } from '../../src/robot/kinematics';
import { getRobotModel } from '../../src/robot/model';
import type { JointAngles, Pose } from '../../src/robot/types';
import type { GrindingDiagnostics } from '../../src/robot/grinding-types';
import { bodyCanvas, bodyJoints, bodyPose, captureCurrent, observeBrowser, openPathMenu, openWorkspace, pathPoints, runPathFromMenu, selectPath } from './workspace-helpers';
import { waitForProjectScene } from './project-helpers';
import { codeWorkspace, readSource } from './programming-helpers';

test.setTimeout(180_000);
const planner = (page: Page) => page.getByRole('dialog', { name: '打磨路径规划', exact: true });
const result = (page: Page) => planner(page).getByRole('status', { name: '路径规划结果', exact: true });
async function disableZones(page: Page) {
  for (const zone of await page.locator('[data-object-kind="zone"]').all()) {
    await zone.click();
    await page.getByRole('checkbox', { name: '显示干涉区域', exact: true }).uncheck();
  }
}
async function openPlanner(page: Page, pathId: string, targets?: Pose[]) {
  await (await openPathMenu(page, pathId)).getByRole('menuitem', { name: '路径规划', exact: true }).click();
  await expect(planner(page)).toBeVisible();
  if (targets) await planner(page).getByRole('textbox', { name: '目标点列表', exact: true }).fill(targets.map(pose => [...pose.position, ...pose.orientation].join(' ')).join('\n'));
  await planner(page).getByRole('spinbutton', { name: '最小安全间距', exact: true }).fill('0');
}
async function importPlane(page: Page, name: string, pose: Pose) {
  const [w, x, y, z] = pose.orientation, rotation = new Quaternion(x, y, z, w), center = new Vector3(...pose.position);
  const vertices = [[-50, -50], [50, -50], [50, 50], [-50, 50]].map(([u, v]) => new Vector3(u, v, 0).applyQuaternion(rotation).add(center));
  const obj = vertices.map(vertex => 'v ' + vertex.toArray().map(value => value.toFixed(9)).join(' ')).join('\n') + '\nf 1 2 3\nf 1 3 4\n';
  await page.getByRole('button', { name: '导入模型', exact: true }).click();
  const dialog = page.getByRole('dialog', { name: '导入模型', exact: true });
  await dialog.getByLabel('模型文件', { exact: true }).setInputFiles({ name: name + '.obj', mimeType: 'text/plain', buffer: Buffer.from(obj) });
  await dialog.getByRole('button', { name: '导入场景', exact: true }).click();
  await expect(dialog).toHaveCount(0);
  await expect(page.locator('[data-object-kind="surface"]')).toHaveCount(1);
}
async function renderedPoints(page: Page, pathId: string): Promise<Pose[]> {
  const paths = JSON.parse((await bodyCanvas(page).getAttribute('data-scene-paths'))!) as { id: string; points: Pose[] }[];
  return paths.find(path => path.id === pathId)!.points;
}
function normal(pose: Pose) {
  const [w, x, y, z] = pose.orientation;
  return new Vector3(0, 0, 1).applyQuaternion(new Quaternion(x, y, z, w));
}

test('one-click auto adjustment atomically applies targets with continuous robconf and persists selected collision models', async ({ page }) => {
  const errors = observeBrowser(page);
  await openWorkspace(page); await disableZones(page);
  const originalPose = await bodyPose(page), originalJoints = await bodyJoints(page);
  const point = await captureCurrent(page);
  await importPlane(page, 'far-obstacle', { position: [5000, 0, 0], orientation: [1, 0, 0, 0] });
  await selectPath(page, point.pathId);
  const collisionInspector = page.getByRole('group', { name: '碰撞检测对象', exact: true });
  await expect(collisionInspector.getByRole('checkbox', { name: '工具与模型', exact: true })).not.toBeChecked();
  await collisionInspector.getByRole('checkbox', { name: '机器人', exact: true }).uncheck();
  await collisionInspector.getByRole('checkbox', { name: /^检测模型 far-obstacle/ }).check();
  const next = [...originalJoints] as JointAngles; next[0] += 1; next[5] += 3;
  const targets = [originalPose, forwardKinematics(getRobotModel('irb1100-4-0.58'), next).pose];
  await openPlanner(page, point.pathId, targets);
  await expect(planner(page).getByRole('checkbox', { name: '检查机器人包络', exact: true })).not.toBeChecked();
  await expect(planner(page).getByRole('checkbox', { name: /^碰撞模型 far-obstacle/ })).toBeChecked();
  await expect(planner(page).getByRole('checkbox', { name: '工具与模型', exact: true })).not.toBeChecked();
  await planner(page).getByRole('checkbox', { name: '检查机器人包络', exact: true }).check();
  await planner(page).getByRole('checkbox', { name: '工具与模型', exact: true }).check();
  await planner(page).getByRole('button', { name: '一键自动规划并应用', exact: true }).click();
  await expect(planner(page)).toHaveCount(0, { timeout: 90_000 });
  await selectPath(page, point.pathId);
  await expect(collisionInspector.getByRole('checkbox', { name: '机器人', exact: true })).toBeChecked();
  await expect(collisionInspector.getByRole('checkbox', { name: /^检测模型 far-obstacle/ })).toBeChecked();
  await expect(collisionInspector.getByRole('checkbox', { name: '工具与模型', exact: true })).toBeChecked();
  await expect(pathPoints(page, point.pathId)).toHaveCount(2);
  await expect.poll(async () => (await renderedPoints(page, point.pathId)).length).toBe(2);
  const poses = await renderedPoints(page, point.pathId);
  for (const [index, pose] of poses.entries()) {
    expect(new Vector3(...pose.position).distanceTo(new Vector3(...targets[index].position))).toBeLessThan(.001);
    expect(normal(pose).dot(normal(targets[index]))).toBeGreaterThan(1 - 1e-8);
    expect(quaternionDistanceDeg(pose.orientation, targets[index].orientation)).toBeLessThan(1e-5);
  }
  const configurations: number[][] = [];
  for (const element of await pathPoints(page, point.pathId).all()) {
    await element.click();
    configurations.push(JSON.parse((await page.getByLabel('目标 robconf', { exact: true }).textContent())!));
  }
  expect(configurations.every(configuration => configuration.length === 4 && configuration[3] === configurations[0][3])).toBe(true);
  expect(await bodyJoints(page)).toEqual(originalJoints);
  // Automatic application closes the planner, but the actual selected
  // candidates remain reviewable when the same Path is reopened.
  await openPlanner(page, point.pathId);
  await planner(page).getByText('上次规划过程（历史记录）', { exact: true }).click();
  const history = planner(page).getByRole('region', { name: '规划过程', exact: true });
  await expect(history).toBeVisible();
  await expect(history.getByRole('table', { name: '逐点筛选统计', exact: true }).locator('tbody tr')).toHaveCount(2);
  await expect(history).toContainText('最终关节');
  await expect(history).toContainText('robconf');
  await expect(history.getByRole('table').locator('tbody tr').first()).toContainText('RZ 0°');
  await history.getByRole('button', { name: '第 2 点', exact: true }).click();
  await expect(history.getByRole('heading', { name: '第 2 点的筛选明细', exact: true })).toBeVisible();
  await expect(planner(page)).toContainText('不代表当前场景已通过验证');
  await expect(planner(page).getByRole('button', { name: '应用到路径', exact: true })).toBeDisabled();
  await planner(page).getByRole('button', { name: '关闭路径规划', exact: true }).click();
  const projectId = (await page.locator('[data-project-id]').getAttribute('data-project-id'))!;
  await page.getByRole('button', { name: '返回主页', exact: true }).click();
  await expect(page.getByRole('main', { name: '项目管理', exact: true })).toBeVisible();
  await page.locator(`[data-project-card="${projectId}"] .project-card-open`).click();
  await waitForProjectScene(page, 'irb1100-4-0.58');
  await openPlanner(page, point.pathId);
  await expect(planner(page).getByRole('checkbox', { name: '检查机器人包络', exact: true })).toBeChecked();
  await expect(planner(page).getByRole('checkbox', { name: /^碰撞模型 far-obstacle/ })).toBeChecked();
  await expect(planner(page).getByRole('checkbox', { name: '工具与模型', exact: true })).toBeChecked();
  await planner(page).getByRole('button', { name: '关闭路径规划', exact: true }).click();
  await runPathFromMenu(page, point.pathId);
  await expect(page.locator('[data-run-phase]')).toHaveAttribute('data-run-phase', 'complete', { timeout: 30_000 });
  await (await openPathMenu(page, point.pathId)).getByRole('menuitem', { name: '转换为程序', exact: true }).click();
  // The first source editor load is lazy; the captured failure previously
  // reached its loading placeholder before the shared helper's 5s deadline.
  await expect(codeWorkspace(page)).toBeVisible({ timeout: 30_000 });
  const source = await readSource(page);
  expect(source.match(/\bCONST robtarget\b/g)).toHaveLength(2);
  expect(errors).toEqual([]);
});

test('selected imported triangles at the TCP reject auto adjustment without changing the original Path', async ({ page }) => {
  const errors = observeBrowser(page);
  await openWorkspace(page); await disableZones(page);
  const originalPose = await bodyPose(page), originalJoints = await bodyJoints(page);
  const point = await captureCurrent(page);
  const original = await renderedPoints(page, point.pathId);
  await importPlane(page, 'blocking-surface', originalPose);
  await openPlanner(page, point.pathId, [originalPose, { ...originalPose, position: [originalPose.position[0] + 1, originalPose.position[1], originalPose.position[2]] }]);
  await planner(page).getByRole('checkbox', { name: /^碰撞模型 blocking-surface/ }).check();
  await planner(page).getByRole('checkbox', { name: '检查机器人包络', exact: true }).uncheck();
  await planner(page).getByRole('checkbox', { name: '工具与模型', exact: true }).check();
  await planner(page).getByRole('button', { name: '一键自动规划并应用', exact: true }).click();
  await expect(result(page)).toHaveAttribute('data-grinding-status', 'failure', { timeout: 90_000 });
  await expect(planner(page)).toBeVisible();
  await expect(planner(page).getByRole('button', { name: '应用到路径', exact: true })).toBeDisabled();
  await expect(result(page)).toContainText('第 1 点');
  const diagnostics = planner(page).getByRole('region', { name: '规划过程', exact: true });
  await expect(diagnostics).toBeVisible();
  const rows = diagnostics.getByRole('table', { name: '逐点筛选统计', exact: true }).locator('tbody tr');
  await expect(rows).toHaveCount(2);
  await expect(diagnostics.getByRole('heading', { name: '第 1 点的筛选明细', exact: true })).toBeVisible();
  const pair = diagnostics.locator('.planning-event-list .planning-pair').first();
  await expect(pair).toContainText('工具包络');
  await expect(pair).toContainText('blocking-surface');
  await expect(pair).toContainText(/包络相交、接触或包含|模型内外关系无法确定，未证明分离/);
  const firstPairText = await pair.textContent();
  await expect(diagnostics).toContainText('robconf');
  await diagnostics.getByRole('heading', { name: '第 1 点的筛选明细', exact: true }).scrollIntoViewIfNeeded();
  await page.screenshot({ path: '/tmp/emulation-planning-diagnostics.png' });
  await diagnostics.getByRole('checkbox', { name: '只看未通过', exact: true }).check();
  await expect(diagnostics.locator('.planning-event-list li').first()).toHaveAttribute('data-diagnostic-outcome', 'rejected');
  await expect(diagnostics.locator('.planning-event-list li:not([data-diagnostic-outcome="rejected"])')).toHaveCount(0);
  await diagnostics.getByRole('button', { name: '第 2 点', exact: true }).click();
  await expect(diagnostics.getByRole('heading', { name: '第 2 点的筛选明细', exact: true })).toBeVisible();
  await expect(rows.nth(1)).toHaveAttribute('aria-selected', 'true');
  await diagnostics.getByText(/^搜索阶段与最终原因（/).click();
  await expect(diagnostics.locator('.planning-phases')).toContainText('RZ');
  const downloading = page.waitForEvent('download');
  await diagnostics.getByRole('button', { name: '导出规划记录', exact: true }).click();
  const download = await downloading;
  expect(download.suggestedFilename()).toBe('planning-diagnostics.json');
  const report = JSON.parse(await readFile((await download.path())!, 'utf8')) as { diagnostics: GrindingDiagnostics; objectNames: Record<string, string> };
  expect(report.diagnostics.mode).toBe('auto');
  expect(report.diagnostics.targets).toHaveLength(2);
  expect(report.diagnostics.targets[0].attempts).toBeGreaterThan(1);
  expect(report.diagnostics.targets[0].ikSolutions).toBeGreaterThan(0);
  expect(report.diagnostics.targets[0].accepted).toBe(0);
  expect(report.diagnostics.targets[0].rejected).toBe(report.diagnostics.targets[0].ikSolutions);
  expect(report.diagnostics.targets[1].attempts).toBeGreaterThan(0);
  expect(report.diagnostics.events.some(event => event.rollDeg === 15)).toBe(true);
  expect(report.diagnostics.events.some(event => event.rollDeg === -15)).toBe(true);
  const collision = report.diagnostics.events.find(event => event.stage === 'candidate' && event.targetIndex === 0 && event.collision)?.collision;
  expect(collision).toMatchObject({ kind: 'model', bodyKind: 'tool', paddingMm: 0 });
  expect(firstPairText).toContain(collision!.reason === 'hit' ? '包络相交、接触或包含' : '模型内外关系无法确定，未证明分离');
  expect(report.objectNames[collision!.objectId]).toContain('blocking-surface');
  expect(report.diagnostics.events.at(-1)).toMatchObject({ stage: 'result', outcome: 'rejected' });
  expect(report).not.toHaveProperty('path');
  // Editing clears the current result; the old report can only return under
  // its explicit historical label and cannot enable application.
  await planner(page).getByRole('spinbutton', { name: '最小安全间距', exact: true }).fill('1');
  await expect(diagnostics).toHaveCount(0);
  await expect(planner(page).getByRole('button', { name: '应用到路径', exact: true })).toBeDisabled();
  await planner(page).getByRole('button', { name: '关闭路径规划', exact: true }).click();
  await openPlanner(page, point.pathId);
  await planner(page).getByText('上次规划过程（历史记录）', { exact: true }).click();
  await expect(planner(page).getByRole('region', { name: '规划过程', exact: true })).toContainText('安全间距 0 mm');
  await expect(planner(page).getByRole('button', { name: '应用到路径', exact: true })).toBeDisabled();
  await planner(page).getByRole('button', { name: '关闭路径规划', exact: true }).click();
  await expect(pathPoints(page, point.pathId)).toHaveCount(1);
  expect(await renderedPoints(page, point.pathId)).toEqual(original);
  expect(await bodyJoints(page)).toEqual(originalJoints);
  expect(errors).toEqual([]);
});

test('cancelling one-click planning leaves the saved robtarget unchanged', async ({ page }) => {
  const errors = observeBrowser(page);
  await openWorkspace(page); await disableZones(page);
  const originalPose = await bodyPose(page), originalJoints = await bodyJoints(page);
  const point = await captureCurrent(page);
  const original = await renderedPoints(page, point.pathId);
  const originalConfiguration = await page.getByLabel('目标 robconf', { exact: true }).textContent();
  // A long valid target list gives the real worker enough work for a user
  // cancellation. No synthetic result or worker response is injected.
  const targets: Pose[] = Array.from({ length: 256 }, (_, index) => ({ ...originalPose,
    position: [originalPose.position[0], originalPose.position[1] + index % 2, originalPose.position[2]] }));
  await openPlanner(page, point.pathId, targets);
  await planner(page).getByRole('button', { name: '一键自动规划并应用', exact: true }).click();
  await planner(page).getByRole('button', { name: '取消计算', exact: true }).click();
  await expect(result(page)).toContainText('已取消计算');
  await expect(planner(page).getByRole('button', { name: '应用到路径', exact: true })).toBeDisabled();
  await planner(page).getByRole('button', { name: '关闭路径规划', exact: true }).click();
  await pathPoints(page, point.pathId).click();
  expect(await page.getByLabel('目标 robconf', { exact: true }).textContent()).toBe(originalConfiguration);
  expect(await renderedPoints(page, point.pathId)).toEqual(original);
  expect(await bodyJoints(page)).toEqual(originalJoints);
  await expect(pathPoints(page, point.pathId)).toHaveCount(1);
  expect(errors).toEqual([]);
});
