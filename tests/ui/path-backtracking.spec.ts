import { expect, test, type Page } from '@playwright/test';
import { readFile } from 'node:fs/promises';
import { Quaternion, Vector3 } from 'three';
import { forwardKinematics } from '../../src/robot/kinematics';
import { getRobotModel } from '../../src/robot/model';
import { parseRobtarget } from '../../src/robot/rapid';
import type { GrindingAutoStrategy, GrindingDiagnosticEvent, GrindingDiagnostics } from '../../src/robot/grinding-types';
import type { JointAngles, Pose } from '../../src/robot/types';
import { openDefaultProject, waitForProjectScene } from './project-helpers';
import { captureCurrent, observeBrowser, openPathMenu, pathPoints, selectRobotObject, setJoint } from './workspace-helpers';

test.setTimeout(180_000);
const model = getRobotModel('irb1100-4-0.58');
const planner = (page: Page) => page.getByRole('dialog', { name: '打磨路径规划', exact: true });
const result = (page: Page) => planner(page).getByRole('status', { name: '路径规划结果', exact: true });
const record = (page: Page) => planner(page).getByRole('region', { name: '规划过程', exact: true });
type ExportEvent = GrindingDiagnosticEvent & { fromRobtarget?: string; toRobtarget?: string };
type ExportReport = { outcome: { status: string; code?: string }; diagnostics: Omit<GrindingDiagnostics, 'events'> & { events: ExportEvent[] } };

// These controls and target inspector attributes also exist in production.
// Do not use DEV-only canvas snapshot hooks in this suite.
async function setup(page: Page) {
  await openDefaultProject(page); await waitForProjectScene(page, model.id);
  await expect(page.getByText('机器人模型已加载 · 7/7', { exact: true })).toBeVisible();
  for (const zone of await page.locator('[data-object-kind="zone"]').all()) {
    await zone.click(); await page.getByRole('checkbox', { name: '显示干涉区域', exact: true }).uncheck();
  }
}
async function openPlanner(page: Page, pathId: string, targets?: Pose[]) {
  await (await openPathMenu(page, pathId)).getByRole('menuitem', { name: '路径规划', exact: true }).click();
  await expect(planner(page)).toBeVisible();
  if (targets) await planner(page).getByRole('textbox', { name: '目标点列表', exact: true }).fill(targets.map(pose => [...pose.position, ...pose.orientation].join(' ')).join('\n'));
  await planner(page).getByRole('spinbutton', { name: '最小安全间距', exact: true }).fill('0');
}
async function downloadReport(page: Page): Promise<ExportReport> {
  const downloading = page.waitForEvent('download');
  await record(page).getByRole('button', { name: '导出规划记录', exact: true }).click();
  const download = await downloading;
  expect(download.suggestedFilename()).toBe('planning-diagnostics.json');
  return JSON.parse(await readFile((await download.path())!, 'utf8')) as ExportReport;
}
const button = (page: Page, strategy: GrindingAutoStrategy) => planner(page).getByRole('button', {
  name: strategy === 'global' ? '一键自动规划并应用' : '方案2：逐段回溯并应用', exact: true,
});
function sameCandidate(a: ExportEvent['toCandidate'], b: ExportEvent['toCandidate']) {
  return a && b && a.targetIndex === b.targetIndex && a.candidateIndex === b.candidateIndex && a.rollDeg === b.rollDeg;
}

for (const strategy of ['global', 'backtracking'] as const) test(`${strategy} applies a full path and records both movement robtargets and each result`, async ({ page }) => {
  const errors = observeBrowser(page); await setup(page);
  const start = [...model.readyJoints] as JointAngles;
  if (strategy === 'backtracking') { start[5] = 180; await setJoint(page, 6, 180); }
  const point = await captureCurrent(page);
  const targets = strategy === 'backtracking'
    ? [180, 360, 420].map(angle => forwardKinematics(model, [0, 20, -30, 0, 40, angle]).pose)
    : [0, 1, 2].map(angle => forwardKinematics(model, [angle, 20, -30, 0, 40, 0]).pose);
  await openPlanner(page, point.pathId, targets);
  await expect(button(page, 'global')).toBeVisible(); await expect(button(page, 'backtracking')).toBeVisible();
  await button(page, strategy).click();
  await expect(planner(page)).toHaveCount(0, { timeout: 90_000 });
  await expect(pathPoints(page, point.pathId)).toHaveCount(3);
  for (const [index, item] of (await pathPoints(page, point.pathId).all()).entries()) {
    await item.click();
    const pose = JSON.parse((await page.locator('[data-target-point-id]').getAttribute('data-world-pose'))!) as Pose;
    expect(new Vector3(...pose.position).distanceTo(new Vector3(...targets[index].position))).toBeLessThan(.00001);
  }
  await openPlanner(page, point.pathId);
  await planner(page).getByText('上次规划过程（历史记录）', { exact: true }).click();
  await expect(record(page)).toContainText(strategy === 'backtracking' ? '方案2' : '方案1');
  await record(page).getByRole('button', { name: '逐步尝试日志', exact: true }).click();
  await expect(record(page).getByRole('heading', { name: '按执行顺序的选择、移动与回退', exact: true })).toBeVisible();
  const displayedFrom = record(page).locator('.planning-event-list pre[aria-label="起点 robtarget"]').first();
  const displayedTo = record(page).locator('.planning-event-list pre[aria-label="终点／所选候选 robtarget"]').first();
  await expect(displayedFrom).toBeVisible(); await expect(displayedTo).toBeVisible();
  expect(parseRobtarget((await displayedFrom.textContent())!).externalAxes).toEqual(Array(6).fill(9e9));
  const report = await downloadReport(page), events = report.diagnostics.events;
  expect(report.outcome.status).toBe('success'); expect(report.diagnostics.autoStrategy).toBe(strategy);
  expect(events.some(event => event.code === 'select_first' && event.toRobtarget)).toBe(true);
  const attempts = events.filter(event => event.code === 'connection_attempt');
  expect(attempts.length).toBeGreaterThanOrEqual(2);
  for (const attempt of attempts) {
    expect(attempt.fromCandidate).toBeDefined(); expect(attempt.toCandidate).toBeDefined();
    const from = parseRobtarget(attempt.fromRobtarget!), to = parseRobtarget(attempt.toRobtarget!);
    expect(from.configuration).toEqual(attempt.fromCandidate!.configuration);
    expect(to.configuration).toEqual(attempt.toCandidate!.configuration);
    expect(new Vector3(...from.pose.position).distanceTo(new Vector3(...targets[attempt.fromTargetIndex!].position))).toBeLessThan(.00001);
    expect(new Vector3(...to.pose.position).distanceTo(new Vector3(...targets[attempt.targetIndex!].position))).toBeLessThan(.00001);
    expect(events.slice(events.indexOf(attempt) + 1).some(event => event.stage === 'connection' && event.outcome !== 'info'
      && sameCandidate(event.fromCandidate, attempt.fromCandidate) && sameCandidate(event.toCandidate, attempt.toCandidate))).toBe(true);
  }
  if (strategy === 'backtracking') {
    expect(events.some(event => event.code === 'backtrack' && event.targetIndex === 1)).toBe(true);
    expect(events.some(event => event.stage === 'connection' && event.outcome === 'rejected' && event.targetIndex === 2)).toBe(true);
  }
  await expect(planner(page).getByRole('button', { name: '应用到路径', exact: true })).toBeDisabled();
  await record(page).getByRole('heading', { name: '按执行顺序的选择、移动与回退', exact: true }).scrollIntoViewIfNeeded();
  await page.screenshot({ path: `/tmp/emulation-planning-${strategy}-steps.png` });
  await displayedFrom.locator('..').locator('..').scrollIntoViewIfNeeded();
  await page.screenshot({ path: `/tmp/emulation-planning-${strategy}-robtargets.png` });
  await planner(page).getByRole('button', { name: '关闭路径规划', exact: true }).click();
  await selectRobotObject(page);
  for (const [index, joint] of start.entries()) expect(Number(await page.getByRole('spinbutton', { name: `机器人关节 J${index + 1}`, exact: true }).inputValue())).toBeCloseTo(joint, 5);
  expect(errors).toEqual([]);
});

test('scheme 2 streams real progress before completion and cancellation preserves targets and stops late logs', async ({ page }) => {
  const errors = observeBrowser(page); await setup(page);
  const point = await captureCurrent(page), originalPose = await page.locator('[data-target-point-id]').getAttribute('data-world-pose');
  const originalConfiguration = await page.getByLabel('目标 robconf', { exact: true }).textContent();
  const pose = JSON.parse(originalPose!) as Pose;
  const [w, x, y, z] = pose.orientation, rotation = new Quaternion(x, y, z, w), center = new Vector3(...pose.position);
  const vertices = [[-50, -50], [50, -50], [50, 50], [-50, 50]].map(([u, v]) => new Vector3(u, v, 0).applyQuaternion(rotation).add(center));
  const obj = vertices.map(v => 'v ' + v.toArray().map(n => n.toFixed(9)).join(' ')).join('\n') + '\nf 1 2 3\nf 1 3 4\n';
  await page.getByRole('button', { name: '导入模型', exact: true }).click();
  const importer = page.getByRole('dialog', { name: '导入模型', exact: true });
  await importer.getByLabel('模型文件', { exact: true }).setInputFiles({ name: 'progress-obstacle.obj', mimeType: 'text/plain', buffer: Buffer.from(obj) });
  await importer.getByRole('button', { name: '导入场景', exact: true }).click(); await expect(importer).toHaveCount(0);
  const targets: Pose[] = Array.from({ length: 256 }, (_, i) => ({ ...pose, position: [pose.position[0] + i % 2, pose.position[1], pose.position[2]] }));
  await openPlanner(page, point.pathId, targets);
  await planner(page).getByRole('checkbox', { name: '检查机器人包络', exact: true }).uncheck();
  await planner(page).getByRole('checkbox', { name: '工具与模型', exact: true }).check();
  await planner(page).getByRole('checkbox', { name: /^碰撞模型 progress-obstacle/ }).check();
  await button(page, 'backtracking').click();
  await expect(result(page)).toHaveAttribute('data-grinding-status', 'planning');
  await expect(record(page).getByRole('status')).toContainText('正在规划，日志持续更新');
  await expect(record(page).getByRole('table', { name: '逐点筛选统计', exact: true }).locator('tbody tr')).toHaveCount(256);
  await planner(page).getByRole('button', { name: '取消计算', exact: true }).click();
  await expect(result(page)).toContainText('已取消计算');
  await expect(record(page)).not.toContainText('正在规划，日志持续更新');
  const report = await downloadReport(page);
  expect(report.outcome).toMatchObject({ status: 'failure', code: 'cancelled' });
  expect(report.diagnostics.autoStrategy).toBe('backtracking'); expect(report.diagnostics.events.length).toBeGreaterThan(0);
  expect(report.diagnostics.targets.every(target => target.selected === undefined)).toBe(true);
  await expect(planner(page).getByRole('button', { name: '应用到路径', exact: true })).toBeDisabled();
  await planner(page).getByRole('spinbutton', { name: '最小安全间距', exact: true }).fill('1');
  await page.evaluate(() => new Promise<void>(resolve => requestAnimationFrame(() => requestAnimationFrame(() => resolve()))));
  await expect(record(page)).toHaveCount(0);
  await planner(page).getByRole('button', { name: '关闭路径规划', exact: true }).click();
  await expect(pathPoints(page, point.pathId)).toHaveCount(1); await pathPoints(page, point.pathId).click();
  expect(await page.locator('[data-target-point-id]').getAttribute('data-world-pose')).toBe(originalPose);
  expect(await page.getByLabel('目标 robconf', { exact: true }).textContent()).toBe(originalConfiguration);
  expect(errors).toEqual([]);
});
