import { expect, test, type Page } from '@playwright/test';
import { PerspectiveCamera, Quaternion, Vector3 } from 'three';
import type { SimulationProject } from '../../src/projects/schema';
import { forwardKinematics, quaternionDistanceDeg } from '../../src/robot/kinematics';
import { getRobotModel } from '../../src/robot/model';
import type { JointAngles, Pose, Vec3 } from '../../src/robot/types';
import { evaluateSurfaceAnchor, validateSceneSurface } from '../../src/surface/validation';
import type { SurfaceAnchor } from '../../src/surface/types';
import { baseFlangeToWorldTcp, identityPose, pathPointToWorld } from '../../src/workspace/frame-graph';
import type { ProgramPath } from '../../src/workspace/program';
import { validateSurfacePath } from '../../src/workspace/surface-path';
import { prepareCatalogFixtures, readCatalog } from './catalog-fixtures';
import { generateSource, openCode, readSource } from './programming-helpers';
import { enterProject, waitForProjectScene } from './project-helpers';
import { bodyCanvas, bodyJoints, captureCurrent, observeBrowser, openPathMenu, openScene, openWorkspace, selectPoint, selectRobotObject, setJoint, type CapturedPoint } from './workspace-helpers';

test.setTimeout(150_000);
test.use({ actionTimeout: 15_000 });
// Pointer and geometry assertions read development-only render diagnostics.
test.skip(process.env.EMULATION_UI_PREVIEW === '1', 'Renderer diagnostics require the development build.');
const MODEL = 'irb1100-4-0.58';
const inspector = (page: Page) => page.locator('.target-inspector');
const rotationStatus = (page: Page) => page.getByRole('status', { name: '目标旋转状态', exact: true });
type ScreenPoint = { x: number; y: number };
type Axes = { pathId: string; visible: boolean; points: { id: string; segmentsMm: [Vec3, Vec3][] }[] }[];
async function attribute<T>(page: Page, name: string): Promise<T> { return JSON.parse((await bodyCanvas(page).getAttribute(name))!); }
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
  await openWorkspace(page); await selectRobotObject(page);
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
async function ring(page: Page): Promise<{ handle: ScreenPoint; center: ScreenPoint }> {
  const canvas = bodyCanvas(page);
  await expect(canvas).toHaveAttribute('data-gizmo-target', 'target');
  await expect(canvas).toHaveAttribute('data-jog-mode', 'rotate');
  await expect(canvas).toHaveAttribute('data-jog-space', 'local');
  await expect.poll(async () => Object.keys(await attribute<Record<string, ScreenPoint>>(page, 'data-target-rotation-handles'))).toEqual(['Z']);
  const handle = (await attribute<Record<string, ScreenPoint>>(page, 'data-target-rotation-handles')).Z;
  const camera = new PerspectiveCamera(Number(await canvas.getAttribute('data-camera-fov')), Number(await canvas.getAttribute('data-camera-aspect')), .001, 1000);
  camera.up.fromArray(await attribute<Vec3>(page, 'data-camera-up')); camera.position.fromArray(await attribute<Vec3>(page, 'data-camera-position'));
  camera.lookAt(new Vector3(...await attribute<Vec3>(page, 'data-camera-target'))); camera.updateMatrixWorld();
  const pose = await attribute<Pose>(page, 'data-target-rotation-pose');
  const projected = new Vector3(...pose.position).multiplyScalar(.001).project(camera), box = (await canvas.boundingBox())!;
  return { handle, center: { x: box.x + (projected.x + 1) * box.width / 2, y: box.y + (1 - projected.y) * box.height / 2 } };
}
async function beginRingDrag(page: Page) {
  const { handle, center } = await ring(page), x = handle.x - center.x, y = handle.y - center.y, angle = .12;
  await page.mouse.move(handle.x, handle.y); await page.mouse.down();
  await expect(bodyCanvas(page)).toHaveAttribute('data-target-rotation-dragging', 'true');
  await expect(bodyCanvas(page)).toHaveAttribute('data-target-rotation-axis', 'Z');
  await page.mouse.move(center.x + x * Math.cos(angle) - y * Math.sin(angle), center.y + x * Math.sin(angle) + y * Math.cos(angle), { steps: 8 });
}
async function settleRing(page: Page) {
  await expect(bodyCanvas(page)).toHaveAttribute('data-target-rotation-dragging', 'false');
  await expect(bodyCanvas(page)).toHaveAttribute('data-orbit-enabled', 'true');
  await expect(page.getByRole('button', { name: '取消目标旋转', exact: true })).toHaveCount(0, { timeout: 30_000 });
}
async function expectAxes(page: Page, id: string, pose: Pose) {
  const [w, x, y, z] = pose.orientation, q = new Quaternion(x, y, z, w);
  // Wait for the renderer's real vertices to catch up with the edited snapshot.
  await expect.poll(async () => {
    const point = (await attribute<Axes>(page, 'data-path-target-axes')).flatMap(path => path.points).find(point => point.id === id);
    if (!point || point.segmentsMm.length !== 3) return Infinity;
    return Math.max(...point.segmentsMm.map((segment, axis) => {
      const actual = new Vector3(...segment[1]).sub(new Vector3(...segment[0]));
      if (actual.length() <= 1) return Infinity;
      const basis = new Vector3(axis === 0 ? 1 : 0, axis === 1 ? 1 : 0, axis === 2 ? 1 : 0).applyQuaternion(q);
      return Math.max(vectorError(segment[0], pose.position), actual.normalize().distanceTo(basis));
    }));
  }).toBeLessThan(.0001);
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

// A real mouse drag plus explicit numeric rotation, with a nonidentity Path parent.
test('Path points render local axes and local-Z editing updates only the selected target, export and persisted pose', async ({ page }) => {
  const errors = observeBrowser(page), first = await readyPoint(page);
  const projectId = (await page.locator('[data-project-id]').getAttribute('data-project-id'))!;
  await setJoint(page, 1, 20); const second = await captureCurrent(page, first.pathId);
  const oldSource = await generateSource(page, first.pathId); await openScene(page);
  const body = await bodyJoints(page);
  await page.getByRole('button', { name: '添加参考坐标系', exact: true }).click();
  const frame = page.locator('[data-object-kind="frame"]').last();
  for (const [axis, value] of [['X', 120], ['Y', -80], ['Z', 30]] as const) await page.getByRole('spinbutton', { name: `参考坐标系位置 ${axis}`, exact: true }).fill(String(value));
  for (const [axis, value] of [['Rz', 35], ['Ry', 20], ['Rx', -15]] as const) await page.getByRole('spinbutton', { name: `参考坐标系姿态 ${axis}`, exact: true }).fill(String(value));
  await page.getByRole('button', { name: '应用参考坐标系位姿', exact: true }).click();
  const path = page.locator(`[data-object-kind="path"][data-object-id="${first.pathId}"]`);
  await path.dragTo(frame);
  await expect(path).toHaveAttribute('data-parent-kind', 'frame');
  await expect(path).toHaveAttribute('data-parent-id', (await frame.getAttribute('data-object-id'))!);
  // Attaching preserves the Path world pose, so change the parent afterwards
  // to ensure rotation is tested under an actually nonidentity Path frame.
  await frame.click();
  await page.getByRole('spinbutton', { name: '参考坐标系姿态 Rz', exact: true }).fill('40');
  await page.getByRole('button', { name: '应用参考坐标系位姿', exact: true }).click();
  await selectPoint(page, second); const secondPose = await targetPose(page);
  await selectPoint(page, first); const before = await targetPose(page), beforeLocal = await targetPose(page, true);
  expect(vectorError(before.position, beforeLocal.position)).toBeGreaterThan(1);
  expect(quaternionDistanceDeg(before.orientation, beforeLocal.orientation)).toBeGreaterThan(1);
  await expectAxes(page, first.id, before); await expectAxes(page, second.id, secondPose);
  const originalText = await page.getByRole('textbox', { name: '目标 robtarget', exact: true }).inputValue();
  const camera = await attribute<Vec3>(page, 'data-camera-position');
  await beginRingDrag(page);
  // A held ring previews the target; saved data is still the old target until release.
  expectPose(await targetPose(page), before);
  await page.mouse.up(); await settleRing(page);
  await expect.poll(async () => quaternionDistanceDeg((await targetPose(page)).orientation, before.orientation)).toBeGreaterThan(.2);
  const dragged = await targetPose(page);
  expect(vectorError(dragged.position, before.position)).toBeLessThan(1e-6);
  expect(normal(dragged).distanceTo(normal(before))).toBeLessThan(1e-8);
  expect(await bodyJoints(page)).toEqual(body);
  expect(vectorError(await attribute<Vec3>(page, 'data-camera-position'), camera)).toBeLessThan(1e-8);
  await expect(page.getByRole('textbox', { name: '目标 robtarget', exact: true })).not.toHaveValue(originalText);
  await rotateBy(page, 90);
  const after = await targetPose(page), local = await targetPose(page, true);
  expectPose(after, rolled(dragged, 90)); await expectAxes(page, first.id, after);
  await selectPoint(page, second); expectPose(await targetPose(page), secondPose);
  await openCode(page); expect(await readSource(page)).toBe(oldSource);
  const nextSource = await generateSource(page, first.pathId);
  const literal = new RegExp(`CONST robtarget ${first.name} := (.+);`).exec(nextSource);
  expect(literal).not.toBeNull();
  const [position, orientation] = JSON.parse(literal![1]) as [Vec3, Pose['orientation']];
  expectPose({ position, orientation }, local, .001);
  await (await openPathMenu(page, first.pathId)).getByRole('menuitem', { name: '导出 Joint Target', exact: true }).click();
  const dialog = page.getByRole('dialog', { name: '导出 Joint Target', exact: true });
  await expect(dialog).toBeVisible({ timeout: 30_000 });
  const jointText = await dialog.getByRole('textbox', { name: 'Joint Target 文本', exact: true }).inputValue();
  const jointLiteral = new RegExp(`CONST jointtarget J_${first.name} := (.+);`).exec(jointText);
  expect(jointLiteral).not.toBeNull();
  const joints = (JSON.parse(jointLiteral![1]) as [JointAngles, number[]])[0];
  expectPose(forwardKinematics(getRobotModel(MODEL), joints).pose, after, .002);
  await dialog.getByRole('button', { name: '关闭', exact: true }).click();
  await returnHome(page);
  const stored = await readProject(page, projectId), saved = stored.scene.models[MODEL], point = saved.program.points.find(p => p.id === first.id)!;
  expectPose(point.pose, local); expectPose(pathPointToWorld(saved.graph, first.pathId, point.pose), after);
  expect(saved.joints).toEqual(body);
  expect(stored.sources[MODEL].files.some(file => file.text === oldSource)).toBe(true);
  expect(stored.sources[MODEL].files.some(file => file.text === nextSource)).toBe(true);
  await page.locator(`[data-project-card="${projectId}"] .project-card-open`).click(); await waitForProjectScene(page, MODEL);
  await selectPoint(page, first); expectPose(await targetPose(page), after);
  await page.screenshot({ path: '/tmp/emulation-target-local-z.png' });
  expect(errors).toEqual([]);
});

test('cancelling a held target ring restores the point and orbit without overwriting it', async ({ page }) => {
  const errors = observeBrowser(page), point = await readyPoint(page), original = await targetPose(page), body = await bodyJoints(page);
  await beginRingDrag(page); await page.keyboard.press('Escape'); await settleRing(page); await page.mouse.up();
  expectPose(await targetPose(page), original); expect(await bodyJoints(page)).toEqual(body);
  await beginRingDrag(page);
  await page.getByRole('button', { name: '程序', exact: true }).focus(); await page.keyboard.press('Enter');
  await settleRing(page); await page.mouse.up(); await selectPoint(page, point);
  expectPose(await targetPose(page), original); expect(await bodyJoints(page)).toEqual(body);
  await expectAxes(page, point.id, original); expect(errors).toEqual([]);
});

test('an unreachable current tool rejects target rotation and leaves saved target data intact', async ({ page }) => {
  const errors = observeBrowser(page), point = await readyPoint(page), before = await targetPose(page), text = await page.getByRole('textbox', { name: '目标 robtarget', exact: true }).inputValue();
  await page.getByRole('button', { name: '添加工具', exact: true }).click();
  const tool = page.locator('[data-object-kind="tool"]').last();
  await tool.dragTo(page.getByRole('button', { name: '选择末端法兰', exact: true })); await tool.click();
  await page.getByRole('button', { name: '对齐法兰', exact: true }).click();
  await page.getByRole('spinbutton', { name: '工具 TCP 偏置位置 X', exact: true }).fill('5000');
  await page.getByRole('button', { name: '应用工具 TCP 偏置位姿', exact: true }).click();
  const body = await bodyJoints(page); await selectPoint(page, point); await rotateBy(page, 10);
  await expect(rotationStatus(page)).toContainText(/无|未|失败|不可达/);
  expectPose(await targetPose(page), before); expect(await bodyJoints(page)).toEqual(body);
  await expect(page.getByRole('textbox', { name: '目标 robtarget', exact: true })).toHaveValue(text);
  expect(errors).toEqual([]);
});

test('a downloadable robot supports local-Z target editing without ABB configuration fields', async ({ page }) => {
  const errors = observeBrowser(page), catalog = await readCatalog();
  const fixtures = await prepareCatalogFixtures({ ...catalog, models: catalog.models.filter(model => model.id === 'yaskawa-gp7') });
  await page.route(url => fixtures.has(url.href), route => route.fulfill({ status: 200, contentType: 'application/octet-stream', headers: { 'access-control-allow-origin': '*' }, body: fixtures.get(route.request().url())! }));
  await page.goto('/'); await enterProject(page, 'Generic target roll', 'yaskawa-gp7'); await waitForProjectScene(page, 'yaskawa-gp7');
  await selectRobotObject(page); await page.getByRole('button', { name: '示例起始姿态', exact: true }).click();
  if (await page.locator('html').getAttribute('data-theme') !== 'dark') await page.getByRole('button', { name: '切换主题', exact: true }).click();
  const point = await captureCurrent(page), before = await targetPose(page), body = await bodyJoints(page);
  const oldJoints = await page.getByLabel('目标关节', { exact: true }).textContent();
  await ring(page); await rotateBy(page, 15);
  expectPose(await targetPose(page), rolled(before, 15)); await expectAxes(page, point.id, await targetPose(page));
  expect(await bodyJoints(page)).toEqual(body);
  await expect(page.getByLabel('目标关节', { exact: true })).not.toHaveText(oldJoints!);
  await expect(page.getByLabel('目标 robconf', { exact: true })).toHaveCount(0);
  await expect(page.getByRole('textbox', { name: '目标 Yaskawa 位置数据', exact: true })).toHaveValue(/C\d+/);
  expect(errors).toEqual([]);
});

// Load a valid persisted surface target derived from the captured robot pose.
// Surface generation has separate acceptance tests; this fixture isolates the
// distinct surface-point ID/ProgramPoint ID and dual-pose update contract.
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
test('a surface target roll keeps its surface anchor and synchronizes saved UV and executable poses', async ({ page }) => {
  const errors = observeBrowser(page), captured = await readyPoint(page), projectId = (await page.locator('[data-project-id]').getAttribute('data-project-id'))!;
  await returnHome(page); const fixture = addSavedUvTarget(await readProject(page, projectId), captured.id); await seedProject(page, fixture.updated);
  await page.locator(`[data-project-card="${projectId}"] .project-card-open`).click(); await waitForProjectScene(page, MODEL);
  const point = page.locator('[data-object-kind="surface-point"][data-object-id="roll-uv-point"]');
  const path = page.locator('[data-object-kind="path"][data-object-id="roll-uv"]');
  await path.click(); await point.click();
  const before = await targetPose(page); await ring(page); await rotateBy(page, 20);
  expectPose(await targetPose(page), rolled(before, 20)); await expectAxes(page, 'roll-uv-point', await targetPose(page));
  await returnHome(page); const persisted = await readProject(page, projectId), saved = persisted.scene.models[MODEL];
  const uv = saved.program.paths.find(item => item.id === 'roll-uv')!, surfacePoint = uv.surface!.points[0], solved = saved.program.points.find(item => item.id === uv.pointIds[0])!;
  expect(surfacePoint.pick).toEqual(fixture.uv.surface!.points[0].pick);
  expect(surfacePoint.pose).toEqual(solved.pose); expectPose(solved.pose, rolled(before, 20));
  expect(uv.surface!.resolvedRevision).toBe(uv.surface!.revision);
  expect(uv.pointIds).toEqual(fixture.uv.pointIds); expect(solved.motionRole).toBe('process');
  expectPose(baseFlangeToWorldTcp(saved.graph, forwardKinematics(getRobotModel(MODEL), solved.joints).pose), solved.pose, .01);
  expect(persisted.scene.surfaces).toEqual(fixture.updated.scene.surfaces);
  expect(saved.program.paths.find(item => item.id === 'roll-region')).toEqual(fixture.updated.scene.models[MODEL].program.paths.find(item => item.id === 'roll-region'));
  expect(errors).toEqual([]);
});
