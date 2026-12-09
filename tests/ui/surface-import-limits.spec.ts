import { expect, test } from '@playwright/test';
import { writeFile } from 'node:fs/promises';
import { bodyCanvas, observeBrowser, openWorkspace } from './workspace-helpers';
import { waitForProjectScene } from './project-helpers';

test('imports a model above 20 MiB and 100,000 triangles and preserves every triangle after reopening', async ({ page }, testInfo) => {
  test.setTimeout(120_000);
  const errors = observeBrowser(page);
  const divisions = 224, triangleCount = divisions * divisions * 2, lines: string[] = [];
  for (let y = 0; y <= divisions; y++) for (let x = 0; x <= divisions; x++) lines.push(`v ${x} ${y} 0`);
  for (let y = 0; y < divisions; y++) for (let x = 0; x < divisions; x++) {
    const a = y * (divisions + 1) + x + 1, b = a + 1, c = a + divisions + 1, d = c + 1;
    lines.push(`f ${a} ${b} ${d}`, `f ${a} ${d} ${c}`);
  }
  // A comment enlarges the actual selected file without adding artificial
  // overlapping faces or changing the rendered grid's geometry.
  const bytes = Buffer.from(lines.join('\n') + '\n#' + ' '.repeat(20 * 1024 * 1024));
  expect(bytes.byteLength).toBeGreaterThan(20 * 1024 * 1024);
  expect(triangleCount).toBeGreaterThan(100_000);
  const path = testInfo.outputPath('dense-grid.obj');
  await writeFile(path, bytes);
  await openWorkspace(page);
  const projectId = (await page.locator('[data-project-id]').getAttribute('data-project-id'))!;
  await page.getByRole('button', { name: '导入模型', exact: true }).click();
  const dialog = page.getByRole('dialog', { name: '导入模型', exact: true });
  await dialog.getByLabel('模型文件', { exact: true }).setInputFiles(path);
  await expect(dialog.getByRole('alert')).toHaveCount(0);
  await expect(dialog.getByRole('button', { name: '导入场景', exact: true })).toBeEnabled();
  await dialog.getByRole('button', { name: '导入场景', exact: true }).click();
  await expect(dialog).toHaveCount(0, { timeout: 60_000 });
  const surfaces = page.locator('[data-object-kind="surface"]');
  await expect(surfaces).toHaveCount(1);
  const surfaceId = (await surfaces.getAttribute('data-object-id'))!;
  const renderedCount = async () => {
    const values = JSON.parse((await bodyCanvas(page).getAttribute('data-scene-surfaces'))!);
    return values.find((value: { id: string }) => value.id === surfaceId)?.triangles;
  };
  await expect.poll(renderedCount, { timeout: 30_000 }).toBe(triangleCount);
  await page.getByRole('button', { name: '返回主页', exact: true }).click();
  await expect(page.getByRole('main', { name: '项目管理', exact: true })).toBeVisible({ timeout: 30_000 });
  await page.reload();
  await page.locator(`[data-project-card="${projectId}"] .project-card-open`).click();
  await waitForProjectScene(page, 'irb1100-4-0.58');
  await expect(surfaces).toHaveCount(1);
  await expect.poll(renderedCount, { timeout: 30_000 }).toBe(triangleCount);
  expect(errors).toEqual([]);
});
