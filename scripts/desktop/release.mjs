import { createHash } from 'node:crypto';
import { execFileSync } from 'node:child_process';
import { appendFileSync, copyFileSync, lstatSync, mkdirSync, readFileSync, readdirSync, writeFileSync } from 'node:fs';
import { basename, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const installedValidation = 'Installed or DMG-copied native executable passed --smoke-test and real WebView --ui-smoke-test on the target architecture.';
export const platforms = [
  { artifact: 'macOS-arm64', job: 'macOS Apple Silicon', target: 'aarch64-apple-darwin', suffix: '.dmg', required: true },
  { artifact: 'Windows-x64', job: 'Windows x64', target: 'x86_64-pc-windows-msvc', suffix: '-setup.exe', required: true },
  { artifact: 'macOS-x64', job: 'macOS Intel', target: 'x86_64-apple-darwin', suffix: '.dmg', required: false },
];
const sha256 = bytes => createHash('sha256').update(bytes).digest('hex');
function requireCondition(condition, message) { if (!condition) throw new Error(message); }

export function assertRun(run, workflow, sha, repository, successful) {
  requireCondition(run.path === `.github/workflows/${workflow}`, `Expected ${workflow} workflow.`);
  requireCondition(run.head_sha === sha && run.head_branch === 'master', 'Run must verify the exact requested master commit. PR merge builds are not release inputs.');
  requireCondition(run.head_repository?.full_name === repository, 'Run must originate in this repository.');
  requireCondition(['push', 'workflow_dispatch'].includes(run.event), 'Unsupported run event.');
  if (successful) requireCondition(run.status === 'completed' && run.conclusion === 'success', 'Required checks have not completed successfully.');
  else requireCondition(run.status === 'in_progress' && !run.conclusion || run.status === 'completed' && ['success', 'failure'].includes(run.conclusion), 'Desktop workflow was queued, cancelled, or otherwise unavailable.');
}

export function selectPlatforms(jobs) {
  return platforms.filter(platform => {
    const matches = jobs.filter(job => job.name === platform.job);
    requireCondition(matches.length === 1, `Expected one current ${platform.job} job.`);
    const passed = matches[0].status === 'completed' && matches[0].conclusion === 'success';
    requireCondition(passed || !platform.required, `${platform.job} must pass its complete installed-client checks.`);
    return passed;
  });
}

function filesBelow(directory) {
  const result = [];
  for (const name of readdirSync(directory)) {
    const path = join(directory, name), stat = lstatSync(path);
    requireCondition(!stat.isSymbolicLink(), 'Artifact must not contain symbolic links.');
    if (stat.isDirectory()) result.push(...filesBelow(path));
    else { requireCondition(stat.isFile(), 'Artifact contains a non-regular file.'); result.push(path); }
  }
  return result;
}

export function validateArtifact(directory, platform, version, sha) {
  const files = filesBelow(directory);
  const manifests = files.filter(path => basename(path) === 'artifact-manifest.json');
  requireCondition(files.length === 2 && manifests.length === 1, `Expected exactly one installer and manifest for ${platform.artifact}.`);
  requireCondition(lstatSync(manifests[0]).size < 128 * 1024, 'Manifest is too large.');
  const manifest = JSON.parse(readFileSync(manifests[0], 'utf8'));
  requireCondition(manifest.application === 'Emulation' && manifest.version === version && manifest.target === platform.target && manifest.sourceCommit === sha, 'Manifest source/version/platform does not match the release.');
  requireCondition(manifest.validation === installedValidation, 'Manifest does not attest the complete installed-client check.');
  const signing = platform.suffix === '.dmg' ? 'ad-hoc integrity signature; not Apple notarized' : 'unsigned';
  requireCondition(manifest.signing === signing, 'Unexpected signing description.');
  requireCondition(Array.isArray(manifest.files) && manifest.files.length === 1, 'Manifest must list exactly one installer.');
  const entry = manifest.files[0];
  requireCondition(typeof entry.name === 'string' && /^[A-Za-z0-9][A-Za-z0-9_. -]*$/.test(entry.name) && entry.name.endsWith(platform.suffix), 'Invalid installer filename.');
  requireCondition(Number.isSafeInteger(entry.bytes) && entry.bytes > 0 && entry.bytes <= 300 * 1024 * 1024 && /^[a-f0-9]{64}$/.test(entry.sha256), 'Invalid installer checksum metadata.');
  const installer = files.find(path => path !== manifests[0]);
  requireCondition(basename(installer) === entry.name && lstatSync(installer).size === entry.bytes, 'Installer filename or length differs from its manifest.');
  requireCondition(sha256(readFileSync(installer)) === entry.sha256, 'Installer SHA-256 differs from its manifest.');
  return { installer, manifestPath: manifests[0], manifest };
}

function gh(args, input) {
  try { return execFileSync('gh', args, { input, encoding: 'utf8', maxBuffer: 8 * 1024 * 1024, stdio: ['pipe', 'pipe', 'pipe'] }); }
  catch (error) {
    // Do not print redirect URLs, credentials, or arbitrary CLI response bodies.
    const missing = String(error.stderr).includes('(HTTP 404)');
    throw Object.assign(new Error(`GitHub command failed (${missing ? 'not found' : `exit ${error.status ?? 'unknown'}`}).`), { missing });
  }
}
function api(path, payload) { return JSON.parse(gh(['api', path, ...(payload ? ['--method', 'POST', '--input', '-'] : [])], payload ? JSON.stringify(payload) : undefined)); }
function optionalApi(path) { try { return api(path); } catch (error) { if (error.missing) return null; throw error; } }
function pages(path, key) {
  // One encoded JSON object per line works with both older and current gh CLI.
  const output = gh(['api', path, '--paginate', '--jq', `${key ? `.${key}` : '.'}[] | tojson`]).trim();
  return output ? output.split('\n').map(line => JSON.parse(line)) : [];
}
function releaseForTag(repository, tag) {
  // The published-release-by-tag endpoint does not reliably expose drafts.
  const matches = pages(`repos/${repository}/releases?per_page=100`).filter(item => item.tag_name === tag);
  requireCondition(matches.length <= 1, 'Multiple releases use the requested tag.');
  return matches[0] ?? null;
}
function tagCommit(repository, tag) {
  const ref = optionalApi(`repos/${repository}/git/ref/tags/${tag}`);
  if (!ref) return null;
  let object = ref.object;
  for (let depth = 0; depth < 8 && object.type === 'tag'; depth++) object = api(`repos/${repository}/git/tags/${object.sha}`).object;
  requireCondition(object.type === 'commit', 'Release tag must resolve to a commit.');
  return object.sha;
}

function validateRelease() {
  const repository = process.env.GH_REPO, sha = process.env.RELEASE_SOURCE_SHA;
  const desktopId = process.env.RELEASE_DESKTOP_RUN_ID, checkId = process.env.RELEASE_CHECK_RUN_ID;
  requireCondition(/^[A-Za-z0-9_.-]+\/[A-Za-z0-9_.-]+$/.test(repository ?? ''), 'Invalid repository.');
  requireCondition(/^[a-f0-9]{40}$/.test(sha ?? ''), 'Expected a full source commit SHA.');
  requireCondition(/^\d+$/.test(desktopId ?? '') && /^\d+$/.test(checkId ?? ''), 'Invalid workflow run IDs.');
  const checkout = execFileSync('git', ['rev-parse', 'HEAD'], { encoding: 'utf8' }).trim();
  requireCondition(checkout === sha, 'Checked-out source differs from the requested commit.');
  const version = JSON.parse(readFileSync('package.json', 'utf8')).version;
  requireCondition(/^\d+\.\d+\.\d+$/.test(version), 'Only stable three-part application versions can be released here.');
  requireCondition(JSON.parse(readFileSync('src-tauri/tauri.conf.json', 'utf8')).version === version, 'Desktop and package versions differ.');
  const ancestry = api(`repos/${repository}/compare/${sha}...master`);
  requireCondition(['identical', 'ahead'].includes(ancestry.status) && ancestry.merge_base_commit?.sha === sha, 'Release source must be on master history.');
  const desktop = api(`repos/${repository}/actions/runs/${desktopId}`), check = api(`repos/${repository}/actions/runs/${checkId}`);
  assertRun(desktop, 'desktop.yml', sha, repository, false);
  assertRun(check, 'check.yml', sha, repository, true);
  const selected = selectPlatforms(pages(`repos/${repository}/actions/runs/${desktopId}/jobs?filter=latest&per_page=100`, 'jobs'));
  const artifacts = pages(`repos/${repository}/actions/runs/${desktopId}/artifacts?per_page=100`, 'artifacts');
  for (const platform of selected) {
    const matches = artifacts.filter(item => item.name === `emulation-${version}-${platform.artifact}`);
    requireCondition(matches.length === 1 && !matches[0].expired, `Missing current verified artifact for ${platform.artifact}.`);
  }
  return { repository, sha, desktopId, checkId, version, tag: `v${version}`, selected };
}

function publishRelease(context) {
  const { repository, sha, desktopId, checkId, version, tag, selected } = context;
  // Verify every archive before creating or modifying any release or tag.
  const verified = selected.map(platform => ({ platform, ...validateArtifact(resolve('release-input', platform.artifact), platform, version, sha) }));
  const directory = resolve('release-assets');
  mkdirSync(directory, { recursive: true });
  requireCondition(readdirSync(directory).length === 0, 'Release staging directory must be empty.');
  const staged = [];
  for (const item of verified) {
    for (const [source, name] of [[item.installer, item.manifest.files[0].name], [item.manifestPath, `Emulation_${version}_${item.platform.artifact}.manifest.json`]]) {
      requireCondition(!staged.some(path => basename(path) === name), 'Duplicate release asset name.');
      const destination = join(directory, name); copyFileSync(source, destination); staged.push(destination);
    }
  }
  const sums = join(directory, 'SHA256SUMS.txt');
  writeFileSync(sums, staged.map(path => `${sha256(readFileSync(path))}  ${basename(path)}`).sort().join('\n') + '\n'); staged.push(sums);
  const intelVerified = selected.some(platform => platform.artifact === 'macOS-x64');
  const notes = [
    '新增“方案2：逐段回溯并应用”，与原有自动规划并列：选择首点后逐个尝试下一点的无碰撞候选，连接通过才继续；后一层候选全部失败时退回并替换前一点，重新验证前段后继续。方案1保留完整组合搜索。两种方案均先尝试原姿态，无完整路径时才逐步扩大局部RZ范围。',
    '',
    '两种方案新增实时规划过程：逐点列出逆解、候选保留／淘汰及原因；记录首点选择、每次连接两端完整robtarget、成功／失败原因、缓存复用和回退。robtarget为本次机器人基座坐标下的工具TCP，附带robconf与外轴占位。碰撞记录明确目标点、禁入区／模型及机器人／工具包络，区分包络相交和模型内部无法确定。',
    '',
    '规划日志支持逐点／逐步查看、分页、只看失败、跟随最新及JSON导出；桌面使用本机保存对话框。成功应用后可重新打开规划窗口查看本次会话历史，取消后保留已收到的记录。明细最多20000条，超出明确统计省略数，连接尝试与结果成对保留，逐点统计不截断。',
    '',
    '修复旧端点碰撞原因掩盖当前连接失败的诊断问题；修复长路径日志反复复制导致界面和取消操作阻塞。进度按增量传输，共享不可变历史记录，结束前核对并补齐终态日志；失败、取消、超时或场景改变均不应用部分路径，过时进度不会覆盖新场景。',
    '',
    '兼容与边界：',
    '- 自动调整仍仅支持ABB；保留点的位置、顺序和工具Z方向，保持实际关节及cfX连续，允许正常象限变化。完整路径通过后才整体应用。',
    '- 两种自动方案从选定首点验证Path内部连接，当前位置到首点的接近运动在运行时单独验证。',
    '- 沿用所选模型真实三角面与机器人／工具连续保守包络，以及全部启用禁入区检查。包络相交不等于实际网格碰撞；模型内外无法确定也不表示已确认接触。',
    '- 有界离散搜索不保证穷举全部可行路径；工具接触加工面、自碰撞及实际控制器执行仍不属于本次认证范围。',
    '- 既有项目、手动取点、四角UV、模块与.epkg导入／导出兼容保留；规划历史只在当前会话保存，需长期保留请导出JSON。',
    '',
    '安装包及校验：',
    '- macOS Apple Silicon 与 Windows x64 均已完成实际安装、原生引擎和 WebView／3D 检查。',
    intelVerified ? '- macOS Intel 也已完成相同的完整安装检查，本次附带 x64 DMG。' : '- macOS Intel 在本次发布准备阶段尚无完整验收通过的产物，因此未附带该平台安装包；后续状态见原生构建记录，仍需完成可用 WebGL2 环境中的图形检查。',
    '- macOS 包采用 ad-hoc 完整性签名，未做 Apple Developer ID 公证；Windows 安装包未进行商业代码签名。',
    '- 每个平台附带源提交和文件摘要 manifest；SHA256SUMS.txt 可校验安装包。',
    '',
    `Source commit: \`${sha}\``,
    `[完整测试](https://github.com/${repository}/actions/runs/${checkId}) · [原生构建及安装验证](https://github.com/${repository}/actions/runs/${desktopId})`,
  ].join('\n');
  const notesPath = resolve('release-notes.md'); writeFileSync(notesPath, notes + '\n');
  const prior = releaseForTag(repository, tag);
  requireCondition(!prior || prior.draft && !prior.prerelease && prior.target_commitish === sha, 'Refusing to replace a published release, prerelease draft, or draft for another source.');
  const existingTag = tagCommit(repository, tag);
  requireCondition(!existingTag || existingTag === sha, 'Release tag already identifies another commit.');
  if (!existingTag) api(`repos/${repository}/git/refs`, { ref: `refs/tags/${tag}`, sha });
  if (!prior) gh(['release', 'create', tag, '--repo', repository, '--verify-tag', '--draft', '--target', sha, '--title', `Emulation ${tag}`, '--notes-file', notesPath]);
  else gh(['release', 'edit', tag, '--repo', repository, '--draft', '--notes-file', notesPath]);
  gh(['release', 'upload', tag, ...staged, '--repo', repository, '--clobber']);
  const draft = releaseForTag(repository, tag);
  requireCondition(draft.draft === true, 'Release must remain a draft until asset verification completes.');
  requireCondition(draft.assets.length === staged.length, 'Draft contains unexpected assets; leaving it unpublished.');
  for (const path of staged) {
    const bytes = readFileSync(path), entry = draft.assets.find(item => item.name === basename(path));
    requireCondition(entry?.state === 'uploaded' && entry.size === bytes.length, 'Uploaded release asset is incomplete.');
    if (entry.digest) requireCondition(entry.digest === `sha256:${sha256(bytes)}`, 'Uploaded release asset digest differs.');
    else {
      let remote;
      try { remote = execFileSync('gh', ['api', `repos/${repository}/releases/assets/${entry.id}`, '-H', 'Accept: application/octet-stream'], { maxBuffer: 320 * 1024 * 1024, stdio: ['ignore', 'pipe', 'pipe'] }); }
      catch { throw new Error('Could not verify uploaded release bytes; leaving the draft unpublished.'); }
      requireCondition(sha256(remote) === sha256(bytes), 'Uploaded release asset bytes differ.');
    }
  }
  // A rerun/cancellation during download or upload must not be reported as verified.
  const finalState = validateRelease();
  requireCondition(selected.every(platform => finalState.selected.some(item => item.target === platform.target)), 'Platform validation changed during publication; leaving the draft unpublished.');
  requireCondition(tagCommit(repository, tag) === sha, 'Release tag changed during publication; leaving the draft unpublished.');
  gh(['release', 'edit', tag, '--repo', repository, '--draft=false', '--latest', '--notes-file', notesPath]);
  const published = api(`repos/${repository}/releases/tags/${tag}`);
  requireCondition(!published.draft && !published.prerelease && published.tag_name === tag, 'Release publication was not confirmed.');
  console.log(`Published ${published.html_url} from ${sha}.`);
  if (process.env.GITHUB_STEP_SUMMARY) appendFileSync(process.env.GITHUB_STEP_SUMMARY, `Published [${tag}](${published.html_url}) from \`${sha}\`.\n\nVerified platforms: ${selected.map(platform => platform.artifact).join(', ')}.\n`);
}

if (process.argv[1] && resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  try {
    requireCondition(['validate', 'publish'].includes(process.argv[2]), 'Use validate or publish.');
    const context = validateRelease();
    if (process.argv[2] === 'validate') {
      if (process.env.GITHUB_OUTPUT) appendFileSync(process.env.GITHUB_OUTPUT, `version=${context.version}\nintel_verified=${context.selected.some(platform => platform.artifact === 'macOS-x64')}\n`);
      console.log(`Verified ${context.sha}, ${context.tag}, and ${context.selected.map(platform => platform.artifact).join(', ')}.`);
    } else publishRelease(context);
  } catch (error) { console.error(error.message); process.exitCode = 1; }
}
