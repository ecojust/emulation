import { useMemo, useState } from 'react';
import type { GrindingDiagnosticEvent, GrindingDiagnostics, GrindingResult } from '../robot/grinding-types';
import { savePlanningDiagnostics } from './planning-diagnostics-io';
import { diagnosticRobtarget, diagnosticsWithRobtargets } from './planning-robtarget';

const stages = { start: '起始姿态', ik: '逆解枚举', candidate: '候选筛选', connection: '连接验证', search: '组合搜索', result: '最终结果' };
const outcomes = { passed: '通过', rejected: '未通过', info: '记录' };
const tuple = (values: number[]) => '[' + values.map(v => Number(v.toFixed(4))).join(', ') + ']';
const pointLabel = (index: number) => `第 ${index + 1} 点`;
const PAGE_SIZE = 50;

export default function PlanningDiagnostics({ value, result, failedTarget, objectNames = {}, live = false }: {
  value: GrindingDiagnostics; result?: GrindingResult; failedTarget?: number; objectNames?: Record<string, string>; live?: boolean;
}) {
  const [target, setTarget] = useState(failedTarget ?? 0), [page, setPage] = useState(0), [onlyRejected, setOnlyRejected] = useState(false);
  const [logView, setLogView] = useState<'point' | 'steps'>(live ? 'steps' : 'point');
  const [followLatest, setFollowLatest] = useState(live);
  const selectedTarget = value.targets[target];
  const events = useMemo(() => value.events.filter(event => (logView === 'point' ? event.targetIndex === target
    : event.stage === 'connection' || event.stage === 'result' || event.stage === 'start' || event.stage === 'search')
    && (!onlyRejected || event.outcome === 'rejected')), [value, target, onlyRejected, logView]);
  const pages = Math.max(1, Math.ceil(events.length / PAGE_SIZE)), currentPage = live && followLatest ? pages - 1 : Math.min(page, pages - 1);
  const phases = useMemo(() => value.events.filter(event => (event.targetIndex === undefined || event.stage === 'search') && !event.fromCandidate && !event.toCandidate), [value]);
  const [exportError, setExportError] = useState('');
  const [saving, setSaving] = useState(false), [saveMessage, setSaveMessage] = useState('');
  async function download() {
    setSaving(true); setExportError(''); setSaveMessage('');
    try {
      const outcome = result?.status === 'failure' ? { status: result.status, code: result.code, message: result.message, failedTarget: result.failedTarget } : result ? { status: result.status } : undefined;
      const saved = await savePlanningDiagnostics(JSON.stringify({ outcome: outcome ?? { status: 'incomplete' }, diagnostics: diagnosticsWithRobtargets(value), objectNames }, null, 2));
      setSaveMessage(saved === 'saved' ? '规划记录已保存。' : saved === 'download-requested' ? '已请求浏览器下载规划记录。' : '已取消保存。');
    } catch (error) { setExportError(error instanceof Error ? error.message : '导出失败，请重试。'); }
    finally { setSaving(false); }
  }
  function details(event: GrindingDiagnosticEvent) {
    const pair = event.collision;
    return <>
      <div>{event.message}</div>
      {event.fromTargetIndex !== undefined && <div>{pointLabel(event.fromTargetIndex)} → {pointLabel(event.targetIndex!)}</div>}
      {event.rollDeg !== undefined && <div>局部 RZ {event.rollDeg}°{event.candidateIndex !== undefined ? ` · 候选 ${event.candidateIndex + 1}` : ''}</div>}
      {event.joints && <div>关节 ° {tuple(event.joints)}</div>}
      {event.configuration && <div>robconf {tuple(event.configuration)}</div>}
      {event.sampleT !== undefined && <div>连接检查所在采样区间终点 {(event.sampleT * 100).toFixed(2)}%</div>}
      {([['起点', event.fromCandidate], ['终点／所选候选', event.toCandidate]] as const).map(([label, candidate]) => candidate && <div className="planning-robtarget" key={label}>
        <b>{label}：{pointLabel(candidate.targetIndex)} · RZ {candidate.rollDeg}° · 候选 {candidate.candidateIndex + 1}</b>
        <div>关节 ° {tuple(candidate.joints)}</div>
        {value.basePose ? <pre aria-label={`${label} robtarget`}><code>{diagnosticRobtarget(candidate, value.basePose)}</code></pre> : <p>旧记录缺少基座变换，无法生成对应坐标下的 robtarget。</p>}
      </div>)}
      {pair && <div className="planning-pair">{pair.bodyKind === 'tool' ? '工具包络' : `机器人包络 #${pair.bodyIndex + 1}`} ↔ {pair.kind === 'zone' ? '禁入区' : '模型'}「{objectNames[pair.objectId] ?? pair.objectId}」<br/>
        {pair.reason === 'uncertain' ? '模型内外关系无法确定，未证明分离' : '包络相交、接触或包含'} · 检查扩张 {pair.paddingMm.toFixed(4)} mm<br/><small>对象 ID：{pair.objectId}</small></div>}
      <small>{event.code}</small>
    </>;
  }
  return <section className="planning-diagnostics" aria-label="规划过程">
    <div className="planning-diagnostics-heading"><strong>规划过程</strong><button type="button" disabled={saving} onClick={() => void download()}>{saving ? '正在保存…' : '导出规划记录'}</button></div>
    {live && <p role="status">正在规划，日志持续更新；已收到 {value.events.length} 条记录，完整路径尚未确认。</p>}
    <p>{value.mode === 'auto' ? value.autoStrategy === 'backtracking' ? '方案2：选择首点 → 逐个尝试下一点的无碰撞候选 → 连接成功后前进 → 后继全部失败时回退替换前一点；原姿态无完整路径才扩大 RZ 范围。' : '方案1：原姿态逐点枚举逆解 → 筛除不通过的候选 → 搜索完整连续组合并验证连接段 → 无完整路径才扩大 RZ 范围。' : '固定输入姿态，从当前机器人开始，沿每段运动采样求逆解并验证连续包络；此模式不枚举每点全部 robconf。'}</p>
    {value.mode === 'auto' && <p>日志 robtarget 为本次机器人基座坐标下的工具 TCP，外轴未定义为 9E9。它记录候选位姿，完整路径验证结果见最终状态。</p>}
    <p>安全间距 {value.clearanceMm} mm · 逆解调用 {value.ikCalls} 次 · 区间检查 {value.checkedIntervals} 次</p>
    <p>端点面板检查机器人实际网格与禁入区；这里还按选择检查模型、工具及连续运动的保守包络。包络相交不等于实际网格已碰撞；“内部无法确定”也不表示已确认接触。</p>
    {value.droppedEvents > 0 && <p role="status">记录达到明细上限，省略 {value.droppedEvents} 条事件；各点统计仍完整。未显示的明细不代表未检查。</p>}
    {exportError && <p role="alert">{exportError}</p>}
    {saveMessage && <p role="status">{saveMessage}</p>}
    <details className="planning-phases"><summary>搜索阶段与最终原因（{phases.length} 条）</summary>{phases.length > 100 && <p>这里只展开最近 100 条阶段摘要；全部记录可在逐步日志中分页查看或导出。</p>}<ol start={Math.max(1, phases.length - 99)}>{phases.slice(-100).map((event, index) => <li key={index}><b>{stages[event.stage]} · {outcomes[event.outcome]}</b>{details(event)}</li>)}</ol></details>
    <div className="planning-table-scroll"><table aria-label="逐点筛选统计"><thead><tr><th>目标点</th><th>世界坐标 mm</th><th>{value.mode === 'auto' ? '尝试姿态' : '连接尝试'}</th>{value.mode === 'auto' && <><th>逆解数</th><th>通过</th><th>淘汰</th></>}<th>最终选择</th></tr></thead><tbody>
      {value.targets.map(point => <tr key={point.targetIndex} aria-selected={point.targetIndex === target}><td><button type="button" onClick={() => { setTarget(point.targetIndex); setLogView('point'); setPage(0); }}>{pointLabel(point.targetIndex)}</button></td><td>{tuple(point.position)}</td><td>{point.attempts}</td>{value.mode === 'auto' && <><td>{point.ikSolutions}</td><td>{point.accepted}</td><td>{point.rejected}</td></>}<td>{point.selected ? `RZ ${point.selected.rollDeg}°` : point.attempts ? '未选定' : '未执行'}</td></tr>)}
    </tbody></table></div>
    {selectedTarget && <>
      <div className="planning-log-switch" role="group" aria-label="规划日志视图"><button type="button" aria-pressed={logView === 'steps'} onClick={() => { setLogView('steps'); setPage(0); }}>逐步尝试日志</button><button type="button" aria-pressed={logView === 'point'} onClick={() => { setLogView('point'); setPage(0); }}>逐点筛选</button></div>
      <h3>{logView === 'steps' ? '按执行顺序的选择、移动与回退' : `${pointLabel(target)}的筛选明细`}</h3>
      {selectedTarget.selected && <p>最终关节 ° {tuple(selectedTarget.selected.joints)}{selectedTarget.selected.configuration && ` · robconf ${tuple(selectedTarget.selected.configuration)}`}</p>}
      <label><input type="checkbox" checked={onlyRejected} onChange={event => { setOnlyRejected(event.target.checked); setPage(0); }}/>只看未通过</label>
      {live && <label className="planning-follow"><input type="checkbox" checked={followLatest} onChange={event => { setFollowLatest(event.target.checked); setPage(currentPage); }}/>跟随最新日志</label>}
      <p>按实际执行顺序显示；候选“通过”仅表示该次筛选通过，最终是否选用见上表。碰撞事件记录首个阻挡配对。</p>
      <ol className="planning-event-list" start={currentPage * PAGE_SIZE + 1}>{events.slice(currentPage * PAGE_SIZE, (currentPage + 1) * PAGE_SIZE).map((event, index) => <li key={currentPage * PAGE_SIZE + index} data-diagnostic-outcome={event.outcome}><b>{stages[event.stage]} · {outcomes[event.outcome]}</b>{details(event)}</li>)}</ol>
      {!events.length && <p>没有符合筛选条件的明细；尚未执行或被省略的记录不会标为通过。</p>}
      <nav aria-label="规划明细分页"><button type="button" disabled={currentPage === 0} onClick={() => { setFollowLatest(false); setPage(currentPage - 1); }}>上一页</button><span>第 {currentPage + 1} / {pages} 页 · {events.length} 条</span><button type="button" disabled={currentPage + 1 >= pages} onClick={() => { setFollowLatest(false); setPage(currentPage + 1); }}>下一页</button></nav>
    </>}
  </section>;
}
