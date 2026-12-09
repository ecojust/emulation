import { useEffect, useRef, useState } from 'react';
import Icon from '../ui/Icon';
import { normalizeQuaternion } from '../robot/kinematics';
import type { Pose, Quaternion, Vec3 } from '../robot/types';
import type { GrindingAutoStrategy, GrindingDiagnostics, GrindingInput, GrindingResult, GrindingSuccess } from '../robot/grinding-types';
import type { PathCollisionSelection } from './path-collision';
import './path-planning.css';
import PlanningDiagnostics from './PlanningDiagnostics';

export type PathPlanningInput = GrindingInput & { collision: PathCollisionSelection };
export type PlanningReport = { result: GrindingResult; objectNames: Record<string, string> };

export function parseGrindingTargets(text: string, autoAdjust = false): Pose[] {
  const rows = text.split(/\r?\n/).map(line => line.trim()).filter(line => line && !line.startsWith('#'));
  if (rows.length < (autoAdjust ? 1 : 2) || rows.length > (autoAdjust ? 256 : 64)) throw new Error(autoAdjust ? '请输入 1 至 256 个目标点，每行包含位置和姿态。' : '请输入 2 至 64 个目标点，每行包含位置和姿态。');
  return rows.map((line, index) => {
    const tokens = line.split(/[\s,，;；]+/);
    const values = tokens.map(token => token === '' ? NaN : Number(token));
    if (values.length !== 7 || !values.every(Number.isFinite) || values.slice(0, 3).some(value => Math.abs(value) > 1e6)) {
      throw new Error(`第 ${index + 1} 行需要 7 个有限数值：X Y Z qw qx qy qz；坐标须在 ±1000000 mm 内。`);
    }
    const raw = values.slice(3) as Quaternion;
    if (Math.hypot(...raw) < 1e-10) throw new Error(`第 ${index + 1} 行的四元数不能全为零。`);
    return { position: values.slice(0, 3) as Vec3, orientation: normalizeQuaternion(raw) };
  });
}
export function formatGrindingTargets(targets: readonly Pose[]): string {
  return targets.map(pose => [...pose.position, ...pose.orientation].join(' ')).join('\n');
}
export interface PathPlanningDialogProps {
  pathName: string;
  modelName: string;
  initialTargets: Pose[];
  contextKey: string;
  surfaceOptions: readonly { id: string; name: string }[];
  zoneOptions?: readonly { id: string; name: string }[];
  previousReport?: PlanningReport;
  onReport?: (report: PlanningReport) => void;
  initialCollision?: PathCollisionSelection;
  targetsReadOnly?: boolean;
  autoAdjustSupported?: boolean;
  onPlan: (input: PathPlanningInput, signal: AbortSignal, onProgress?: (diagnostics: GrindingDiagnostics) => void) => Promise<GrindingResult>;
  onPreview: (result: GrindingSuccess | null) => void;
  onApply: (result: GrindingSuccess, input: PathPlanningInput) => void;
  onClose: () => void;
}
export default function PathPlanningDialog({ pathName, modelName, initialTargets, contextKey, surfaceOptions, zoneOptions = [], previousReport, onReport, initialCollision, targetsReadOnly = false, autoAdjustSupported = true, onPlan, onPreview, onApply, onClose }: PathPlanningDialogProps) {
  const dialog = useRef<HTMLDialogElement>(null), active = useRef<AbortController | null>(null);
  const callbacks = useRef({ onPreview, onClose }); callbacks.current = { onPreview, onClose };
  const mounted = useRef(true), context = useRef(contextKey), previousContext = useRef(contextKey); context.current = contextKey;
  const [targets, setTargets] = useState(() => formatGrindingTargets(initialTargets));
  const [collision, setCollision] = useState<PathCollisionSelection>(() => initialCollision ?? { robot: true, surfaceIds: [] });
  const [speed, setSpeed] = useState('50'), [clearance, setClearance] = useState('5');
  const [busy, setBusy] = useState(false), [message, setMessage] = useState('');
  const [result, setResult] = useState<{ value: GrindingSuccess; input: PathPlanningInput; context: string } | null>(null);
  const [failed, setFailed] = useState(false), [previewMode, setPreviewMode] = useState(false);
  const [report, setReport] = useState<PlanningReport | null>(null);
  const [progress, setProgress] = useState<GrindingDiagnostics | null>(null);
  const progressRef = useRef<GrindingDiagnostics | null>(null);
  const [historicalReport] = useState(previousReport);
  function invalidate() {
    setReport(null); setProgress(null); progressRef.current = null;
    active.current?.abort(); active.current = null; setBusy(false); setResult(null); setFailed(false); setMessage('');
    callbacks.current.onPreview(null);
  }
  function close() { invalidate(); onClose(); }
  function changeTargets(text: string) {
    invalidate(); setTargets(text);
  }
  useEffect(() => {
    mounted.current = true;
    return () => { mounted.current = false; active.current?.abort(); active.current = null; callbacks.current.onPreview(null); };
  }, []);
  useEffect(() => {
    const panel = dialog.current;
    if (!panel) return;
    // Native modal dialogs make the scene inert. Preview intentionally leaves
    // the top layer so the original canvas can receive orbit and wheel events.
    if (panel.open) panel.close();
    if (previewMode) panel.show(); else panel.showModal();
    const focusTarget = previewMode
      ? panel.querySelector<HTMLButtonElement>('[data-return-to-edit]')
      : panel.querySelector<HTMLTextAreaElement>('[aria-label="目标点列表"]');
    focusTarget?.focus({ preventScroll: true });
  }, [previewMode]);
  useEffect(() => {
    setReport(null); setProgress(null); progressRef.current = null;
    active.current?.abort(); active.current = null; setBusy(false); setResult(null); setFailed(false);
    callbacks.current.onPreview(null);
    if (previousContext.current !== contextKey) setMessage('场景或路径已改变，请重新生成路径。');
    previousContext.current = contextKey;
  }, [contextKey]);
  const savedCollisionKey = JSON.stringify(initialCollision);
  useEffect(() => {
    invalidate();
    setCollision(initialCollision ?? { robot: true, surfaceIds: [] });
  }, [savedCollisionKey]);
  function cancelPlanning() {
    const partial = progressRef.current;
    invalidate(); setMessage('已取消计算，原路径保持不变。');
    if (partial) {
      const diagnostics = { ...partial, targets: partial.targets.map(({ selected: _selected, ...point }) => point) };
      const record: PlanningReport = { result: { status: 'failure', code: 'cancelled', message: '已取消计算；以下为取消前收到的日志，未完成路径验证。', diagnostics }, objectNames: Object.fromEntries([...surfaceOptions, ...zoneOptions].map(object => [object.id, object.name])) };
      setReport(record); onReport?.(record);
    }
  }
  async function generate(autoAdjust = false, autoStrategy: GrindingAutoStrategy = 'global') {
    invalidate();
    let operation: AbortController | null = null;
    try {
      const poses = parseGrindingTargets(targets, autoAdjust);
      const speedMmPerSecond = speed.trim() ? Number(speed) : NaN, clearanceMm = clearance.trim() ? Number(clearance) : NaN;
      if (!Number.isFinite(speedMmPerSecond) || speedMmPerSecond < 1 || speedMmPerSecond > 2000) throw new Error('打磨速度须在 1 至 2000 mm/s 内。');
      if (!Number.isFinite(clearanceMm) || clearanceMm < 0 || clearanceMm > 1000) throw new Error('最小安全间距须在 0 至 1000 mm 内。');
      const input: PathPlanningInput = { targets: poses, speedMmPerSecond, clearanceMm, autoAdjust, ...(autoAdjust ? { autoStrategy } : {}), collision };
      const controller = new AbortController(), startedContext = context.current;
      operation = controller; active.current = controller; setBusy(true); setMessage(autoAdjust ? autoStrategy === 'backtracking' ? '方案2：正在逐段尝试候选，后继无解时回退替换前一点；日志持续更新…' : '方案1：正在筛选候选并搜索完整连续组合；日志持续更新…' : '正在检查可达性、关节连续性和整条路径的碰撞…');
      const planned = await onPlan(input, controller.signal, diagnostics => {
        if (mounted.current && active.current === controller && !controller.signal.aborted && context.current === startedContext) { progressRef.current = diagnostics; setProgress(diagnostics); }
      });
      if (!mounted.current || active.current !== controller || controller.signal.aborted || context.current !== startedContext) return;
      active.current = null; operation = null; setBusy(false); setProgress(null); progressRef.current = null;
      const record = { result: planned, objectNames: Object.fromEntries([...surfaceOptions, ...zoneOptions].map(object => [object.id, object.name])) };
      setReport(record); onReport?.(record);
      if (planned.status !== 'success') { setFailed(true); setMessage(planned.message); return; }
      if (autoAdjust) { onApply(planned, input); close(); return; }
      setResult({ value: planned, input, context: startedContext });
      setMessage(`已生成 ${planned.waypoints.length} 个路径点，长度 ${planned.lengthMm.toFixed(1)} mm。`);
      onPreview(planned);
    } catch (error) {
      if (!mounted.current || (operation && active.current !== operation) || (error instanceof DOMException && error.name === 'AbortError')) return;
      active.current = null; setBusy(false); setFailed(true);
      const failureMessage = error instanceof Error ? error.message : '路径规划失败。';
      setMessage(failureMessage);
      const partial = progressRef.current;
      if (partial) {
        const diagnostics = { ...partial, targets: partial.targets.map(({ selected: _selected, ...point }) => point) };
        const record: PlanningReport = { result: { status: 'failure', code: 'interrupted', message: failureMessage, diagnostics }, objectNames: Object.fromEntries([...surfaceOptions, ...zoneOptions].map(object => [object.id, object.name])) };
        setReport(record); onReport?.(record);
      }
      setProgress(null); progressRef.current = null;
    }
  }
  const validResult = result?.context === contextKey ? result : null;
  const feedback = message && <section className={'planning-result' + (failed ? ' planning-error' : '')} role="status" aria-label="路径规划结果" data-grinding-status={busy ? 'planning' : failed ? 'failure' : validResult ? 'success' : 'idle'} data-grinding-points={validResult?.value.waypoints.length ?? 0}><p>{message}</p>{validResult && <><p>已通过所选碰撞元素及禁入区间距检查 · 预计 {validResult.value.durationSeconds.toFixed(2)} s</p>{validResult.value.warnings.map((warning, index) => <p key={index}>{warning}</p>)}</>}</section>;
  return <dialog ref={dialog} className={'path-planning-dialog' + (previewMode ? ' is-preview' : '')}
    aria-label="打磨路径规划" aria-modal={!previewMode} data-planning-mode={previewMode ? 'preview' : 'edit'}
    onCancel={event => { event.preventDefault(); close(); }}
    onKeyDown={event => { if (previewMode && event.key === 'Escape') { event.preventDefault(); close(); } }}>

    <header><div><h2>打磨路径规划</h2><p>{pathName} · {modelName}</p></div><button type="button" aria-label="关闭路径规划" onClick={close}><Icon name="close"/></button></header>
    <div className="path-planning-body">
      {previewMode ? <>
        <p>拖动画布旋转视角，滚轮缩放。预览只显示计算结果，原机器人姿态和路径保持不变。</p>
        {feedback}
        {!validResult && <p>场景已改变，请返回编辑后重新生成。</p>}
      </> : <>
      <p>生成路径保留指定姿态。方案1搜索完整连续组合；方案2从首点开始逐段尝试，通过后前进，后继候选全部失败时回退替换前一点。两种自动方案都先尝试原姿态，无完整路径时再扩大局部 RZ 范围。</p>
      <label className="field-label">目标点列表 <small>世界坐标 mm · 四元数 [w, x, y, z]</small><textarea aria-label="目标点列表" spellCheck={false} readOnly={targetsReadOnly} value={targets} onChange={event => changeTargets(event.target.value)} placeholder={'X Y Z qw qx qy qz\n每行一个目标点，至少两行'}/></label>
      <p className="field-hint">每行：X Y Z qw qx qy qz，支持空格或逗号分隔。每个目标点的位置与姿态都是规划约束；不同目标点可以使用不同姿态。</p>
      <p className="field-hint">规划会结合当前机器人、工具和禁入区，选择衔接连续的逆解；ABB 同时记录对应 robconf。无法找到连续且安全的路径时，保留原路径并报告原因。</p>
      <fieldset><legend>碰撞检测元素</legend>
        <label><input type="checkbox" aria-label="检查机器人包络" checked={collision.robot} onChange={event => { invalidate(); setCollision({ ...collision, robot: event.target.checked }); }}/>机器人与所选模型</label>
        <label style={{ display: 'block' }}><input type="checkbox" aria-label="工具与模型" checked={collision.tool === true} onChange={event => { invalidate(); setCollision({ ...collision, tool: event.target.checked }); }}/>工具与模型（可选，接触加工面也会判为碰撞）</label>
        {surfaceOptions.map(surface => <label key={surface.id} style={{ display: 'block' }}><input type="checkbox" aria-label={`碰撞模型 ${surface.name}`} checked={collision.surfaceIds.includes(surface.id)} onChange={event => { invalidate(); setCollision({ ...collision, surfaceIds: event.target.checked ? [...collision.surfaceIds, surface.id] : collision.surfaceIds.filter(id => id !== surface.id) }); }}/>{surface.name}</label>)}
        {collision.surfaceIds.filter(id => !surfaceOptions.some(surface => surface.id === id)).map(id => <label key={id} style={{ display: 'block' }}><input type="checkbox" checked onChange={() => { invalidate(); setCollision({ ...collision, surfaceIds: collision.surfaceIds.filter(value => value !== id) }); }}/>模型已删除（取消勾选后重新规划）</label>)}
        <p className="field-hint">与 Path 属性共用碰撞对象设置，成功应用后保存。按勾选机器人／工具的保守包络与所选模型三角面检查整段运动；禁入区始终检查完整机器人和工具。不包含机器人自碰撞。默认不检查工具与模型，便于保留加工接触；启用后接触也会判为碰撞。</p>
      </fieldset>
      <p className="field-hint">ABB 一键自动规划先从首点开始，逐点检查各个逆解的碰撞，再组合并验证点间运动；原姿态无法连成完整路径时，才按 15° 逐步扩大局部 RZ 旋转范围并重新筛选。保留位置与 Z 方向，保持实际关节及 cfX 连续（允许正常象限变化）。从选定首点开始检查；当前机器人到首点的接近运动在运行时另行验证。失败或取消不修改原路径。</p>
      <div className="planning-options"><label>打磨速度 <small>mm/s</small><input type="number" min="1" max="2000" aria-label="打磨速度" value={speed} onChange={event => { invalidate(); setSpeed(event.target.value); }}/></label><label>最小安全间距 <small>mm</small><input type="number" min="0" max="1000" step="any" aria-label="最小安全间距" value={clearance} onChange={event => { invalidate(); setClearance(event.target.value); }}/></label></div>
      <p className="field-hint">按所选机器人／工具与模型检查整段运动，并保留完整禁入区检查；包络重叠而无法证明间距时拒绝生成。路径中的绕行点为转移段。场景几何检查不代表控制器或实机验收。</p>
      {feedback}
      {progress && !report && <PlanningDiagnostics key="live" value={progress} live={busy} objectNames={Object.fromEntries([...surfaceOptions, ...zoneOptions].map(object => [object.id, object.name]))}/>}
      {report?.result.diagnostics && <PlanningDiagnostics value={report.result.diagnostics} result={report.result} failedTarget={report.result.status === 'failure' ? report.result.failedTarget : undefined} objectNames={report.objectNames}/>}
      {!report && !progress && historicalReport?.result.diagnostics && <details><summary>上次规划过程（历史记录）</summary><p>这是上次计算的快照，不代表当前场景已通过验证。重新计算后以新结果为准。</p><PlanningDiagnostics value={historicalReport.result.diagnostics} result={historicalReport.result} failedTarget={historicalReport.result.status === 'failure' ? historicalReport.result.failedTarget : undefined} objectNames={historicalReport.objectNames}/></details>}
      </>}
    </div>
    <footer>{!previewMode && <><button type="button" disabled={busy || !autoAdjustSupported} title={autoAdjustSupported ? '方案1：完整组合搜索' : '自动 robconf 调整目前仅支持 ABB'} onClick={() => void generate(true)}><Icon name="route" size={15}/>一键自动规划并应用</button><button type="button" disabled={busy || !autoAdjustSupported} title={autoAdjustSupported ? '方案2：逐段尝试，失败后回退替换前一点' : '自动 robconf 调整目前仅支持 ABB'} onClick={() => void generate(true, 'backtracking')}><Icon name="route" size={15}/>方案2：逐段回溯并应用</button></>}<div>{previewMode ? <button type="button" data-return-to-edit onClick={() => setPreviewMode(false)}>返回编辑</button> : busy ? <button key="cancel-planning" type="button" onClick={cancelPlanning}>取消计算</button> : <button key="generate-planning" type="button" onClick={() => void generate(false)}><Icon name="route" size={15}/>生成路径</button>}</div>{!previewMode && <button type="button" disabled={!validResult || busy} onClick={() => { if (validResult) { onPreview(validResult.value); setPreviewMode(true); } }}>预览路径</button>}<button type="button" disabled={!validResult || busy} onClick={() => { if (validResult) { try { onApply(validResult.value, validResult.input); close(); } catch (error) { invalidate(); setFailed(true); setMessage(error instanceof Error ? error.message : '应用路径失败。'); } } }}>应用到路径</button></footer>
  </dialog>;
}
