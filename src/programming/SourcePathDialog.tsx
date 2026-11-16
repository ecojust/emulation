import { useEffect, useLayoutEffect, useRef, useState } from 'react';
import type { Pose } from '../robot/types';
import Icon from '../ui/Icon';
import type { SourceTargetExtraction, SourceTransform } from './target-extraction-types';
import './source-path-dialog.css';

export interface TransformOption { readonly id: string; readonly name: string; readonly pose: Pose }
export interface SourcePathCreateInput {
  readonly name: string;
  readonly referenceOverrides: Readonly<Record<string, Pose>>;
  readonly toolOverrides: Readonly<Record<string, Pose>>;
  readonly allowJointMapping: boolean;
}
export interface SourcePathDialogProps {
  readonly fileName: string;
  readonly defaultName: string;
  readonly extraction: SourceTargetExtraction;
  readonly contextKey: string;
  readonly referenceOptions: readonly TransformOption[];
  readonly toolOptions: readonly TransformOption[];
  readonly onCreate: (input: SourcePathCreateInput, signal: AbortSignal, onProgress: (done: number, total: number) => void) => Promise<void>;
  readonly onClose: () => void;
}

function unresolved(extraction: SourceTargetExtraction, kind: 'reference' | 'tool'): SourceTransform[] {
  return [...new Map(extraction.targets.filter(target => target[kind].pose === null).map(target => [target[kind].name, target[kind]])).values()];
}
const numberText = (value: number) => String(Number(value.toFixed(5)));
function transformText(transform: SourceTransform): string {
  return transform.pose ? `${transform.name} · XYZ ${transform.pose.position.map(numberText).join(', ')} mm · Q ${transform.pose.orientation.map(numberText).join(', ')}` : `${transform.name} · 待映射`;
}

export default function SourcePathDialog(props: SourcePathDialogProps) {
  const dialog = useRef<HTMLDialogElement>(null), operation = useRef<AbortController | null>(null);
  const alive = useRef(true), context = useRef(props.contextKey), initialContext = useRef(props.contextKey);
  context.current = props.contextKey;
  const [name, setName] = useState(props.defaultName);
  const [references, setReferences] = useState<Record<string, string>>({});
  const [tools, setTools] = useState<Record<string, string>>({});
  const [allowJointMapping, setAllowJointMapping] = useState(false);
  const [busy, setBusy] = useState(false), [stale, setStale] = useState(false), [error, setError] = useState('');
  const [progress, setProgress] = useState<{ done: number; total: number } | null>(null);
  const missingReferences = unresolved(props.extraction, 'reference'), missingTools = unresolved(props.extraction, 'tool');
  const mapped = missingReferences.every(item => props.referenceOptions.some(option => option.id === references[item.name]))
    && missingTools.every(item => props.toolOptions.some(option => option.id === tools[item.name]));
  const nameLength = [...name.trim()].length;
  const disabled = busy || stale || props.contextKey !== initialContext.current || nameLength < 1 || nameLength > 80 || !mapped
    || props.extraction.requiresJointMapping && !allowJointMapping || !props.extraction.targets.length;

  useLayoutEffect(() => {
    alive.current = true;
    const previous = document.activeElement as HTMLElement | null, element = dialog.current;
    element?.showModal();
    element?.querySelector<HTMLInputElement>('[aria-label="新 Path 名称"]')?.focus({ preventScroll: true });
    return () => {
      alive.current = false; operation.current?.abort(); operation.current = null;
      element?.close();
      if (previous?.isConnected) previous.focus({ preventScroll: true });
    };
  }, []);
  useEffect(() => {
    if (props.contextKey === initialContext.current) return;
    operation.current?.abort(); operation.current = null;
    setBusy(false); setProgress(null); setStale(true);
    setError('源码、机器人或场景已改变，请关闭弹窗并重新提取目标点。');
  }, [props.contextKey]);

  function close() { operation.current?.abort(); operation.current = null; props.onClose(); }
  function overrides(items: readonly SourceTransform[], selected: Readonly<Record<string, string>>, options: readonly TransformOption[]): Record<string, Pose> {
    const result: Record<string, Pose> = Object.create(null);
    for (const item of items) {
      const option = options.find(value => value.id === selected[item.name]);
      if (!option) throw new Error(`请为 ${item.name} 选择明确的场景映射。`);
      result[item.name] = { position: [...option.pose.position], orientation: [...option.pose.orientation] };
    }
    return result;
  }
  async function create() {
    if (disabled || operation.current) return;
    const controller = new AbortController(), startedContext = props.contextKey;
    operation.current = controller; setBusy(true); setError(''); setProgress({ done: 0, total: props.extraction.targets.length });
    try {
      const input: SourcePathCreateInput = { name: name.trim(), referenceOverrides: overrides(missingReferences, references, props.referenceOptions),
        toolOverrides: overrides(missingTools, tools, props.toolOptions), allowJointMapping };
      await props.onCreate(input, controller.signal, (done, total) => {
        if (alive.current && operation.current === controller && !controller.signal.aborted && context.current === startedContext) setProgress({ done, total });
      });
      if (!alive.current || operation.current !== controller || controller.signal.aborted || context.current !== startedContext) return;
      operation.current = null; setBusy(false); props.onClose();
    } catch (cause) {
      if (!alive.current || operation.current !== controller || controller.signal.aborted || context.current !== startedContext) return;
      operation.current = null; setBusy(false); setProgress(null);
      setError(cause instanceof Error ? cause.message : 'Path 创建失败，请检查目标点和坐标映射。');
    }
  }
  return <dialog ref={dialog} className="source-path-dialog" aria-label="从源码生成 Path" aria-modal="true"
    onCancel={event => { event.preventDefault(); close(); }}>
    <form onSubmit={event => { event.preventDefault(); void create(); }}>
      <header><div><Icon name="path" size={19}/><h2>从源码生成 Path</h2></div><button type="button" className="source-path-close" aria-label="关闭目标点提取" onClick={close}><Icon name="close" size={18}/></button></header>
      <div className="source-path-body">
        <p className="source-path-summary"><strong>{props.fileName}</strong> · {props.extraction.brand} · {props.extraction.targets.length} 个目标点</p>
        <label className="source-path-field">Path 名称<input aria-label="新 Path 名称" maxLength={160} value={name} disabled={busy || stale} onChange={event => { setName(event.target.value); setError(''); }}/></label>
        <p className="source-path-help">按选区顺序生成独立路径，保留重复目标。创建前检查点位与关节解；路径运行时另行检查各段运动。</p>
        {props.extraction.notices.length > 0 && <div className="source-path-notices">{props.extraction.notices.map((notice, index) => <p key={index}><Icon name="info" size={14}/><span>{notice}</span></p>)}</div>}
        {(missingReferences.length > 0 || missingTools.length > 0) && <section className="source-path-mappings" aria-label="源坐标与工具映射">
          <h3>源坐标与工具映射</h3><p>源码没有提供以下变换的完整数据，请选择对应的场景坐标或工具。</p>
          {missingReferences.map(item => <label className="source-path-field" key={'reference-' + item.name}>参考坐标系 · {item.name}<select aria-label={'参考坐标系 ' + item.name} disabled={busy || stale} value={references[item.name] ?? ''} onChange={event => { setReferences(value => ({ ...value, [item.name]: event.target.value })); setError(''); }}>
            <option value="">请选择场景映射</option>{props.referenceOptions.map(option => <option key={option.id} value={option.id}>{option.name}</option>)}
          </select></label>)}
          {missingTools.map(item => <label className="source-path-field" key={'tool-' + item.name}>源工具 · {item.name}<select aria-label={'源工具 ' + item.name} disabled={busy || stale} value={tools[item.name] ?? ''} onChange={event => { setTools(value => ({ ...value, [item.name]: event.target.value })); setError(''); }}>
            <option value="">请选择场景映射</option>{props.toolOptions.map(option => <option key={option.id} value={option.id}>{option.name}</option>)}
          </select></label>)}
        </section>}
        <p className="source-path-help">源工具需与当前场景使用的 TCP 工具一致。此操作不会切换或修改场景工具。</p>
        {props.extraction.requiresJointMapping && <label className="source-path-joint-mapping"><input type="checkbox" disabled={busy || stale} checked={allowJointMapping} onChange={event => { setAllowJointMapping(event.target.checked); setError(''); }}/><span>按当前仿真模型的轴角约定解释源程序关节值</span></label>}
        <div className="source-path-targets" tabIndex={0} role="region" aria-label="提取的目标点">
          <table><thead><tr><th>顺序</th><th>目标点</th><th>目标数据</th><th>参考坐标系</th><th>工具</th></tr></thead><tbody>{props.extraction.targets.map((target, index) => <tr key={index}>
            <td>{index + 1}</td><th scope="row">{target.name}</th><td>{target.pose ? <><span>XYZ {target.pose.position.map(numberText).join(', ')} mm</span><span>Q {target.pose.orientation.map(numberText).join(', ')}</span></> : <span>J1…J6 {target.joints?.map(numberText).join(', ')}°</span>}{target.configuration && <span>robconf [{target.configuration.join(', ')}]</span>}</td>
            <td>{transformText(target.reference)}</td><td>{transformText(target.tool)}</td>
          </tr>)}</tbody></table>
        </div>
        {busy && <p className="source-path-progress" role="status" aria-label="目标点创建进度">正在检查目标点 {progress?.done ?? 0} / {progress?.total ?? props.extraction.targets.length}…</p>}
        {error && <p className="source-path-error" role="alert">{error}</p>}
      </div>
      <footer><button type="button" onClick={close}>取消</button><button type="submit" className="source-path-submit" disabled={disabled}><Icon name="path" size={14}/>生成 Path</button></footer>
    </form>
  </dialog>;
}
