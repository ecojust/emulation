import { useId, useLayoutEffect, useRef, useState } from 'react';
import { copyRapid } from '../robot/client';
import Icon from '../ui/Icon';
import type { JointTargetExport } from './joint-targets';
import './joint-targets.css';

export interface JointTargetsDialogProps {
  pathName: string;
  modelName: string;
  result: JointTargetExport;
  onClose: () => void;
}

export default function JointTargetsDialog({ pathName, modelName, result, onClose }: JointTargetsDialogProps) {
  const dialog = useRef<HTMLDialogElement>(null), text = useRef<HTMLTextAreaElement>(null);
  const current = useRef(result.text), operation = useRef(0);
  current.current = result.text;
  const noticeId = useId();
  const [copying, setCopying] = useState(false), [feedback, setFeedback] = useState(''), [failed, setFailed] = useState(false);
  useLayoutEffect(() => {
    const previous = document.activeElement as HTMLElement | null, panel = dialog.current;
    panel?.showModal();
    text.current?.focus({ preventScroll: true });
    return () => {
      operation.current++;
      panel?.close();
      if (previous?.isConnected) previous.focus({ preventScroll: true });
    };
  }, []);
  useLayoutEffect(() => { operation.current++; setCopying(false); setFeedback(''); setFailed(false); }, [result]);
  function selectText() { text.current?.focus({ preventScroll: true }); text.current?.select(); }
  async function copy() {
    const id = ++operation.current, snapshot = result.text;
    setCopying(true); setFeedback(''); setFailed(false);
    try {
      await copyRapid(snapshot);
      if (operation.current !== id || current.current !== snapshot) return;
      setFeedback('Joint Target 已复制。');
    } catch (error) {
      if (operation.current !== id || current.current !== snapshot) return;
      setFailed(true);
      setFeedback((error instanceof Error ? error.message : typeof error === 'string' ? error : '无法写入剪贴板。') + ' 可点击“全选文本”后手动复制。');
    } finally { if (operation.current === id) setCopying(false); }
  }
  return <dialog ref={dialog} className="joint-targets-dialog" aria-label="导出 Joint Target" aria-describedby={noticeId}
    onCancel={event => { event.preventDefault(); onClose(); }}>
    <header><div><h2><Icon name="joint" size={19}/>导出 Joint Target</h2><p>{pathName} · {modelName} · {result.points.length} 个点</p></div><button type="button" aria-label="关闭 Joint Target" onClick={onClose}><Icon name="close" size={16}/></button></header>
    <div className="joint-targets-body">
      <p id={noticeId} className="joint-targets-notice">{result.notice}</p>
      <div className="joint-targets-table-scroll"><table aria-label="关节角列表"><caption>路径顺序 · J1–J6（度）</caption><thead><tr><th scope="col">目标点</th>{[1, 2, 3, 4, 5, 6].map(axis => <th scope="col" key={axis}>J{axis}</th>)}</tr></thead><tbody>{result.points.map(point => <tr key={point.pointName}><th scope="row">{point.pointName}</th>{point.joints.map((angle, index) => <td key={index}>{Number(angle.toFixed(6))}</td>)}</tr>)}</tbody></table></div>
      <label className="joint-targets-source-label" htmlFor={noticeId + '-source'}>{result.formatLabel}</label>
      <textarea id={noticeId + '-source'} ref={text} readOnly spellCheck={false} value={result.text} aria-label="Joint Target 文本"/>
      <p className={'joint-targets-feedback' + (failed ? ' is-error' : '')} role={failed ? 'alert' : 'status'} aria-label="Joint Target 复制状态">{feedback}</p>
    </div>
    <footer><button type="button" onClick={selectText}>全选文本</button><button type="button" disabled={copying} onClick={() => void copy()}><Icon name="copy" size={14}/>{copying ? '正在复制…' : '复制 Joint Target'}</button><button type="button" onClick={onClose}>关闭</button></footer>
  </dialog>;
}
