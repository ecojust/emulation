import { useLayoutEffect, useRef } from 'react';
import Icon from '../ui/Icon';
import './joint-targets.css';

export default function TargetProgressDialog({ name, done, total, onCancel }: { name: string; done: number; total: number; onCancel: () => void }) {
  const dialog = useRef<HTMLDialogElement>(null);
  useLayoutEffect(() => {
    const previous = document.activeElement as HTMLElement | null, panel = dialog.current;
    panel?.showModal();
    return () => { panel?.close(); if (previous?.isConnected) previous.focus({ preventScroll: true }); };
  }, []);
  return <dialog ref={dialog} className="joint-targets-dialog" aria-label="正在转换 Joint Target" onCancel={event => { event.preventDefault(); onCancel(); }}>
    <header><h2><Icon name="joint"/>正在转换 Joint Target</h2></header>
    <div className="joint-targets-body"><p role="status">{name} · 已核对 {done} / {total} 个目标点</p><p>按当前机器人、工具和坐标系核对关节角。</p></div>
    <footer><button type="button" autoFocus onClick={onCancel}>取消转换</button></footer>
  </dialog>;
}
