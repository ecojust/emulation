import type { SceneSurface } from '../surface/types';
import type { PathCollisionSettings } from './path-collision-settings';

export default function PathCollisionInspector({ value, surfaces, disabled, onChange, plannedEnvelopes = false }: {
  value: PathCollisionSettings;
  surfaces: readonly SceneSurface[];
  disabled?: boolean;
  plannedEnvelopes?: boolean;
  onChange: (value: PathCollisionSettings) => void;
}) {
  const missing = value.surfaceIds.filter(id => !surfaces.some(surface => surface.id === id));
  function toggle(id: string, checked: boolean) {
    onChange({ ...value, surfaceIds: checked ? [...value.surfaceIds, id] : value.surfaceIds.filter(item => item !== id) });
  }
  return <section className="path-collision-settings" role="group" aria-label="碰撞检测对象">
    <h3>碰撞检测对象</h3>
    <label><input type="checkbox" aria-label="机器人" checked={value.robot} disabled={disabled} onChange={event => onChange({ ...value, robot: event.target.checked })}/>机器人本体</label>
    <label><input type="checkbox" aria-label="工具与模型" checked={value.tool === true} disabled={disabled} onChange={event => onChange({ ...value, tool: event.target.checked })}/>工具与模型（可选，含接触）</label>
    <div className="path-collision-models">{surfaces.map(surface => <label key={surface.id}><input type="checkbox" aria-label={'检测模型 ' + surface.name} checked={value.surfaceIds.includes(surface.id)} disabled={disabled} onChange={event => toggle(surface.id, event.target.checked)}/><span>{surface.name}{!surface.visible && <small>（已隐藏）</small>}</span></label>)}
      {missing.map(id => <label key={id}><input type="checkbox" aria-label={'已删除模型 ' + id} checked disabled={disabled} onChange={() => toggle(id, false)}/><span>已删除模型</span></label>)}
    </div>
    {!surfaces.length && !missing.length && <p className="field-hint">导入外部模型后，可在这里勾选。</p>}
    {missing.length > 0 && (value.robot || value.tool) && <p className="field-hint" role="status">所选碰撞模型已删除，请取消勾选后再运行。</p>}
    <p className="field-hint">{(value.robot || value.tool) && value.surfaceIds.length ? '运行前检测勾选的机器人／工具与模型，隐藏的模型仍参与检测。' : '当前未启用与外部模型的碰撞检查。'} 已有禁入区检查保持原设置。</p>
    {plannedEnvelopes && <p className="field-hint">此 Path 还会复核勾选机器人／工具包络与模型的整段运动；禁入区始终检查完整机器人和工具。</p>}
    <p className="field-hint">机器人使用实际网格采样检查，工具使用保守包络；未勾选工具时不检查工具与模型接触。不包含自碰撞或独立工具网格，不保证采样间绝无接触。</p>
  </section>;
}
