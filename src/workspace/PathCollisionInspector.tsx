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
    <div className="path-collision-models">{surfaces.map(surface => <label key={surface.id}><input type="checkbox" aria-label={'检测模型 ' + surface.name} checked={value.surfaceIds.includes(surface.id)} disabled={disabled} onChange={event => toggle(surface.id, event.target.checked)}/><span>{surface.name}{!surface.visible && <small>（已隐藏）</small>}</span></label>)}
      {missing.map(id => <label key={id}><input type="checkbox" aria-label={'已删除模型 ' + id} checked disabled={disabled} onChange={() => toggle(id, false)}/><span>已删除模型</span></label>)}
    </div>
    {!surfaces.length && !missing.length && <p className="field-hint">导入外部模型后，可在这里勾选。</p>}
    {missing.length > 0 && (value.robot || plannedEnvelopes) && <p className="field-hint" role="status">所选碰撞模型已删除，请取消勾选后再运行。</p>}
    <p className="field-hint">{value.robot && value.surfaceIds.length ? '运行前检测机器人本体与勾选模型之间的碰撞，隐藏的模型仍参与检测。' : '当前未启用机器人与外部模型的碰撞检查。'} 已有禁入区检查保持原设置。</p>
    {plannedEnvelopes && <p className="field-hint">此 Path 还会复核所选模型与工具及勾选机器人包络的整段运动；工具始终参与，禁入区始终检查完整机器人。</p>}
    <p className="field-hint">按运动轨迹采样检查真实网格；不包含机器人自碰撞和独立工具网格，不保证采样间绝无接触。</p>
  </section>;
}
