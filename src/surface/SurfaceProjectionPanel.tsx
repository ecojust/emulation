import { useEffect, useRef, useState } from 'react';
import Icon from '../ui/Icon';
import type { SceneSurface, SurfacePick } from './types';
import type { SurfaceGeneratedPoint } from './generation-types';
import { generateSurfaceProjection } from './projection';
import type { SurfaceProjectionSettings } from './projection-types';
import { projectionPlanePose } from './projection-math';
import { surfaceWorldMesh } from './validation';
import type { SceneSurfaceProjection } from '../scene/RobotScene';
import './surface.css';

interface Props {
  surface: SceneSurface;
  pick: SurfacePick | null;
  contextKey: string;
  disabled: boolean;
  onPreview: (preview: SceneSurfaceProjection | null) => void;
  onCreate: (points: SurfaceGeneratedPoint[], settings: SurfaceProjectionSettings, signal: AbortSignal) => Promise<void>;
  onRepick: () => void;
  onClose: () => void;
}
const defaults: SurfaceProjectionSettings = { widthMm: 60, heightMm: 40, uSpacingMm: 20, vSpacingMm: 20, offsetMm: 30, reverseNormal: false };
export default function SurfaceProjectionPanel({ surface, pick, contextKey, disabled, onPreview, onCreate, onRepick, onClose }: Props) {
  const [settings, setSettings] = useState(defaults);
  const [points, setPoints] = useState<SurfaceGeneratedPoint[]>([]);
  const [geometryBusy, setGeometryBusy] = useState(false), [busy, setBusy] = useState(false), [error, setError] = useState('');
  const operation = useRef<AbortController | null>(null);
  const preview = useRef(onPreview); preview.current = onPreview;
  useEffect(() => { operation.current?.abort(); }, [contextKey]);
  useEffect(() => () => { operation.current?.abort(); preview.current(null); }, []);
  useEffect(() => {
    const controller = new AbortController(); setPoints([]); setError('');
    if (!pick || pick.surfaceRevision !== surface.revision || !surface.visible) { preview.current(null); return; }
    const rectangle = { pose: projectionPlanePose(pick.position, pick.normal, settings.offsetMm), ...settings };
    preview.current(rectangle); setGeometryBusy(true);
    const timer = setTimeout(() => {
      void generateSurfaceProjection({ mesh: surfaceWorldMesh(surface), anchor: pick, settings, maxNormalStepDeg: 30, maxPoints: 256 }, controller.signal)
        .then(result => {
          if (controller.signal.aborted) return;
          if (result.status !== 'success') throw new Error(result.message);
          setPoints(result.points); preview.current({ ...rectangle, points: result.points.map(point => point.pose) });
        }).catch(cause => { if (!controller.signal.aborted) setError(cause instanceof Error ? cause.message : '投影失败。'); })
        .finally(() => { if (!controller.signal.aborted) setGeometryBusy(false); });
    }, 180);
    return () => { clearTimeout(timer); controller.abort(); };
  }, [surface, pick, settings]);
  async function create() {
    const controller = new AbortController(); operation.current = controller; setBusy(true); setError('');
    try { await onCreate(points, settings, controller.signal); }
    catch (cause) { if (operation.current === controller) setError(controller.signal.aborted ? '已取消，没有创建 Path。' : cause instanceof Error ? cause.message : '路径生成失败。'); }
    finally { if (operation.current === controller) { operation.current = null; setBusy(false); } }
  }
  const fields = [['widthMm', '平面宽度'], ['heightMm', '平面高度'], ['uSpacingMm', '横向点间距'], ['vSpacingMm', '纵向点间距'], ['offsetMm', '投影平面距离']] as const;
  return <section className="surface-region-inspector" aria-label="矩形投影路径">
    <div className="field-heading"><h3>矩形投影路径</h3><button type="button" aria-label="关闭矩形投影" onClick={onClose}><Icon name="close" size={14}/></button></div>
    <p className="field-hint">{pick ? '矩形垂直于点击处法向。网格沿法向投影到表面，按蛇形顺序连接。' : '点击模型表面放置矩形；拖动鼠标可旋转视角。'}</p>
    <fieldset disabled={busy || disabled} className="inspector-fieldset">
      <div className="surface-uv-options">{fields.map(([key, label]) => <label className="field-label" key={key}>{label} (mm)<input type="number" aria-label={label} min="0.1" max="1000000" step="1" value={settings[key]} onChange={event => setSettings(value => ({ ...value, [key]: Number(event.target.value) }))}/></label>)}</div>
      <label className="surface-checkbox"><input type="checkbox" checked={settings.reverseNormal} onChange={event => setSettings(value => ({ ...value, reverseNormal: event.target.checked }))}/>反向工具 Z 轴</label>
      <p className="field-hint">间距越小点越密，最多 256 点。间距指投影前平面上的距离。小坐标轴：X 红、Y 绿、Z 蓝。</p>
      <button type="button" className="copy-button" onClick={onRepick}><Icon name="target" size={14}/>重新点选表面</button>
    </fieldset>
    <p role="status" aria-label="投影网格状态" data-projection-points={points.length}>{geometryBusy && pick ? '正在计算投影…' : points.length ? `已投影 ${points.length} 个表面点` : '等待有效表面投影'}</p>
    {error && <p className="surface-feedback surface-error" role="alert">{error}</p>}
    {busy ? <><p role="status">正在搜索 Z 轴旋转并验证连续运动…</p><button type="button" className="copy-button" onClick={() => operation.current?.abort()}>取消生成</button></> : <button type="button" className="copy-button" disabled={disabled || geometryBusy || !points.length} onClick={() => void create()}><Icon name="path" size={14}/>求解并创建 Path</button>}
    <p className="field-hint">首点从 0° 搜索，后续优先沿用前点角度与配置。运行前仍检查整段运动；曲面点之间的直线可能离面，未认证工件碰撞。</p>
  </section>;
}
