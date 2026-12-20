import React, { Suspense, lazy, useCallback, useEffect, useRef, useState } from "react";
import { CameraPanel } from "../components/CameraPanel";
import { LidarRadarHud } from "../components/LidarRadarHud";
import { LiftControlPanel } from "../components/LiftControlPanel";
import { MapCanvas } from "../components/MapCanvas";
import { Field, KV, Panel, Segmented, fmtTime } from "../components/ui";
import type { RobotConsoleClient } from "../store/robotStore";

const RobotViewport3D = lazy(() =>
  import("../components/RobotViewport3D").then((m) => ({ default: m.RobotViewport3D }))
);

interface ExplorePageProps {
  client: RobotConsoleClient;
}

const STEERING_LABEL: Record<string, string> = {
  idle: "静止",
  holonomic: "全向合成",
  omni: "全向平移",
  spin: "原地自旋",
};

const CONTROL_MODE_LABEL: Record<string, string> = {
  can: "CAN 控制",
  remote: "遥控器",
  standby: "待机",
  unknown: "未上报",
};

const SPEED_TIERS = [
  { value: 0.7, label: "慢 0.7×" },
  { value: 1.0, label: "中 1.0×" },
  { value: 1.5, label: "快 1.5×" },
];

const MAX_VX = 0.50;
const MAX_VY = 0.35;
const MAX_WZ = 0.80;

const DRIVE_KEYS: { key: string; label: string; tone?: string }[] = [
  { key: "q", label: "左转", tone: "btn-rot" },
  { key: "w", label: "前进" },
  { key: "e", label: "右转", tone: "btn-rot" },
  { key: "a", label: "左移" },
  { key: "s", label: "后退" },
  { key: "d", label: "右移" },
];

const DRIVE_KEY_SET = new Set(DRIVE_KEYS.map((k) => k.key));

export const ExplorePage: React.FC<ExplorePageProps> = ({ client }) => {
  const {
    telemetry,
    landmarks,
    history,
    mapMeta,
    mapReloadKey,
    sendCommand,
    sendStream,
    annotateSemantic,
    queryDepth,
    finishMapping,
    resetLiveMap,
  } = client;
  const [speedScale, setSpeedScale] = useState<number>(0.7);
  const [activeKeys, setActiveKeys] = useState<Set<string>>(() => new Set());
  const [tagName, setTagName] = useState("");
  const [tagNote, setTagNote] = useState("");
  const [clickArmed, setClickArmed] = useState(false);
  const [feedback, setFeedback] = useState("");
  const [liveMapName, setLiveMapName] = useState("explore_map");
  const [mapActionBusy, setMapActionBusy] = useState(false);
  const [mapNotice, setMapNotice] = useState("");

  const heldKeysRef = useRef<Set<string>>(new Set());
  const heldPointersRef = useRef<Map<number, string>>(new Map());
  const timerRef = useRef<number | null>(null);
  const speedScaleRef = useRef(speedScale);
  speedScaleRef.current = speedScale;

  const computeUnion = useCallback((): Set<string> => {
    const union = new Set<string>(heldKeysRef.current);
    for (const k of heldPointersRef.current.values()) {
      union.add(k);
    }
    return union;
  }, []);

  const computeVelocity = useCallback((keys: Set<string>, scale: number) => {
    const dx = (keys.has("w") ? 1 : 0) - (keys.has("s") ? 1 : 0);
    const dy = (keys.has("a") ? 1 : 0) - (keys.has("d") ? 1 : 0);
    const dw = (keys.has("q") ? 1 : 0) - (keys.has("e") ? 1 : 0);
    const norm = dx !== 0 && dy !== 0 ? Math.hypot(dx, dy) : 1;
    return {
      vx: Number(((dx / norm) * MAX_VX * scale).toFixed(4)),
      vy: Number(((dy / norm) * MAX_VY * scale).toFixed(4)),
      wz: Number((dw * MAX_WZ * scale).toFixed(4)),
    };
  }, []);

  const stopLoop = useCallback(
    (sendStop: boolean) => {
      if (timerRef.current !== null) {
        window.clearInterval(timerRef.current);
        timerRef.current = null;
      }
      if (sendStop) {
        sendStream({ cmd: "base_move", vx: 0, vy: 0, wz: 0, duration_s: 0.1 });
      }
    },
    [sendStream]
  );

  const syncStreaming = useCallback(() => {
    const union = computeUnion();
    setActiveKeys(union);
    const { vx, vy, wz } = computeVelocity(union, speedScaleRef.current);
    const moving = Math.abs(vx) > 1e-4 || Math.abs(vy) > 1e-4 || Math.abs(wz) > 1e-4;

    if (!moving) {
      stopLoop(true);
      return;
    }

    const emit = () => {
      const cur = computeUnion();
      const vel = computeVelocity(cur, speedScaleRef.current);
      if (Math.abs(vel.vx) < 1e-4 && Math.abs(vel.vy) < 1e-4 && Math.abs(vel.wz) < 1e-4) {
        stopLoop(true);
        return;
      }
      sendStream({ cmd: "base_move", ...vel, duration_s: 0.22 });
    };

    emit();
    if (timerRef.current === null) {
      timerRef.current = window.setInterval(emit, 50);
    }
  }, [computeUnion, computeVelocity, sendStream, stopLoop]);

  const releaseAll = useCallback(() => {
    if (heldKeysRef.current.size === 0 && heldPointersRef.current.size === 0 && timerRef.current === null) {
      return;
    }
    heldKeysRef.current.clear();
    heldPointersRef.current.clear();
    setActiveKeys(new Set());
    stopLoop(true);
  }, [stopLoop]);

  useEffect(() => {
    const isTyping = (target: EventTarget | null) => {
      const el = target as HTMLElement | null;
      return Boolean(el && ["INPUT", "TEXTAREA", "SELECT"].includes(el.tagName));
    };

    const onKeyDown = (e: KeyboardEvent) => {
      if (isTyping(e.target)) return;
      const k = e.key.toLowerCase();
      if (!DRIVE_KEY_SET.has(k) || e.repeat) return;
      e.preventDefault();
      if (!heldKeysRef.current.has(k)) {
        heldKeysRef.current.add(k);
        syncStreaming();
      }
    };

    const onKeyUp = (e: KeyboardEvent) => {
      const k = e.key.toLowerCase();
      if (heldKeysRef.current.delete(k)) {
        syncStreaming();
      }
    };

    const onVisibility = () => {
      if (document.hidden) releaseAll();
    };

    window.addEventListener("keydown", onKeyDown);
    window.addEventListener("keyup", onKeyUp);
    window.addEventListener("blur", releaseAll);
    document.addEventListener("visibilitychange", onVisibility);

    return () => {
      window.removeEventListener("keydown", onKeyDown);
      window.removeEventListener("keyup", onKeyUp);
      window.removeEventListener("blur", releaseAll);
      document.removeEventListener("visibilitychange", onVisibility);
      releaseAll();
    };
  }, [releaseAll, syncStreaming]);

  const handleBtnPointerDown = (key: string) => (e: React.PointerEvent<HTMLButtonElement>) => {
    e.preventDefault();
    try {
      e.currentTarget.setPointerCapture(e.pointerId);
    } catch {
      // ignore if synthetic event without pointer capture support
    }
    heldPointersRef.current.set(e.pointerId, key);
    syncStreaming();
  };

  const handleBtnPointerUp = (e: React.PointerEvent<HTMLButtonElement>) => {
    if (heldPointersRef.current.delete(e.pointerId)) {
      syncStreaming();
    }
  };

  const annotate = async (body: Record<string, unknown>) => {
    if (!tagName.trim()) {
      setFeedback("请先填写名称");
      return;
    }
    try {
      const lm = await annotateSemantic({ name: tagName.trim(), note: tagNote.trim(), ...body });
      setFeedback(`已记录「${lm.name}」 · (${lm.x.toFixed(2)}, ${lm.y.toFixed(2)})`);
      setTagName("");
      setTagNote("");
      setClickArmed(false);
    } catch (err) {
      setFeedback(`记录失败：${String(err)}`);
    }
  };

  const handleSaveLiveMap = async () => {
    const name = liveMapName.trim() || "explore_map";
    setMapActionBusy(true);
    try {
      const res = await finishMapping(name);
      setMapNotice(res.message || (res.ok ? `已保存「${name}」` : "保存失败"));
    } catch (err) {
      setMapNotice(`保存失败：${String(err)}`);
    } finally {
      setMapActionBusy(false);
    }
  };

  const handleResetLiveMap = async () => {
    setMapActionBusy(true);
    try {
      const res = await resetLiveMap();
      setMapNotice(res.message || (res.ok ? "已重置实时地图" : "重置失败"));
    } catch (err) {
      setMapNotice(`重置失败：${String(err)}`);
    } finally {
      setMapActionBusy(false);
    }
  };

  const pose = telemetry?.base.pose;
  const base = telemetry?.base;
  const nav = telemetry?.nav;
  const baseOnline = base?.online ?? telemetry?.connected ?? false;
  const controlModeText = CONTROL_MODE_LABEL[base?.control_mode ?? "unknown"] ?? base?.control_mode ?? "未上报";
  const faultCode = base?.fault_code ?? 0;
  const batteryVoltage = base?.battery_voltage_v;
  const isMapping = telemetry?.robot_mode === "mapping" || Boolean(nav?.mapping_active);
  const mapBadgeText = isMapping
    ? nav?.map_progress_pct && nav.map_progress_pct > 0
      ? `自动建图中 ${nav.map_progress_pct}%`
      : "自动建图中"
    : nav?.active_map_name
      ? `导航地图 · ${nav.active_map_name}`
      : "导航地图";

  return (
    <div className="layout layout-explore">
      <div className="column">
        <div className="stage-top-split grow">
          <CameraPanel
            cameraId="scene"
            title="场景相机"
            subtitle={clickArmed ? "点击画面中的物体以记录位置" : "前向视野"}
            armed={clickArmed}
            showDepthToggle
            onImageClick={clickArmed ? (u, v) => void annotate({ mode: "camera_click", camera_id: "scene", u, v }) : undefined}
            onQueryDepth={queryDepth}
          />
          <Suspense fallback={<section className="cam viewport-3d"><div className="viewport-overlay">加载三维引擎…</div></section>}>
            <RobotViewport3D
              telemetry={telemetry}
              title="整机三维模型"
              subtitle="四轮独立转向与滚动"
              defaultPreset="wheels"
            />
          </Suspense>
        </div>

        <div className="stage-bottom stage-bottom-explore">
          <CameraPanel
            cameraId="left_wrist"
            title="左腕相机"
            subtitle="近距视角"
            showDepthToggle
            onQueryDepth={queryDepth}
          />
          <CameraPanel
            cameraId="right_wrist"
            title="右腕相机"
            subtitle="近距视角"
            showDepthToggle
            onQueryDepth={queryDepth}
          />
          <Panel
            title="实时地图"
            extra={
              <>
                <span className={`map-badge ${isMapping ? "map-badge-live" : ""}`}>{mapBadgeText}</span>
                <span className="mono map-pose-extra">
                  {pose ? `${pose.x.toFixed(2)}, ${pose.y.toFixed(2)} · ${((pose.yaw * 180) / Math.PI).toFixed(0)}°` : "—"}
                </span>
              </>
            }
            fill
            className="live-map-panel"
          >
            <MapCanvas
              meta={mapMeta}
              reloadKey={mapReloadKey}
              robotPose={pose ?? null}
              scanPoints={telemetry?.lidar.scan_xy_map ?? []}
              pathPoints={telemetry?.nav.path_xy_map ?? []}
              goalPose={telemetry?.nav.goal ?? null}
              landmarks={landmarks}
            />
            <div className="map-toolbar">
              <input
                type="text"
                className="input input-xs"
                value={liveMapName}
                onChange={(e) => setLiveMapName(e.target.value)}
                placeholder="地图名"
                disabled={mapActionBusy}
              />
              <button
                type="button"
                className="btn btn-xs btn-primary btn-emph"
                disabled={mapActionBusy}
                onClick={() => void handleSaveLiveMap()}
              >
                保存
              </button>
              <button
                type="button"
                className="btn btn-xs"
                disabled={mapActionBusy}
                onClick={() => void handleResetLiveMap()}
              >
                重置
              </button>
              {mapNotice && (
                <span className="map-notice" title={mapNotice}>
                  {mapNotice}
                </span>
              )}
            </div>
          </Panel>

          <Panel
            title="周边距离"
            extra={
              telemetry?.lidar.blocked_directions.length ? (
                <span className="tone-danger">拦截 {telemetry.lidar.blocked_directions.join(" ")}</span>
              ) : (
                <span>m</span>
              )
            }
            className="radar-panel"
          >
            <LidarRadarHud
              sectorsM={telemetry?.lidar.sectors_m ?? [4, 4, 4, 4, 4, 4, 4, 4]}
              stopM={0.1}
              warnM={0.5}
            />
          </Panel>
        </div>
      </div>

      <aside className="column sidebar">
        <Panel
          title="底盘 · 全向连续控制"
          extra={
            <span className="status">
              <span className={`dot ${baseOnline ? "dot-ready" : "dot-error"}`} />
              {baseOnline ? "在线" : "离线"} · {STEERING_LABEL[base?.steering_mode ?? "idle"] ?? "静止"}
            </span>
          }
        >
          <Field label="速度档位" aside="支持多键同时按住合成移动">
            <Segmented<number> options={SPEED_TIERS} value={speedScale} onChange={setSpeedScale} />
          </Field>
          <div className="drive-pad">
            {DRIVE_KEYS.map((k) => {
              const isHeld = activeKeys.has(k.key);
              return (
                <button
                  key={k.key}
                  type="button"
                  className={`btn key ${k.tone ?? ""} ${isHeld ? "held" : ""}`}
                  onPointerDown={handleBtnPointerDown(k.key)}
                  onPointerUp={handleBtnPointerUp}
                  onPointerCancel={handleBtnPointerUp}
                  onLostPointerCapture={handleBtnPointerUp}
                  onContextMenu={(e) => e.preventDefault()}
                >
                  <kbd>{k.key.toUpperCase()}</kbd>
                  <span>{k.label}</span>
                </button>
              );
            })}
          </div>
          <div className="kv-list">
            <div className="kv-pair">
              <KV label="控制模式" value={controlModeText} tone={base?.control_mode === "remote" ? "warn" : undefined} />
              <KV
                label="电量"
                value={
                  telemetry
                    ? `${telemetry.battery_pct.toFixed(0)}%${batteryVoltage ? ` · ${batteryVoltage.toFixed(1)}V` : ""}`
                    : "—"
                }
                tone={telemetry && telemetry.battery_pct < 20 ? "danger" : undefined}
              />
            </div>
            <KV
              label="实时位姿"
              value={pose ? `${pose.x.toFixed(2)}, ${pose.y.toFixed(2)} m · ${((pose.yaw * 180) / Math.PI).toFixed(0)}°` : "—"}
            />
            <KV
              label="实时速度"
              value={base ? `${base.vx.toFixed(2)}, ${base.vy.toFixed(2)} m/s · ${base.wz.toFixed(2)} r/s` : "—"}
            />
            {faultCode !== 0 && <KV label="底盘告警" value={`故障码 ${faultCode}`} tone="danger" />}
          </div>
        </Panel>

        <LiftControlPanel
          telemetry={telemetry}
          sendCommand={sendCommand}
          variant="compact"
        />

        <Panel title="语义标注" extra={<span>{landmarks.length} 个地标</span>} className="semantic-panel">
          <input
            type="text"
            className="input"
            placeholder="名称，如 茶水间、实验桌"
            value={tagName}
            onChange={(e) => setTagName(e.target.value)}
          />
          <input
            type="text"
            className="input"
            placeholder="备注（可选）"
            value={tagNote}
            onChange={(e) => setTagNote(e.target.value)}
          />
          <div className="btn-row">
            <button type="button" className="btn btn-primary btn-emph" onClick={() => void annotate({ mode: "front" })}>
              记录前方
            </button>
            <button type="button" className="btn btn-emph" onClick={() => void annotate({ mode: "here" })}>
              记录当前位置
            </button>
          </div>
          <button
            type="button"
            className={`btn btn-block ${clickArmed ? "btn-armed btn-emph" : "btn-soft"}`}
            onClick={() => setClickArmed((v) => !v)}
          >
            {clickArmed ? "取消画面点选" : "在画面中点选物体"}
          </button>
          {feedback && <p className="note">{feedback}</p>}
        </Panel>

        <details className="disclosure disclosure-panel">
          <summary>
            <span className="disclosure-title">最近动作</span>
            <span className="disclosure-meta mono">
              {history.length > 0 ? `${history.length} 条记录` : "暂无"}
            </span>
          </summary>
          <div className="disclosure-body">
            {history.length === 0 ? (
              <div className="empty-compact">暂无动作记录</div>
            ) : (
              <div className="log-list log-list-scroll">
                {history.slice(0, 10).map((h) => (
                  <div key={`${h.request_id}-${h.timestamp_ms}`} className="log-item">
                    <span className="log-time">{fmtTime(h.timestamp_ms)}</span>
                    <span className="log-msg" title={h.message}>
                      {h.message || h.cmd}
                    </span>
                    <span className={`log-mark ${h.ok ? "" : "tone-danger"}`}>{h.ok ? "✓" : "✕"}</span>
                  </div>
                ))}
              </div>
            )}
          </div>
        </details>
      </aside>
    </div>
  );
};
