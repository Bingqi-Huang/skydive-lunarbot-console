import React, { useCallback, useEffect, useRef, useState } from "react";
import { CameraPanel } from "../components/CameraPanel";
import { LidarRadarHud } from "../components/LidarRadarHud";
import { MapCanvas } from "../components/MapCanvas";
import { RobotViewport3D } from "../components/RobotViewport3D";
import { Field, KV, Panel, Segmented, fmtTime } from "../components/ui";
import type { RobotConsoleClient } from "../store/robotStore";

interface ExplorePageProps {
  client: RobotConsoleClient;
}

const STEERING_LABEL: Record<string, string> = {
  idle: "静止",
  holonomic: "全向合成",
  omni: "全向平移",
  spin: "原地自旋",
};

const SPEED_TIERS = [
  { value: 0.4, label: "慢 0.4×" },
  { value: 0.7, label: "中 0.7×" },
  { value: 1.0, label: "快 1.0×" },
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
  const { telemetry, landmarks, history, mapMeta, mapReloadKey, sendStream, annotateSemantic, queryDepth } = client;
  const [speedScale, setSpeedScale] = useState<number>(0.7);
  const [activeKeys, setActiveKeys] = useState<Set<string>>(() => new Set());
  const [tagName, setTagName] = useState("");
  const [tagNote, setTagNote] = useState("");
  const [clickArmed, setClickArmed] = useState(false);
  const [feedback, setFeedback] = useState("");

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

  const pose = telemetry?.base.pose;
  const base = telemetry?.base;

  return (
    <div className="layout layout-explore">
      <div className="column">
        <div className="stage-top-split grow">
          <CameraPanel
            cameraId="scene"
            title="场景相机"
            subtitle={clickArmed ? "点击画面中的物体以记录位置" : "MuJoCo 真实 3D 视野"}
            armed={clickArmed}
            showDepthToggle
            onImageClick={clickArmed ? (u, v) => void annotate({ mode: "camera_click", camera_id: "scene", u, v }) : undefined}
            onQueryDepth={queryDepth}
          />
          <RobotViewport3D
            telemetry={telemetry}
            title="整机三维模型"
            subtitle="WASDQE 实时四轮转向与滚动"
            defaultPreset="wheels"
          />
        </div>

        <div className="stage-bottom">
          <Panel
            title="实时地图"
            extra={
              <span className="mono">
                {pose ? `${pose.x.toFixed(2)}, ${pose.y.toFixed(2)} · ${((pose.yaw * 180) / Math.PI).toFixed(0)}°` : "—"}
              </span>
            }
            fill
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
          </Panel>

          <Panel
            title="周边距离"
            extra={
              telemetry?.lidar.blocked_directions.length ? (
                <span className="tone-danger">已拦截 {telemetry.lidar.blocked_directions.join(" ")}</span>
              ) : (
                <span>单位 m</span>
              )
            }
          >
            <LidarRadarHud sectorsM={telemetry?.lidar.sectors_m ?? [4, 4, 4, 4, 4, 4, 4, 4]} />
          </Panel>
        </div>
      </div>

      <aside className="column sidebar">
        <Panel title="底盘 · 全向连续控制" extra={<span>{STEERING_LABEL[base?.steering_mode ?? "idle"] ?? "静止"}</span>}>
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
            <KV
              label="当前合成速度"
              value={base ? `${base.vx.toFixed(2)}, ${base.vy.toFixed(2)} m/s · ${base.wz.toFixed(2)} r/s` : "—"}
            />
          </div>
        </Panel>

        <Panel title="语义标注" extra={<span>{landmarks.length} 个地标</span>}>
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
            <button type="button" className="btn btn-primary" onClick={() => void annotate({ mode: "front" })}>
              记录前方
            </button>
            <button type="button" className="btn" onClick={() => void annotate({ mode: "here" })}>
              记录当前位置
            </button>
          </div>
          <button
            type="button"
            className={`btn btn-block ${clickArmed ? "btn-armed" : ""}`}
            onClick={() => setClickArmed((v) => !v)}
          >
            {clickArmed ? "取消画面点选" : "在画面中点选物体"}
          </button>
          {feedback && <p className="note">{feedback}</p>}
        </Panel>

        <Panel title="最近动作" fill scroll>
          {history.length === 0 ? (
            <div className="empty">暂无动作记录</div>
          ) : (
            <div className="log-list">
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
        </Panel>
      </aside>
    </div>
  );
};
