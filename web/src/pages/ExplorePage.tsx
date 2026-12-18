import React, { useCallback, useEffect, useState } from "react";
import { CameraPanel } from "../components/CameraPanel";
import { LidarRadarHud } from "../components/LidarRadarHud";
import { MapCanvas } from "../components/MapCanvas";
import { Field, Panel, Segmented, fmtTime } from "../components/ui";
import type { RobotConsoleClient } from "../store/robotStore";

interface ExplorePageProps {
  client: RobotConsoleClient;
}

type DriveMode = "step" | "velocity";
type TagSource = "skydive" | "human_voice";

const STEERING_LABEL: Record<string, string> = {
  omni: "全向",
  spin: "原地自旋",
  ackermann: "阿克曼",
};

const DRIVE_KEYS: { key: string; label: string; dx: number; dy: number; dyaw: number; tone?: string }[] = [
  { key: "Q", label: "左转", dx: 0, dy: 0, dyaw: 1, tone: "btn-rot" },
  { key: "W", label: "前进", dx: 1, dy: 0, dyaw: 0 },
  { key: "E", label: "右转", dx: 0, dy: 0, dyaw: -1, tone: "btn-rot" },
  { key: "A", label: "左移", dx: 0, dy: 1, dyaw: 0 },
  { key: "S", label: "后退", dx: -1, dy: 0, dyaw: 0 },
  { key: "D", label: "右移", dx: 0, dy: -1, dyaw: 0 },
];

export const ExplorePage: React.FC<ExplorePageProps> = ({ client }) => {
  const { telemetry, landmarks, history, mapMeta, mapReloadKey, sendCommand, annotateSemantic, queryDepth } = client;
  const [driveMode, setDriveMode] = useState<DriveMode>("step");
  const [stepM, setStepM] = useState<number>(0.3);
  const [tagName, setTagName] = useState("");
  const [tagNote, setTagNote] = useState("");
  const [tagSource, setTagSource] = useState<TagSource>("skydive");
  const [clickArmed, setClickArmed] = useState(false);
  const [feedback, setFeedback] = useState("");

  const drive = useCallback(
    (dx: number, dy: number, dyaw: number) => {
      if (driveMode === "step") {
        void sendCommand({
          cmd: "base_move",
          mode: "step",
          vx: dx * stepM,
          vy: dy * stepM * 0.8,
          wz: dyaw * ((15 * Math.PI) / 180),
        });
      } else {
        void sendCommand({
          cmd: "base_move",
          mode: "velocity",
          vx: dx * 0.35,
          vy: dy * 0.25,
          wz: dyaw * 0.55,
          duration_s: 0.45,
        });
      }
    },
    [driveMode, sendCommand, stepM]
  );

  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      const target = e.target as HTMLElement | null;
      if (target && ["INPUT", "TEXTAREA", "SELECT"].includes(target.tagName)) return;
      const k = DRIVE_KEYS.find((d) => d.key.toLowerCase() === e.key.toLowerCase());
      if (k) drive(k.dx, k.dy, k.dyaw);
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [drive]);

  const annotate = async (body: Record<string, unknown>) => {
    if (!tagName.trim()) {
      setFeedback("请先填写名称");
      return;
    }
    try {
      const lm = await annotateSemantic({ name: tagName.trim(), note: tagNote.trim(), source: tagSource, ...body });
      setFeedback(`已记录「${lm.name}」 · (${lm.x.toFixed(2)}, ${lm.y.toFixed(2)})`);
      setTagName("");
      setTagNote("");
      setClickArmed(false);
    } catch (err) {
      setFeedback(`记录失败：${String(err)}`);
    }
  };

  const pose = telemetry?.base.pose;

  return (
    <div className="layout layout-explore">
      <div className="column">
        <CameraPanel
          cameraId="scene"
          title="场景相机"
          subtitle={clickArmed ? "点击画面中的物体以记录位置" : "前向视野"}
          armed={clickArmed}
          showDepthToggle
          onImageClick={clickArmed ? (u, v) => void annotate({ mode: "camera_click", camera_id: "scene", u, v }) : undefined}
          onQueryDepth={queryDepth}
          className="grow"
        />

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
        <Panel title="底盘" extra={<span>{STEERING_LABEL[telemetry?.base.steering_mode ?? "omni"]}</span>}>
          <Segmented<DriveMode>
            options={[
              { value: "step", label: "单步" },
              { value: "velocity", label: "连续" },
            ]}
            value={driveMode}
            onChange={setDriveMode}
          />
          {driveMode === "step" ? (
            <Field label="步长" aside="转向 15°">
              <Segmented<number>
                options={[0.15, 0.3, 0.5].map((v) => ({ value: v, label: `${v} m` }))}
                value={stepM}
                onChange={setStepM}
              />
            </Field>
          ) : (
            <p className="note">连续模式下每次按键维持约 0.45 s 速度，松开即停。</p>
          )}
          <div className="drive-pad">
            {DRIVE_KEYS.map((k) => (
              <button key={k.key} type="button" className={`btn key ${k.tone ?? ""}`} onClick={() => drive(k.dx, k.dy, k.dyaw)}>
                <kbd>{k.key}</kbd>
                <span>{k.label}</span>
              </button>
            ))}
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
          <Field label="来源">
            <Segmented<TagSource>
              options={[
                { value: "skydive", label: "Skydive 视觉" },
                { value: "human_voice", label: "人工口述" },
              ]}
              value={tagSource}
              onChange={setTagSource}
            />
          </Field>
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
