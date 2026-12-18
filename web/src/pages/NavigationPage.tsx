import React, { useEffect, useState } from "react";
import { MapCanvas } from "../components/MapCanvas";
import { KV, Panel, Segmented } from "../components/ui";
import type { RobotConsoleClient } from "../store/robotStore";
import type { SavedMapSummary } from "../types";

interface NavigationPageProps {
  client: RobotConsoleClient;
}

type ClickMode = "go" | "confirm";

const NAV_LABEL: Record<string, string> = {
  idle: "空闲",
  navigating: "导航中",
  arrived: "已到达",
  stuck: "受阻",
  canceled: "已取消",
};

const SOURCE_LABEL: Record<string, string> = {
  skydive: "Skydive",
  human_voice: "口述",
  human_click: "点选",
};

export const NavigationPage: React.FC<NavigationPageProps> = ({ client }) => {
  const {
    telemetry,
    landmarks,
    mapMeta,
    mapReloadKey,
    sendCommand,
    deleteSemantic,
    listSavedMaps,
    saveMapBundle,
    loadMapBundle,
    useLiveMap,
  } = client;

  const [clickMode, setClickMode] = useState<ClickMode>("go");
  const [pending, setPending] = useState<{ x: number; y: number } | null>(null);
  const [bundleName, setBundleName] = useState("lab_map");
  const [savedMaps, setSavedMaps] = useState<SavedMapSummary[]>([]);
  const [notice, setNotice] = useState("");

  useEffect(() => {
    void listSavedMaps().then(setSavedMaps);
  }, [listSavedMaps]);

  const sendGoal = async (x: number, y: number, yaw = 0, label?: string) => {
    const receipt = await sendCommand({ cmd: "nav_goal", x, y, yaw, label });
    setNotice(receipt.message);
    setPending(null);
  };

  const onMapClick = (x: number, y: number) => {
    if (clickMode === "go") {
      void sendGoal(x, y, 0, `(${x.toFixed(1)}, ${y.toFixed(1)})`);
    } else {
      setPending({ x, y });
    }
  };

  const saveBundle = async () => {
    if (!bundleName.trim()) return;
    try {
      const saved = await saveMapBundle(bundleName.trim());
      setNotice(`已保存「${saved.name}」，含 ${saved.landmark_count} 个地标`);
      setSavedMaps(await listSavedMaps());
    } catch (err) {
      setNotice(`保存失败：${String(err)}`);
    }
  };

  const loadBundle = async (name: string) => {
    try {
      const loaded = await loadMapBundle(name);
      setNotice(`已加载「${loaded.name}」，含 ${loaded.landmark_count} 个地标`);
    } catch (err) {
      setNotice(`加载失败：${String(err)}`);
    }
  };

  const nav = telemetry?.nav;
  const pose = telemetry?.base.pose;
  const mapping = telemetry?.robot_mode === "mapping";

  return (
    <div className="layout layout-nav">
      <Panel
        title="地图"
        extra={
          <Segmented<ClickMode>
            options={[
              { value: "go", label: "点击即出发" },
              { value: "confirm", label: "选点后确认" },
            ]}
            value={clickMode}
            onChange={(m) => {
              setClickMode(m);
              setPending(null);
            }}
          />
        }
        fill
      >
        <MapCanvas
          meta={mapMeta}
          reloadKey={mapReloadKey}
          robotPose={pose ?? null}
          scanPoints={telemetry?.lidar.scan_xy_map ?? []}
          pathPoints={nav?.path_xy_map ?? []}
          goalPose={nav?.goal ?? null}
          landmarks={landmarks}
          interactive
          onClickWorld={onMapClick}
          pendingPoint={pending}
        />
        {pending && (
          <div className="pending-bar">
            <span>
              目标 <span className="mono">{pending.x.toFixed(2)}, {pending.y.toFixed(2)}</span>
            </span>
            <div className="btn-row" style={{ flex: "0 0 auto" }}>
              <button type="button" className="btn btn-ghost" onClick={() => setPending(null)}>
                取消
              </button>
              <button type="button" className="btn btn-primary" onClick={() => void sendGoal(pending.x, pending.y)}>
                确认出发
              </button>
            </div>
          </div>
        )}
      </Panel>

      <aside className="column sidebar">
        <Panel
          title="导航"
          extra={
            <span className="status">
              <span className={`dot dot-${nav?.status ?? "idle"}`} />
              {NAV_LABEL[nav?.status ?? "idle"]}
            </span>
          }
        >
          <div className="kv-list">
            <KV
              label="当前位姿"
              value={pose ? `${pose.x.toFixed(2)}, ${pose.y.toFixed(2)} · ${((pose.yaw * 180) / Math.PI).toFixed(0)}°` : "—"}
            />
            <KV label="目标" value={nav?.goal_label ?? "—"} />
            <KV label="剩余距离" value={nav ? `${nav.remaining_distance_m.toFixed(2)} m` : "—"} />
            <KV label="工作模式" value={mapping ? "建图" : "定位导航"} />
          </div>
          <div className="btn-row">
            <button type="button" className="btn" onClick={() => void sendCommand({ cmd: "nav_cancel" })}>
              停止导航
            </button>
            <button
              type="button"
              className="btn"
              onClick={() => void sendCommand({ cmd: "robot_mode", mode: mapping ? "nav" : "mapping" })}
            >
              {mapping ? "切到导航模式" : "切到建图模式"}
            </button>
          </div>
          {notice && <p className="note">{notice}</p>}
        </Panel>

        <Panel title="语义地标" extra={<span>{landmarks.length}</span>} fill scroll>
          {landmarks.length === 0 ? (
            <div className="empty">
              暂无地标
              <br />
              在「自由探索」页记录物体或地点
            </div>
          ) : (
            <div className="lm-list">
              {landmarks.map((lm, idx) => (
                <div key={lm.id} className="lm-item">
                  <span className="lm-index">{idx + 1}</span>
                  <div className="lm-main">
                    <span className="lm-name">{lm.name}</span>
                    <span className="lm-meta">
                      {lm.x.toFixed(2)}, {lm.y.toFixed(2)} · {SOURCE_LABEL[lm.source] ?? lm.source}
                    </span>
                  </div>
                  <div className="lm-actions">
                    <button type="button" className="btn btn-sm" onClick={() => void sendGoal(lm.x, lm.y, lm.yaw, lm.name)}>
                      前往
                    </button>
                    <button type="button" className="btn btn-sm btn-ghost" onClick={() => void deleteSemantic(lm.id)}>
                      删除
                    </button>
                  </div>
                </div>
              ))}
            </div>
          )}
        </Panel>

        <Panel
          title="地图存档"
          extra={
            <button type="button" className="btn btn-sm btn-ghost" onClick={() => void useLiveMap()}>
              使用实时地图
            </button>
          }
        >
          <div className="btn-row">
            <input
              type="text"
              className="input"
              value={bundleName}
              onChange={(e) => setBundleName(e.target.value)}
              placeholder="存档名称"
              style={{ flex: 1 }}
            />
            <button type="button" className="btn btn-primary" style={{ flex: "0 0 auto" }} onClick={() => void saveBundle()}>
              保存
            </button>
          </div>
          {savedMaps.length > 0 && (
            <div className="chip-list">
              {savedMaps.map((m) => (
                <button key={m.name} type="button" className="btn btn-sm" onClick={() => void loadBundle(m.name)}>
                  {m.name}
                  <span className="muted mono">{m.landmark_count}</span>
                </button>
              ))}
            </div>
          )}
        </Panel>
      </aside>
    </div>
  );
};
