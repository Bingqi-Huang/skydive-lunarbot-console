import React, { useCallback, useEffect, useState } from "react";
import { CameraPanel } from "../components/CameraPanel";
import { MapCanvas } from "../components/MapCanvas";
import { KV, Panel, Segmented } from "../components/ui";
import type { RobotConsoleClient } from "../store/robotStore";
import type { RemoteMapInfo, SavedMapSummary } from "../types";

interface NavigationPageProps {
  client: RobotConsoleClient;
}

type ClickMode = "go" | "confirm" | "init_pose";

const NAV_LABEL: Record<string, string> = {
  idle: "空闲",
  navigating: "导航中",
  arrived: "已到达",
  stuck: "受阻",
  canceled: "已取消",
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
    listRemoteMaps,
    selectRemoteMap,
    setInitialPose,
  } = client;

  const [clickMode, setClickMode] = useState<ClickMode>("go");
  const [pending, setPending] = useState<{ x: number; y: number } | null>(null);
  const [bundleName, setBundleName] = useState("lab_map");
  const [savedMaps, setSavedMaps] = useState<SavedMapSummary[]>([]);
  const [remoteMaps, setRemoteMaps] = useState<RemoteMapInfo[]>([]);
  const [remoteBusy, setRemoteBusy] = useState(false);
  const [notice, setNotice] = useState("");

  const refreshRemoteMaps = useCallback(async () => {
    setRemoteBusy(true);
    try {
      setRemoteMaps(await listRemoteMaps());
    } finally {
      setRemoteBusy(false);
    }
  }, [listRemoteMaps]);

  useEffect(() => {
    void listSavedMaps().then(setSavedMaps);
    void refreshRemoteMaps();
  }, [listSavedMaps, refreshRemoteMaps]);

  const sendGoal = async (x: number, y: number, yaw = 0, label?: string) => {
    const receipt = await sendCommand({ cmd: "nav_goal", x, y, yaw, label });
    setNotice(receipt.message);
    setPending(null);
  };

  const onMapClick = (x: number, y: number) => {
    if (clickMode === "init_pose") {
      const yaw = telemetry?.base.pose.yaw ?? 0;
      void setInitialPose(x, y, yaw).then((receipt) => {
        setNotice(receipt.message);
      });
      return;
    }
    if (clickMode === "go") {
      void sendGoal(x, y, 0, `(${x.toFixed(1)}, ${y.toFixed(1)})`);
    } else {
      setPending({ x, y });
    }
  };

  const handleSelectRemoteMap = async (name: string, startNav: boolean) => {
    setRemoteBusy(true);
    try {
      const res = await selectRemoteMap(name, startNav);
      setNotice(res.message || (res.ok ? `已加载「${name}」` : "加载失败"));
    } catch (err) {
      setNotice(`加载失败：${String(err)}`);
    } finally {
      setRemoteBusy(false);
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
  const localizationLost = Boolean(nav?.localization_lost);

  return (
    <div className="layout layout-nav">
      <Panel
        title="地图"
        extra={
          <Segmented<ClickMode>
            options={[
              { value: "go", label: "点击即出发" },
              { value: "confirm", label: "选点后确认" },
              { value: "init_pose", label: "设初始位姿" },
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
        {localizationLost && (
          <div className="loc-lost-banner">
            <span className="dot dot-stuck" />
            <span>定位丢失，请在地图上点击机器人当前位置重设初始位姿。</span>
            {clickMode !== "init_pose" && (
              <button type="button" className="btn btn-xs btn-soft" onClick={() => setClickMode("init_pose")}>
                切到设初始位姿
              </button>
            )}
          </div>
        )}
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
        {clickMode === "init_pose" && (
          <div className="pending-bar">
            <span>
              重定位模式：点击地图下发初始位姿（航向沿用当前{" "}
              <span className="mono">{pose ? `${((pose.yaw * 180) / Math.PI).toFixed(0)}°` : "0°"}</span>）
            </span>
            <button type="button" className="btn btn-xs btn-ghost" onClick={() => setClickMode("go")}>
              完成
            </button>
          </div>
        )}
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
        <CameraPanel
          cameraId="navis_front"
          title="底盘前视相机"
          subtitle="Navis · 低位避障"
          showDepthToggle
          className="nav-cam-panel"
        />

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
            <KV label="当前地图" value={nav?.active_map_name || (mapping ? "实时探索图" : "—")} />
            <KV label="目标" value={nav?.goal_label ?? "—"} />
            <KV label="剩余距离" value={nav ? `${nav.remaining_distance_m.toFixed(2)} m` : "—"} />
            <KV label="工作模式" value={mapping ? "建图" : "定位导航"} />
            {nav?.navis_status_text && <KV label="Navis 状态" value={nav.navis_status_text} />}
          </div>
          <div className="btn-row">
            <button
              type="button"
              className={`btn btn-emph ${nav?.status === "navigating" ? "btn-lift-stop" : ""}`}
              onClick={() => void sendCommand({ cmd: "nav_cancel" })}
            >
              停止导航
            </button>
            <button
              type="button"
              className="btn btn-soft btn-emph"
              onClick={() => void sendCommand({ cmd: "robot_mode", mode: mapping ? "nav" : "mapping" })}
            >
              {mapping ? "切到导航模式" : "切到建图模式"}
            </button>
          </div>
          {notice && <p className="note">{notice}</p>}
        </Panel>

        <Panel
          title="Navis 机载地图"
          extra={
            <button
              type="button"
              className="btn btn-xs"
              disabled={remoteBusy}
              onClick={() => void refreshRemoteMaps()}
            >
              {remoteBusy ? "刷新中" : "刷新"}
            </button>
          }
        >
          {remoteMaps.length === 0 ? (
            <div className="empty-compact">暂未读取到 Navis 机载地图</div>
          ) : (
            <div className="remote-map-list">
              {remoteMaps.map((m) => {
                const isActive = nav?.active_map_name === m.name;
                return (
                  <div key={`${m.id}-${m.name}`} className={`remote-map-item ${isActive ? "active" : ""}`}>
                    <div className="remote-map-main">
                      <span className="remote-map-name">
                        {m.name}
                        {isActive && <span className="map-badge map-badge-live">当前</span>}
                      </span>
                      <span className="lm-meta">
                        {m.map_time || "机载地图"}
                        {m.tasks.length > 0 ? ` · ${m.tasks.length} 任务` : ""}
                      </span>
                    </div>
                    <div className="lm-actions">
                      <button
                        type="button"
                        className="btn btn-xs btn-emph"
                        disabled={remoteBusy}
                        onClick={() => void handleSelectRemoteMap(m.name, false)}
                      >
                        加载
                      </button>
                      <button
                        type="button"
                        className="btn btn-xs btn-primary btn-emph"
                        disabled={remoteBusy}
                        onClick={() => void handleSelectRemoteMap(m.name, true)}
                      >
                        导航
                      </button>
                    </div>
                  </div>
                );
              })}
            </div>
          )}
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
                      {lm.x.toFixed(2)}, {lm.y.toFixed(2)}
                      {lm.note ? ` · ${lm.note}` : ""}
                    </span>
                  </div>
                  <div className="lm-actions">
                    <button
                      type="button"
                      className="btn btn-sm btn-soft btn-emph"
                      onClick={() => void sendGoal(lm.x, lm.y, lm.yaw, lm.name)}
                    >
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

        <details className="disclosure disclosure-panel">
          <summary>
            <span className="disclosure-title">地图存档</span>
            <span className="disclosure-meta mono">
              {savedMaps.length > 0 ? `${savedMaps.length} 份本地存档` : "本地存档"}
            </span>
          </summary>
          <div className="disclosure-body">
            <div className="btn-row">
              <input
                type="text"
                className="input"
                value={bundleName}
                onChange={(e) => setBundleName(e.target.value)}
                placeholder="存档名称"
                style={{ flex: 1 }}
              />
              <button
                type="button"
                className="btn btn-primary btn-emph"
                style={{ flex: "0 0 auto" }}
                onClick={() => void saveBundle()}
              >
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
            <button type="button" className="btn btn-sm btn-block" onClick={() => void useLiveMap()}>
              切换回实时地图
            </button>
          </div>
        </details>
      </aside>
    </div>
  );
};
