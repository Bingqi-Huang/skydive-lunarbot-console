import React from "react";
import type { PageId, TelemetryFrame } from "../types";

interface TopBarProps {
  page: PageId;
  onSelectPage: (page: PageId) => void;
  wsConnected: boolean;
  telemetry: TelemetryFrame | null;
  hasEstopAlert?: boolean;
  teleopBusy?: boolean;
  onToggleTeleop?: (enable: boolean) => void;
  onEngageEStop: () => void;
  onReleaseEStop: () => void;
}

const TABS: { id: PageId; label: string }[] = [
  { id: "explore", label: "自由探索" },
  { id: "manipulate", label: "双臂操作" },
  { id: "navigate", label: "地图导航" },
  { id: "interact", label: "语音交互" },
];

const STATE_LABEL: Record<string, string> = {
  READY: "就绪",
  BUSY: "执行中",
  ESTOP: "急停",
  ERROR: "异常",
};

export const TopBar: React.FC<TopBarProps> = ({
  page,
  onSelectPage,
  wsConnected,
  telemetry,
  hasEstopAlert = false,
  teleopBusy = false,
  onToggleTeleop,
  onEngageEStop,
  onReleaseEStop,
}) => {
  const online = wsConnected && (telemetry?.connected ?? false);
  const estop = telemetry?.safety.estop_active ?? false;
  const actionState = telemetry?.action_state ?? (online ? "READY" : "ERROR");
  const teleop = telemetry?.teleop;
  const teleopActive = Boolean(teleop?.active);
  const leaderOnline = Boolean(teleop?.leader_online);

  return (
    <header className="topbar">
      <div className="topbar-left">
        <div className="brand">
          <span className="brand-mark" aria-hidden="true" />
          LunarBot
        </div>
        <nav className="tabs" aria-label="页面">
          {TABS.map((t, i) => (
            <button
              key={t.id}
              type="button"
              className={`tab ${page === t.id ? "active" : ""}`}
              onClick={() => onSelectPage(t.id)}
            >
              <span className="tab-index">{i + 1}</span>
              {t.label}
            </button>
          ))}
        </nav>
      </div>

      <div className="topbar-right">
        <span className="summary" title={telemetry?.last_action_summary ?? ""}>
          {telemetry?.last_action_summary ?? "正在连接机器人…"}
        </span>
        <span className="vr" />
        <span className="status">
          <span className={`dot dot-${actionState.toLowerCase()}`} />
          <strong>{STATE_LABEL[actionState] ?? actionState}</strong>
        </span>
        <span className="status">
          <span className={`dot ${online ? "dot-ready" : ""}`} />
          {online ? "已连接" : "未连接"}
        </span>
        {telemetry && <span className="status mono">{telemetry.battery_pct.toFixed(0)}%</span>}
        {onToggleTeleop && (
          <button
            type="button"
            className={`btn-teleop-top ${teleopActive ? "active" : ""} ${leaderOnline ? "leader-online" : ""}`}
            disabled={teleopBusy || (!teleopActive && (estop || !online))}
            title={
              teleopActive
                ? "当前由主臂遥操电脑控制双臂，点击安全切回控制台（双臂原地保持，零掉臂）"
                : leaderOnline
                  ? `主臂遥操电脑 (${teleop?.leader_host ?? "192.168.1.149"}) 在线，点击切入双臂遥操`
                  : `点击切入双臂遥操（等待主臂遥操电脑 ${teleop?.leader_host ?? "192.168.1.149"} 信号）`
            }
            onClick={() => onToggleTeleop(!teleopActive)}
          >
            <span className={`dot ${teleopActive ? "dot-teleop" : leaderOnline ? "dot-ready" : ""}`} />
            {teleopBusy ? "切换中…" : teleopActive ? "遥操中 · 切回控制台" : "主臂遥操"}
          </button>
        )}
        {estop ? (
          <button
            type="button"
            className={`btn-release ${hasEstopAlert ? "has-alert" : ""}`}
            onClick={onReleaseEStop}
          >
            解除急停
          </button>
        ) : (
          <button
            type="button"
            className={`btn-estop ${hasEstopAlert ? "has-alert" : ""}`}
            onClick={onEngageEStop}
          >
            急停
            <kbd>Space</kbd>
          </button>
        )}
      </div>
    </header>
  );
};
