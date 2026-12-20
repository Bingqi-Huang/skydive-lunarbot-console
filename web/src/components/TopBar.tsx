import React from "react";
import type { PageId, TelemetryFrame } from "../types";

interface TopBarProps {
  page: PageId;
  onSelectPage: (page: PageId) => void;
  wsConnected: boolean;
  telemetry: TelemetryFrame | null;
  hasEstopAlert?: boolean;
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
  onEngageEStop,
  onReleaseEStop,
}) => {
  const online = wsConnected && (telemetry?.connected ?? false);
  const estop = telemetry?.safety.estop_active ?? false;
  const actionState = telemetry?.action_state ?? (online ? "READY" : "ERROR");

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
