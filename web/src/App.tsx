import { useCallback, useEffect, useState } from "react";
import { TopBar } from "./components/TopBar";
import { ExplorePage } from "./pages/ExplorePage";
import { InteractionPage } from "./pages/InteractionPage";
import { ManipulationPage } from "./pages/ManipulationPage";
import { NavigationPage } from "./pages/NavigationPage";
import { useRobotConsole } from "./store/robotStore";
import type { PageId, TeleopPhase } from "./types";

const TELEOP_PHASE_LABEL: Record<TeleopPhase, string> = {
  idle: "空闲",
  starting: "启动中",
  ready: "待轻动主臂",
  arming: "接管中",
  aligning: "5% 慢速对齐",
  active: "跟随中",
  high_follow: "高跟随 (0xAD)",
  hold: "原地保持",
  error: "异常",
};

export default function App() {
  const [page, setPage] = useState<PageId>("explore");
  const [teleopBusy, setTeleopBusy] = useState(false);
  const [teleopBannerErr, setTeleopBannerErr] = useState<string | null>(null);
  const client = useRobotConsole();
  const { engageEStop, sendCommand } = client;

  const handleToggleTeleop = useCallback(
    async (enable: boolean) => {
      setTeleopBusy(true);
      setTeleopBannerErr(null);
      try {
        const rec = await sendCommand({
          cmd: "arm_teleop",
          enable,
          arms: "both",
          high_follow: true,
          slow_align: true,
        });
        if (!rec.ok) {
          setTeleopBannerErr(rec.message || "切换主臂遥操失败");
        }
      } catch (err) {
        setTeleopBannerErr(err instanceof Error ? err.message : "切换主臂遥操失败");
      } finally {
        setTeleopBusy(false);
      }
    },
    [sendCommand]
  );

  // Global Space = emergency stop (ignored while typing).
  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      if (e.code !== "Space") return;
      const target = e.target as HTMLElement | null;
      if (target && ["INPUT", "TEXTAREA", "SELECT", "BUTTON"].includes(target.tagName)) return;
      e.preventDefault();
      void engageEStop("spacebar");
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [engageEStop]);

  const teleop = client.telemetry?.teleop;
  const leftPhase = teleop ? (TELEOP_PHASE_LABEL[teleop.left.phase] ?? teleop.left.phase) : "";
  const rightPhase = teleop ? (TELEOP_PHASE_LABEL[teleop.right.phase] ?? teleop.right.phase) : "";

  return (
    <div className="app-shell">
      <TopBar
        page={page}
        onSelectPage={setPage}
        wsConnected={client.wsConnected}
        telemetry={client.telemetry}
        hasEstopAlert={Boolean(client.estopAlert)}
        teleopBusy={teleopBusy}
        onToggleTeleop={(enable) => void handleToggleTeleop(enable)}
        onEngageEStop={() => void client.engageEStop("topbar")}
        onReleaseEStop={() => void client.releaseEStop()}
      />

      {(client.estopAlert || client.telemetry?.safety.estop_active) && (
        <div
          className={`estop-banner ${client.estopAlert ? "estop-banner-alert" : ""}`}
          role={client.estopAlert ? "alert" : "status"}
        >
          <div className="estop-banner-main">
            <span className="dot dot-estop" />
            <div className="estop-banner-text">
              {client.estopAlert ? (
                <>
                  <strong>{client.estopAlert}</strong>
                  {client.telemetry?.safety.estop_active && (
                    <span className="estop-banner-sub">
                      当前仍处于急停状态，排除故障并确认安全后再点击右上角「解除急停」。
                    </span>
                  )}
                </>
              ) : (
                <span>急停已触发，底盘与双臂运动已切断。确认周围安全后，点击右上角「解除急停」。</span>
              )}
            </div>
          </div>
          {client.estopAlert && (
            <button
              type="button"
              className="btn btn-xs btn-estop-dismiss"
              onClick={client.clearEStopAlert}
            >
              关闭
            </button>
          )}
        </div>
      )}

      {(teleop?.active || teleopBannerErr) && (
        <div className={`teleop-banner ${teleopBannerErr && !teleop?.active ? "teleop-banner-error" : ""}`} role="status">
          <div className="teleop-banner-main">
            <span className={`dot ${teleop?.active ? "dot-teleop" : "dot-error"}`} />
            {teleop?.active ? (
              <span>
                <strong>主臂遥操接管双臂中</strong>（主臂遥操电脑 {teleop.leader_host}）· 左臂：{leftPhase} · 右臂：{rightPhase} ·
                底盘、双升降柱、3 路相机与导航照常可用
              </span>
            ) : (
              <span>{teleopBannerErr}</span>
            )}
          </div>
          <div className="teleop-banner-actions">
            {teleop?.active ? (
              <button
                type="button"
                className="btn btn-xs btn-primary btn-emph"
                disabled={teleopBusy}
                onClick={() => void handleToggleTeleop(false)}
              >
                {teleopBusy ? "切回中…" : "切回控制台（零掉臂保持）"}
              </button>
            ) : (
              <button type="button" className="btn btn-xs" onClick={() => setTeleopBannerErr(null)}>
                关闭
              </button>
            )}
          </div>
        </div>
      )}

      <main className="main-area">
        {page === "explore" && <ExplorePage client={client} />}
        {page === "manipulate" && <ManipulationPage client={client} />}
        {page === "navigate" && <NavigationPage client={client} />}
        {page === "interact" && <InteractionPage />}
      </main>
    </div>
  );
}
