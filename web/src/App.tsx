import { useEffect, useState } from "react";
import { TopBar } from "./components/TopBar";
import { ExplorePage } from "./pages/ExplorePage";
import { InteractionPage } from "./pages/InteractionPage";
import { ManipulationPage } from "./pages/ManipulationPage";
import { NavigationPage } from "./pages/NavigationPage";
import { useRobotConsole } from "./store/robotStore";
import type { PageId } from "./types";

export default function App() {
  const [page, setPage] = useState<PageId>("explore");
  const client = useRobotConsole();
  const { engageEStop } = client;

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

  return (
    <div className="app-shell">
      <TopBar
        page={page}
        onSelectPage={setPage}
        wsConnected={client.wsConnected}
        telemetry={client.telemetry}
        hasEstopAlert={Boolean(client.estopAlert)}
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

      <main className="main-area">
        {page === "explore" && <ExplorePage client={client} />}
        {page === "manipulate" && <ManipulationPage client={client} />}
        {page === "navigate" && <NavigationPage client={client} />}
        {page === "interact" && <InteractionPage />}
      </main>
    </div>
  );
}
