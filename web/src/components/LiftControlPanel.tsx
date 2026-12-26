import React, { useCallback, useEffect, useRef, useState } from "react";
import type { ActionReceipt, TelemetryFrame } from "../types";
import { Panel, Segmented } from "./ui";

export type LiftSide = "both" | "left" | "right";

interface LiftControlPanelProps {
  telemetry: TelemetryFrame | null;
  sendCommand: (payload: Record<string, unknown>) => Promise<ActionReceipt>;
  variant?: "wide" | "compact";
  showDualArmShortcuts?: boolean;
}

export const LiftControlPanel: React.FC<LiftControlPanelProps> = ({
  telemetry,
  sendCommand,
  variant = "wide",
  showDualArmShortcuts = false,
}) => {
  const [liftStep, setLiftStep] = useState(0.05);
  const [liftSide, setLiftSide] = useState<LiftSide>("both");
  const [dragCm, setDragCm] = useState<number | null>(null);
  const [rejectMsg, setRejectMsg] = useState<string | null>(null);
  const rejectTimerRef = useRef<number | null>(null);

  useEffect(() => {
    return () => {
      if (rejectTimerRef.current !== null) window.clearTimeout(rejectTimerRef.current);
    };
  }, []);

  const estopDisabled = telemetry?.action_state === "ESTOP";
  const armsLockedByTeleop = Boolean(telemetry?.teleop?.active);
  const armShortcutDisabled = estopDisabled || armsLockedByTeleop;
  const send = useCallback(
    (payload: Record<string, unknown>) => {
      void sendCommand(payload).then((rec) => {
        if (!rec.ok) {
          setRejectMsg(rec.message || "升降指令被拒绝");
          if (rejectTimerRef.current !== null) window.clearTimeout(rejectTimerRef.current);
          rejectTimerRef.current = window.setTimeout(() => setRejectMsg(null), 5000);
        } else {
          setRejectMsg(null);
        }
      });
    },
    [sendCommand]
  );

  const lift = telemetry?.lift;
  const minCm = Math.round((lift?.min_m ?? 0) * 100);
  const maxCm = Math.round((lift?.max_m ?? 0.69) * 100);

  const leftM = lift?.left?.height_m ?? lift?.height_m ?? 0;
  const rightM = lift?.right?.height_m ?? lift?.height_m ?? 0;
  const avgM = lift?.height_m ?? (leftM + rightM) / 2;

  const selectedM = liftSide === "left" ? leftM : liftSide === "right" ? rightM : avgM;
  const sliderCm = dragCm !== null ? dragCm : Number((selectedM * 100).toFixed(1));

  const leftHeightCm = lift ? (leftM * 100).toFixed(1) : "—";
  const rightHeightCm = lift ? (rightM * 100).toFixed(1) : "—";

  const liftOnline = lift?.online ?? true;
  const liftInit = lift?.initialized ?? true;
  const liftFault = Boolean(lift?.left?.fault || lift?.right?.fault);
  const liftDanger = Boolean(lift && (!liftOnline || liftFault));

  const bothFolded =
    telemetry?.left_arm.posture_state === "folded" && telemetry?.right_arm.posture_state === "folded";

  let liftPillClass = "lift-pill";
  let liftPillText = "—";
  if (lift) {
    if (!liftOnline || liftFault) {
      liftPillClass = "lift-pill lift-pill-danger";
      liftPillText = !liftOnline ? (liftFault ? "离线/故障" : "离线") : "故障";
    } else if (!liftInit) {
      liftPillClass = "lift-pill lift-pill-warn";
      liftPillText = lift.moving ? "回零中" : "待回零";
    } else {
      liftPillClass = "lift-pill lift-pill-ok";
      liftPillText = lift.moving ? "运行中" : "就绪";
    }
  }

  const commitSlider = (cmValue: number) => {
    setDragCm(null);
    const clampedM = Math.max(lift?.min_m ?? 0, Math.min(lift?.max_m ?? 0.69, cmValue / 100));
    send({
      cmd: "lift",
      mode: "target",
      side: liftSide,
      target_m: Number(clampedM.toFixed(3)),
    });
  };

  if (variant === "compact") {
    return (
      <Panel
        title="双升降柱"
        extra={
          <div className="lift-compact-extra">
            <span className="mono lift-compact-val">
              {lift ? `${(avgM * 100).toFixed(1)} cm` : "—"}
            </span>
            <span className={liftPillClass}>{liftPillText}</span>
          </div>
        }
        className="lift-panel lift-panel-compact"
      >
        <div className="lift-compact-meta">
          <span className="lift-axes-meta mono">
            左 {leftHeightCm} · 右 {rightHeightCm} cm
          </span>
          <div className="lift-seg-side">
            <Segmented<LiftSide>
              options={[
                { value: "both", label: "双柱" },
                { value: "left", label: "左" },
                { value: "right", label: "右" },
              ]}
              value={liftSide}
              onChange={(v) => {
                setDragCm(null);
                setLiftSide(v);
              }}
            />
          </div>
        </div>

        <div className="lift-slider-row">
          <span className="lift-slider-end mono">{minCm}</span>
          <input
            type="range"
            className="lift-slider"
            min={minCm}
            max={maxCm}
            step={0.5}
            disabled={estopDisabled}
            value={sliderCm}
            aria-label="升降目标高度 (cm)"
            onChange={(e) => setDragCm(Number(e.target.value))}
            onPointerUp={(e) => commitSlider(Number((e.target as HTMLInputElement).value))}
            onKeyUp={(e) => {
              if (["ArrowLeft", "ArrowRight", "ArrowUp", "ArrowDown", "Home", "End"].includes(e.key)) {
                commitSlider(Number((e.target as HTMLInputElement).value));
              }
            }}
          />
          <span className="lift-slider-end mono">{maxCm} cm</span>
        </div>

        <div className="lift-row">
          <div className="lift-group">
            <button
              type="button"
              className="btn btn-z btn-xs btn-emph"
              disabled={estopDisabled}
              onClick={() => send({ cmd: "lift", mode: "step", side: liftSide, delta_m: 0.05 })}
            >
              +5 cm
            </button>
            <button
              type="button"
              className="btn btn-z btn-xs btn-emph"
              disabled={estopDisabled}
              onClick={() => send({ cmd: "lift", mode: "step", side: liftSide, delta_m: -0.05 })}
            >
              -5 cm
            </button>
          </div>
          <div className="lift-group">
            <button
              type="button"
              className="btn btn-xs"
              disabled={estopDisabled}
              onClick={() => send({ cmd: "lift", mode: "preset", side: liftSide, preset: "travel" })}
            >
              最低
            </button>
            <button
              type="button"
              className="btn btn-xs"
              disabled={estopDisabled}
              onClick={() => send({ cmd: "lift", mode: "preset", side: liftSide, preset: "table" })}
            >
              桌面
            </button>
            <button
              type="button"
              className="btn btn-xs"
              disabled={estopDisabled}
              onClick={() => send({ cmd: "lift", mode: "preset", side: liftSide, preset: "high" })}
            >
              高位
            </button>
            <button
              type="button"
              className="btn btn-soft btn-xs btn-emph"
              disabled={estopDisabled}
              title="驱动所选升降柱向下触底回零（0 cm 与三维模型机械下限 1:1 对齐）"
              onClick={() => send({ cmd: "lift", mode: "rezero", side: liftSide })}
            >
              回零
            </button>
          </div>
        </div>

        {(rejectMsg || lift?.warning) && (
          <p className={`lift-warning ${rejectMsg || liftDanger ? "danger" : ""}`} title={rejectMsg || lift?.warning || ""}>
            {rejectMsg || lift?.warning}
          </p>
        )}
      </Panel>
    );
  }

  return (
    <Panel className="lift-panel">
      <div className="lift-header">
        <div className="lift-readout">
          <span>
            <span className="label">升降</span>
            <span className="big">{lift ? sliderCm.toFixed(1) : "—"}</span>
            <span className="label"> cm</span>
          </span>
          <span className="lift-axes-meta mono">
            左 {leftHeightCm} · 右 {rightHeightCm} cm
          </span>
          <span className={liftPillClass}>{liftPillText}</span>
        </div>
        {showDualArmShortcuts && (
          <div className="lift-header-right">
            <span className="lift-gap">
              <span className="label">双臂间距</span>
              <span className={`mono ${telemetry?.safety.gap_warn ? "tone-danger" : ""}`}>
                {telemetry ? `${(telemetry.safety.dual_arm_gap_m * 100).toFixed(1)} cm` : "—"}
              </span>
            </span>
            <div className="lift-dual-arm-btns">
              <button
                type="button"
                className={`btn btn-xs btn-emph ${bothFolded ? "btn-primary" : "btn-soft"}`}
                disabled={armShortcutDisabled}
                title={armsLockedByTeleop ? "主臂遥操接管中，切回控制台后可用" : "双臂同步展开至工作位"}
                onClick={() => send({ cmd: "arm_preset", arm: "both", preset: "ready" })}
              >
                双臂展开
              </button>
              <button
                type="button"
                className="btn btn-soft btn-xs btn-emph"
                disabled={armShortcutDisabled}
                title={
                  armsLockedByTeleop
                    ? "主臂遥操接管中，切回控制台后可用"
                    : "双臂同步移动至桌面俯视预抓取姿态（夹爪垂直向下，便于直接抓取桌面目标）"
                }
                onClick={() => send({ cmd: "arm_preset", arm: "both", preset: "top_down" })}
              >
                双臂桌面预抓
              </button>
              <button
                type="button"
                className="btn btn-xs btn-emph"
                disabled={armShortcutDisabled}
                title={armsLockedByTeleop ? "主臂遥操接管中，切回控制台后可用" : "双臂折叠收纳"}
                onClick={() => send({ cmd: "arm_preset", arm: "both", preset: "fold" })}
              >
                双臂折叠
              </button>
            </div>
          </div>
        )}
      </div>

      <div className="lift-slider-row">
        <span className="lift-slider-end mono">{minCm} cm</span>
        <input
          type="range"
          className="lift-slider"
          min={minCm}
          max={maxCm}
          step={0.5}
          disabled={estopDisabled}
          value={sliderCm}
          aria-label="升降目标高度 (cm)"
          onChange={(e) => setDragCm(Number(e.target.value))}
          onPointerUp={(e) => commitSlider(Number((e.target as HTMLInputElement).value))}
          onKeyUp={(e) => {
            if (["ArrowLeft", "ArrowRight", "ArrowUp", "ArrowDown", "Home", "End"].includes(e.key)) {
              commitSlider(Number((e.target as HTMLInputElement).value));
            }
          }}
        />
        <span className="lift-slider-end mono">{maxCm} cm</span>
      </div>

      <div className="lift-row">
        <div className="lift-group">
          <div className="lift-seg-side">
            <Segmented<LiftSide>
              options={[
                { value: "both", label: "双柱" },
                { value: "left", label: "左" },
                { value: "right", label: "右" },
              ]}
              value={liftSide}
              onChange={(v) => {
                setDragCm(null);
                setLiftSide(v);
              }}
            />
          </div>
          <div className="lift-seg-step">
            <Segmented<number>
              options={[0.02, 0.05, 0.1].map((v) => ({ value: v, label: `${(v * 100).toFixed(0)} cm` }))}
              value={liftStep}
              onChange={setLiftStep}
            />
          </div>
          <button
            type="button"
            className="btn btn-z btn-xs btn-emph"
            disabled={estopDisabled}
            onClick={() => send({ cmd: "lift", mode: "step", side: liftSide, delta_m: liftStep })}
          >
            升高
          </button>
          <button
            type="button"
            className="btn btn-z btn-xs btn-emph"
            disabled={estopDisabled}
            onClick={() => send({ cmd: "lift", mode: "step", side: liftSide, delta_m: -liftStep })}
          >
            降低
          </button>
        </div>

        <div className="lift-group">
          <button
            type="button"
            className="btn btn-xs"
            disabled={estopDisabled}
            onClick={() => send({ cmd: "lift", mode: "preset", side: liftSide, preset: "travel" })}
          >
            最低
          </button>
          <button
            type="button"
            className="btn btn-xs"
            disabled={estopDisabled}
            onClick={() => send({ cmd: "lift", mode: "preset", side: liftSide, preset: "table" })}
          >
            桌面
          </button>
          <button
            type="button"
            className="btn btn-xs"
            disabled={estopDisabled}
            onClick={() => send({ cmd: "lift", mode: "preset", side: liftSide, preset: "high" })}
          >
            高位
          </button>
          <button
            type="button"
            className="btn btn-soft btn-xs btn-emph"
            disabled={estopDisabled}
            title="驱动所选升降柱向下触底回零（0 cm 与三维模型机械下限 1:1 对齐）"
            onClick={() => send({ cmd: "lift", mode: "rezero", side: liftSide })}
          >
            回零
          </button>
          <button
            type="button"
            className="btn btn-lift-stop btn-xs btn-emph"
            disabled={!telemetry}
            title="立即软件停止升降柱运动或取消回零"
            onClick={() => send({ cmd: "lift", mode: "stop", side: liftSide })}
          >
            停柱
          </button>
        </div>
      </div>

      {(rejectMsg || lift?.warning) && (
        <p className={`lift-warning ${rejectMsg || liftDanger ? "danger" : ""}`} title={rejectMsg || lift?.warning || ""}>
          {rejectMsg || lift?.warning}
        </p>
      )}
    </Panel>
  );
};
