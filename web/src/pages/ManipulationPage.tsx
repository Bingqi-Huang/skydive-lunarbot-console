import React, { Suspense, lazy, useCallback, useEffect, useRef, useState } from "react";
import {
  ArmTrackpadControl,
  type ArmDeltaVec,
  type ArmRefFrame,
  type ArmTwistVec,
} from "../components/ArmTrackpadControl";
import { CameraPanel } from "../components/CameraPanel";
import { LiftControlPanel } from "../components/LiftControlPanel";
import { Field, KV, Panel, Segmented } from "../components/ui";
import type { RobotConsoleClient } from "../store/robotStore";
import type { ActionReceipt, ArmState, TeleopArmState, TeleopPhase } from "../types";

const RobotViewport3D = lazy(() =>
  import("../components/RobotViewport3D").then((m) => ({ default: m.RobotViewport3D }))
);

interface ManipulationPageProps {
  client: RobotConsoleClient;
}

type Preset =
  | "ready"
  | "fold"
  | "home"
  | "stow"
  | "top_down"
  | "lift_test"
  | "look_forward"
  | "look_inward"
  | "look_outward";
type KeyboardArmTarget = "off" | "left" | "right";
type TwistAxis = "fx" | "bx" | "ly" | "ry" | "uz" | "dz" | "yw_p" | "yw_n" | "pt_u" | "pt_d" | "rl_p" | "rl_n";

const ARM_FRAME_OPTIONS: { value: ArmRefFrame; label: string }[] = [
  { value: "base", label: "基座系 Base" },
  { value: "tool", label: "指尖系 Tool" },
];

const ARM_STEP_LIN_OPTIONS = [
  { value: 0.01, label: "1 cm" },
  { value: 0.03, label: "3 cm" },
  { value: 0.05, label: "5 cm" },
];

const ARM_STEP_ROT_OPTIONS = [
  { value: 5, label: "5°" },
  { value: 15, label: "15°" },
];

const ARM_SPEED_TIERS = [
  { value: 0, label: "慢 70", lin: 0.070, rot: 0.35 },
  { value: 1, label: "中 120", lin: 0.120, rot: 0.55 },
  { value: 2, label: "快 180", lin: 0.180, rot: 0.80 },
];

const GRIPPER_FORCE_OPTIONS = [
  { value: 0.6, label: "轻 0.6N" },
  { value: 1.2, label: "中 1.2N" },
  { value: 2.2, label: "强 2.2N" },
];

const GRIPPER_STATE_META: Record<string, { label: string; cls: string }> = {
  open: { label: "已张开", cls: "lift-pill" },
  closing: { label: "闭合中", cls: "lift-pill lift-pill-warn" },
  holding: { label: "已夹持", cls: "lift-pill lift-pill-ok" },
  closed_empty: { label: "空合", cls: "lift-pill" },
  positioning: { label: "定位", cls: "lift-pill" },
};

const TELEOP_PHASE_META: Record<TeleopPhase, { label: string; cls: string }> = {
  idle: { label: "空闲", cls: "lift-pill" },
  starting: { label: "启动中", cls: "lift-pill lift-pill-warn" },
  ready: { label: "轻动主臂接管", cls: "lift-pill lift-pill-warn" },
  arming: { label: "接管中", cls: "lift-pill lift-pill-warn" },
  aligning: { label: "平滑对齐中", cls: "lift-pill lift-pill-warn" },
  active: { label: "跟随中", cls: "lift-pill lift-pill-ok" },
  high_follow: { label: "高跟随 0xAD", cls: "lift-pill lift-pill-ok" },
  hold: { label: "原地保持", cls: "lift-pill" },
  error: { label: "异常", cls: "lift-pill lift-pill-danger" },
};

const KEY_TO_AXIS: Record<string, TwistAxis> = {
  w: "fx",
  s: "bx",
  a: "ly",
  d: "ry",
  r: "uz",
  f: "dz",
  q: "yw_p",
  e: "yw_n",
  i: "pt_u",
  k: "pt_d",
  j: "rl_p",
  l: "rl_n",
};

function axesToTwist(axes: Set<TwistAxis>, linSpeed: number, rotSpeed: number): ArmTwistVec {
  const dx = (axes.has("fx") ? 1 : 0) - (axes.has("bx") ? 1 : 0);
  const dy = (axes.has("ly") ? 1 : 0) - (axes.has("ry") ? 1 : 0);
  const dz = (axes.has("uz") ? 1 : 0) - (axes.has("dz") ? 1 : 0);
  const dwx = (axes.has("rl_p") ? 1 : 0) - (axes.has("rl_n") ? 1 : 0);
  const dwy = (axes.has("pt_d") ? 1 : 0) - (axes.has("pt_u") ? 1 : 0);
  const dwz = (axes.has("yw_p") ? 1 : 0) - (axes.has("yw_n") ? 1 : 0);

  const linNorm = Math.hypot(dx, dy, dz) || 1;
  const rotNorm = Math.hypot(dwx, dwy, dwz) || 1;
  return {
    vx: Number(((dx / linNorm) * linSpeed).toFixed(4)),
    vy: Number(((dy / linNorm) * linSpeed).toFixed(4)),
    vz: Number(((dz / linNorm) * linSpeed).toFixed(4)),
    wx: Number(((dwx / rotNorm) * rotSpeed).toFixed(4)),
    wy: Number(((dwy / rotNorm) * rotSpeed).toFixed(4)),
    wz: Number(((dwz / rotNorm) * rotSpeed).toFixed(4)),
  };
}

interface ArmPanelProps {
  side: "left" | "right";
  arm: ArmState | undefined;
  estopDisabled: boolean;
  teleopActive: boolean;
  teleopArm?: TeleopArmState;
  keyboardActive: boolean;
  onToggleKeyboard: () => void;
  sendCommand: (payload: Record<string, unknown>) => Promise<ActionReceipt>;
  sendStream: (payload: Record<string, unknown>) => void;
}

const ArmPanel: React.FC<ArmPanelProps> = ({
  side,
  arm,
  estopDisabled,
  teleopActive,
  teleopArm,
  keyboardActive,
  onToggleKeyboard,
  sendCommand,
  sendStream,
}) => {
  const controlsDisabled = estopDisabled || teleopActive;
  const [refFrame, setRefFrame] = useState<ArmRefFrame>("base");
  const [stepLinM, setStepLinM] = useState(0.03);
  const [stepRotDeg, setStepRotDeg] = useState(15);
  const [tierIdx, setTierIdx] = useState(1);
  const [gripForceN, setGripForceN] = useState(1.2);
  const [rejectMsg, setRejectMsg] = useState<string | null>(null);

  const heldKeysRef = useRef<Set<TwistAxis>>(new Set());
  const kbTimerRef = useRef<number | null>(null);
  const rejectTimerRef = useRef<number | null>(null);

  const refFrameRef = useRef<ArmRefFrame>(refFrame);
  refFrameRef.current = refFrame;
  const tierIdxRef = useRef(tierIdx);
  tierIdxRef.current = tierIdx;
  const estopRef = useRef(controlsDisabled);
  estopRef.current = controlsDisabled;

  const showReject = useCallback((msg: string) => {
    setRejectMsg(msg);
    if (rejectTimerRef.current !== null) {
      window.clearTimeout(rejectTimerRef.current);
    }
    rejectTimerRef.current = window.setTimeout(() => {
      setRejectMsg(null);
      rejectTimerRef.current = null;
    }, 5500);
  }, []);

  const dispatchCommand = useCallback(
    async (payload: Record<string, unknown>) => {
      try {
        const receipt = await sendCommand(payload);
        if (receipt && !receipt.ok) {
          showReject(receipt.message || "指令被安全防护拒绝");
        } else {
          setRejectMsg(null);
        }
      } catch (err) {
        showReject(err instanceof Error ? err.message : "指令发送失败");
      }
    },
    [sendCommand, showReject]
  );

  const emitZeroTwist = useCallback(() => {
    sendStream({
      cmd: "arm_twist",
      arm: side,
      frame: refFrameRef.current,
      vx: 0,
      vy: 0,
      vz: 0,
      wx: 0,
      wy: 0,
      wz: 0,
      duration_s: 0.1,
    });
  }, [sendStream, side]);

  const stopKeyboardStream = useCallback(
    (emitZero: boolean) => {
      if (kbTimerRef.current !== null) {
        window.clearInterval(kbTimerRef.current);
        kbTimerRef.current = null;
      }
      if (emitZero) {
        emitZeroTwist();
      }
    },
    [emitZeroTwist]
  );

  const syncKeyboardStreaming = useCallback(() => {
    if (estopRef.current) {
      heldKeysRef.current.clear();
      stopKeyboardStream(true);
      return;
    }

    const tier = ARM_SPEED_TIERS[tierIdxRef.current] ?? ARM_SPEED_TIERS[1];
    const twist = axesToTwist(heldKeysRef.current, tier.lin, tier.rot);
    const moving =
      Math.abs(twist.vx) > 1e-4 ||
      Math.abs(twist.vy) > 1e-4 ||
      Math.abs(twist.vz) > 1e-4 ||
      Math.abs(twist.wx) > 1e-4 ||
      Math.abs(twist.wy) > 1e-4 ||
      Math.abs(twist.wz) > 1e-4;

    if (!moving) {
      stopKeyboardStream(true);
      return;
    }

    const emit = () => {
      const t = ARM_SPEED_TIERS[tierIdxRef.current] ?? ARM_SPEED_TIERS[1];
      const tw = axesToTwist(heldKeysRef.current, t.lin, t.rot);
      if (
        Math.abs(tw.vx) < 1e-4 &&
        Math.abs(tw.vy) < 1e-4 &&
        Math.abs(tw.vz) < 1e-4 &&
        Math.abs(tw.wx) < 1e-4 &&
        Math.abs(tw.wy) < 1e-4 &&
        Math.abs(tw.wz) < 1e-4
      ) {
        stopKeyboardStream(true);
        return;
      }
      sendStream({
        cmd: "arm_twist",
        arm: side,
        frame: refFrameRef.current,
        ...tw,
        duration_s: 0.22,
      });
    };

    emit();
    if (kbTimerRef.current === null) {
      kbTimerRef.current = window.setInterval(emit, 50);
    }
  }, [sendStream, side, stopKeyboardStream]);

  const releaseKeyboard = useCallback(() => {
    if (heldKeysRef.current.size === 0 && kbTimerRef.current === null) return;
    heldKeysRef.current.clear();
    stopKeyboardStream(true);
  }, [stopKeyboardStream]);

  useEffect(() => {
    if (controlsDisabled) releaseKeyboard();
  }, [controlsDisabled, releaseKeyboard]);

  useEffect(() => {
    const onVis = () => {
      if (document.hidden) releaseKeyboard();
    };
    window.addEventListener("blur", releaseKeyboard);
    document.addEventListener("visibilitychange", onVis);
    return () => {
      window.removeEventListener("blur", releaseKeyboard);
      document.removeEventListener("visibilitychange", onVis);
      if (rejectTimerRef.current !== null) {
        window.clearTimeout(rejectTimerRef.current);
      }
      releaseKeyboard();
    };
  }, [releaseKeyboard]);

  useEffect(() => {
    if (!keyboardActive) {
      releaseKeyboard();
      return;
    }

    const isTyping = (target: EventTarget | null) => {
      const el = target as HTMLElement | null;
      return Boolean(el && ["INPUT", "TEXTAREA", "SELECT"].includes(el.tagName));
    };

    const onKeyDown = (e: KeyboardEvent) => {
      if (isTyping(e.target) || e.repeat) return;
      const ax = KEY_TO_AXIS[e.key.toLowerCase()];
      if (!ax) return;
      e.preventDefault();
      if (!heldKeysRef.current.has(ax)) {
        heldKeysRef.current.add(ax);
        syncKeyboardStreaming();
      }
    };

    const onKeyUp = (e: KeyboardEvent) => {
      const ax = KEY_TO_AXIS[e.key.toLowerCase()];
      if (ax && heldKeysRef.current.delete(ax)) {
        syncKeyboardStreaming();
      }
    };

    window.addEventListener("keydown", onKeyDown);
    window.addEventListener("keyup", onKeyUp);
    return () => {
      window.removeEventListener("keydown", onKeyDown);
      window.removeEventListener("keyup", onKeyUp);
      releaseKeyboard();
    };
  }, [keyboardActive, releaseKeyboard, syncKeyboardStreaming]);

  const handleTrackpadTwist = useCallback(
    (tw: ArmTwistVec) => {
      sendStream({
        cmd: "arm_twist",
        arm: side,
        frame: refFrameRef.current,
        ...tw,
        duration_s: 0.22,
      });
    },
    [sendStream, side]
  );

  const handleTrackpadDelta = useCallback(
    (delta: ArmDeltaVec) => {
      void dispatchCommand({
        cmd: "arm_delta",
        arm: side,
        frame: refFrameRef.current,
        ...delta,
        speed_ratio: 0.5,
      });
    },
    [dispatchCommand, side]
  );

  const preset = (p: Preset) => void dispatchCommand({ cmd: "arm_preset", arm: side, preset: p });
  const grip = (action: "open" | "close") =>
    void dispatchCommand({ cmd: "arm_gripper", arm: side, action, force_n: gripForceN });
  const outSign = side === "left" ? 1 : -1;
  const baseYawDelta = (outwardDeg: number) =>
    void dispatchCommand({ cmd: "arm_base_yaw", arm: side, delta_deg: outwardDeg * outSign });
  const baseYawTarget = (outwardDeg: number) =>
    void dispatchCommand({ cmd: "arm_base_yaw", arm: side, target_deg: outwardDeg * outSign });
  const j1Deg = arm ? Math.round(((arm.joints_rad[0] ?? 0) * 180) / Math.PI) : null;

  const tier = ARM_SPEED_TIERS[tierIdx] ?? ARM_SPEED_TIERS[1];
  const pose = arm?.end_pose;
  const vel = arm?.tcp_vel_base;
  const posture = arm?.posture_state ?? "folded";
  const sMin = arm?.min_singular_value;

  let postureLabel = "折叠态";
  let posturePillClass = "lift-pill lift-pill-warn";
  if (posture === "ready") {
    postureLabel = "工作就绪";
    posturePillClass = "lift-pill lift-pill-ok";
  } else if (posture === "transitioning") {
    postureLabel = "平滑展开中";
    posturePillClass = "lift-pill lift-pill-warn";
  }

  let sMinTone: "warn" | "danger" | undefined;
  let sMinText = "—";
  if (typeof sMin === "number") {
    if (sMin < 0.03) {
      sMinTone = "danger";
      sMinText = `${sMin.toFixed(3)} · 奇异`;
    } else if (sMin < 0.08) {
      sMinTone = "warn";
      sMinText = `${sMin.toFixed(3)} · ${posture === "folded" ? "折叠" : "偏低"}`;
    } else {
      sMinText = `${sMin.toFixed(3)} · 良好`;
    }
  }

  const activeAlert =
    rejectMsg ||
    (arm?.collision_blocked ||
    arm?.ik_status === "rejected_collision" ||
    arm?.ik_status === "rejected_ik" ||
    arm?.ik_status === "feedback_lost" ||
    arm?.ik_status === "diverged"
      ? arm?.warning
      : null);

  const tcpSummary = pose
    ? `TCP ${(pose.x * 1000).toFixed(0)}, ${(pose.y * 1000).toFixed(0)}, ${(pose.z * 1000).toFixed(0)}`
    : "TCP —";

  return (
    <Panel
      title={side === "left" ? "左臂" : "右臂"}
      extra={
        <div className="arm-head-tools">
          <span className={posturePillClass}>{postureLabel}</span>
          <button
            type="button"
            className={`tool ${keyboardActive && !teleopActive ? "on" : ""}`}
            aria-pressed={keyboardActive && !teleopActive}
            disabled={teleopActive}
            title={
              teleopActive
                ? "主臂遥操接管中，切回控制台后可用键盘控制"
                : `开启后可用 WASD/RF 平移，QE/IK/JL 旋转（按当前${refFrame === "tool" ? "指尖系 Tool" : "基座系 Base"}）`
            }
            onClick={onToggleKeyboard}
          >
            键盘
          </button>
          <button
            type="button"
            className="tool"
            title="清除机械臂关节故障/待机状态并恢复双臂使能（原地锁住当前位置，不会乱跳）"
            onClick={() => void dispatchCommand({ cmd: "estop", engage: false, reason: "clear_and_reenable" })}
          >
            清错恢复
          </button>
        </div>
      }
      className="arm-panel"
      fill
      scroll
    >
      {teleopActive && (
        <div className="teleop-arm-lock" role="status">
          <div className="teleop-arm-lock-head">
            <span className={(TELEOP_PHASE_META[teleopArm?.phase ?? "starting"] ?? TELEOP_PHASE_META.starting).cls}>
              {(TELEOP_PHASE_META[teleopArm?.phase ?? "starting"] ?? TELEOP_PHASE_META.starting).label}
              {typeof teleopArm?.align_error_deg === "number" ? ` ${teleopArm.align_error_deg.toFixed(1)}°` : ""}
            </span>
            {teleopArm?.gripper_forwarding && <span className="lift-pill lift-pill-ok">夹爪随动</span>}
          </div>
          <p className="teleop-arm-lock-msg">
            {teleopArm?.last_message || "主臂遥操接管中，网页端机械臂按钮已锁定"}
          </p>
        </div>
      )}

      {arm && !arm.enabled && (
        <div
          className="arm-alert"
          role="alert"
          style={{ display: "flex", alignItems: "center", justifyContent: "space-between", gap: "8px", marginBottom: "8px" }}
        >
          <span>{arm.warning || `${side === "left" ? "左臂" : "右臂"}未使能，请扶稳后点击清错恢复`}</span>
          <button
            type="button"
            className="btn btn-sm btn-primary btn-emph"
            onClick={() => void dispatchCommand({ cmd: "estop", engage: false, reason: "clear_and_reenable" })}
          >
            清错并恢复使能
          </button>
        </div>
      )}

      <div className="arm-mode-strip">
        <Field label="参考坐标系" aside={refFrame === "tool" ? "沿指尖/腕相机" : "相对机身固定"}>
          <Segmented<ArmRefFrame> options={ARM_FRAME_OPTIONS} value={refFrame} onChange={setRefFrame} />
        </Field>

        <Field label="拖拽速度 (mm/s)">
          <Segmented<number>
            options={ARM_SPEED_TIERS.map((t) => ({ value: t.value, label: t.label }))}
            value={tierIdx}
            onChange={setTierIdx}
          />
        </Field>
      </div>

      <ArmTrackpadControl
        side={side}
        frame={refFrame}
        speedLinMps={tier.lin}
        speedRotRps={tier.rot}
        stepLinM={stepLinM}
        stepRotDeg={stepRotDeg}
        disabled={controlsDisabled}
        onEmitTwist={handleTrackpadTwist}
        onStopTwist={emitZeroTwist}
        onEmitDelta={handleTrackpadDelta}
      />

      <div className="divider" />

      <Field
        label="夹爪 (力阈值闭环)"
        aside={
          arm ? (
            <span className="grip-aside">
              <span className="mono">
                {(arm.gripper_width_m * 1000).toFixed(0)}mm · {(arm.gripper_force_n ?? 0).toFixed(2)}N
              </span>
              <span className={(GRIPPER_STATE_META[arm.gripper_state ?? "closed_empty"] ?? GRIPPER_STATE_META.closed_empty).cls}>
                {(GRIPPER_STATE_META[arm.gripper_state ?? "closed_empty"] ?? GRIPPER_STATE_META.closed_empty).label}
              </span>
            </span>
          ) : (
            "—"
          )
        }
      >
        <div className="meter">
          <i style={{ width: `${arm?.gripper_pct ?? 0}%` }} />
        </div>
        <div className="grip-force-seg">
          <Segmented<number> options={GRIPPER_FORCE_OPTIONS} value={gripForceN} onChange={setGripForceN} />
        </div>
      </Field>
      <div className="btn-row">
        <button
          type="button"
          className="btn btn-soft btn-sm btn-emph"
          disabled={controlsDisabled}
          onClick={() => grip("open")}
        >
          张开
        </button>
        <button
          type="button"
          className="btn btn-primary btn-sm btn-emph"
          disabled={controlsDisabled}
          title="持续闭合直至达到目标夹持力阈值并锁定保持；欠力自动补紧"
          onClick={() => grip("close")}
        >
          力控闭合
        </button>
      </div>
      {arm?.gripper_fault && <p className="note note-danger">夹爪保护：{arm.gripper_fault}</p>}

      <Field label="核心姿态">
        <div className="btn-grid-3 arm-look-grid">
          <button
            type="button"
            className={`btn btn-sm btn-emph ${posture === "folded" ? "btn-primary" : "btn-soft"}`}
            disabled={controlsDisabled}
            onClick={() => preset("ready")}
          >
            展开工作位
          </button>
          <button
            type="button"
            className="btn btn-soft btn-sm btn-emph"
            disabled={controlsDisabled}
            title="移动至桌面俯视预抓取姿态（夹爪垂直向下，便于桌面目标抓取）"
            onClick={() => preset("top_down")}
          >
            桌面预抓
          </button>
          <button
            type="button"
            className="btn btn-sm btn-emph"
            disabled={controlsDisabled}
            onClick={() => preset("fold")}
          >
            折叠收纳
          </button>
        </div>
      </Field>

      <Field
        label="基座外旋 (J1)"
        aside={
          <span className="mono">
            {j1Deg !== null ? `J1 ${j1Deg >= 0 ? `+${j1Deg}` : j1Deg}° · ±149°` : "±149°"}
          </span>
        }
      >
        <div className="btn-grid-2" style={{ marginBottom: "6px" }}>
          <button
            type="button"
            className="btn btn-soft btn-sm btn-emph"
            disabled={controlsDisabled}
            title="向机身外侧平滑旋转基座 20°（最大 ±149.5°，注意腕部相机线束余量）"
            onClick={() => baseYawDelta(20)}
          >
            外旋 +20°
          </button>
          <button
            type="button"
            className="btn btn-sm"
            disabled={controlsDisabled}
            title="向机身前方平滑转回 20°"
            onClick={() => baseYawDelta(-20)}
          >
            内旋 -20°
          </button>
        </div>
        <div className="btn-grid-3 arm-look-grid">
          <button
            type="button"
            className="btn btn-sm"
            disabled={controlsDisabled}
            title="将基座转回正前方工作角"
            onClick={() => baseYawTarget(9)}
          >
            正前
          </button>
          <button
            type="button"
            className="btn btn-sm btn-emph"
            disabled={controlsDisabled}
            title="向外侧旋转至 90°（面向机身侧面）"
            onClick={() => baseYawTarget(90)}
          >
            侧方 90°
          </button>
          <button
            type="button"
            className="btn btn-sm btn-emph"
            disabled={controlsDisabled}
            title="向外侧旋转至 135°（面向机身侧后方，注意腕部相机线束余量）"
            onClick={() => baseYawTarget(135)}
          >
            侧后 135°
          </button>
        </div>
      </Field>

      {activeAlert ? (
        <p className="note note-danger">{activeAlert}</p>
      ) : arm?.warning ? (
        <p className="note note-warn">{arm.warning}</p>
      ) : null}

      <details className="disclosure">
        <summary>
          <span className="disclosure-title">高级参数与视角</span>
          <span className="disclosure-meta mono">
            点按 {(stepLinM * 100).toFixed(0)}cm / {stepRotDeg}°
          </span>
        </summary>
        <div className="disclosure-body">
          <div className="arm-step-row">
            <Field label="点按平移">
              <Segmented<number> options={ARM_STEP_LIN_OPTIONS} value={stepLinM} onChange={setStepLinM} />
            </Field>
            <Field label="点按旋转" className="arm-rot-step-field">
              <Segmented<number> options={ARM_STEP_ROT_OPTIONS} value={stepRotDeg} onChange={setStepRotDeg} />
            </Field>
          </div>

          <Field label="辅助姿态">
            <div className="btn-grid-2">
              <button type="button" className="btn btn-sm" disabled={controlsDisabled} onClick={() => preset("top_down")}>
                俯视预抓
              </button>
              <button type="button" className="btn btn-sm" disabled={controlsDisabled} onClick={() => preset("lift_test")}>
                试提 5 cm
              </button>
            </div>
          </Field>

          <Field label="腕部相机视角">
            <div className="btn-grid-3 arm-look-grid">
              <button type="button" className="btn btn-sm" disabled={controlsDisabled} onClick={() => preset("look_forward")}>
                前视
              </button>
              <button type="button" className="btn btn-sm" disabled={controlsDisabled} onClick={() => preset("look_inward")}>
                内看
              </button>
              <button type="button" className="btn btn-sm" disabled={controlsDisabled} onClick={() => preset("look_outward")}>
                外看
              </button>
            </div>
          </Field>
        </div>
      </details>

      <details className="disclosure">
        <summary>
          <span className="disclosure-title">详细遥测</span>
          <span
            className={`disclosure-meta mono ${
              sMinTone === "danger" ? "tone-danger" : sMinTone === "warn" ? "tone-warn" : ""
            }`}
          >
            {tcpSummary}
          </span>
        </summary>
        <div className="disclosure-body">
          <div className="kv-list">
            <KV
              label="指尖 TCP (mm)"
              value={
                pose
                  ? `${(pose.x * 1000).toFixed(0)}, ${(pose.y * 1000).toFixed(0)}, ${(pose.z * 1000).toFixed(0)}`
                  : "—"
              }
            />
            <KV label="可操作度 (σ_min)" value={sMinText} tone={sMinTone} />
            <KV label="夹爪朝下偏角" value={arm ? `${arm.deg_from_down.toFixed(1)}°` : "—"} />
            <KV
              label="TCP 速度 (mm/s)"
              value={
                vel
                  ? `${(vel[0] * 1000).toFixed(0)}, ${(vel[1] * 1000).toFixed(0)}, ${(vel[2] * 1000).toFixed(0)}`
                  : "—"
              }
            />
          </div>
        </div>
      </details>
    </Panel>
  );
};

export const ManipulationPage: React.FC<ManipulationPageProps> = ({ client }) => {
  const { telemetry, sendCommand, sendStream, queryDepth } = client;
  const [kbTarget, setKbTarget] = useState<KeyboardArmTarget>("off");
  const [teleopBusy, setTeleopBusy] = useState(false);
  const [teleopMsg, setTeleopMsg] = useState<string | null>(null);
  const estopDisabled = telemetry?.action_state === "ESTOP";
  const teleop = telemetry?.teleop;
  const teleopActive = Boolean(teleop?.active);
  const leaderOnline = Boolean(teleop?.leader_online);

  useEffect(() => {
    if (teleopActive) {
      setKbTarget("off");
    }
  }, [teleopActive]);

  const toggleTeleop = useCallback(
    async (enable: boolean) => {
      setTeleopBusy(true);
      setTeleopMsg(null);
      try {
        const rec = await sendCommand({
          cmd: "arm_teleop",
          enable,
          arms: "both",
          high_follow: true,
          slow_align: true,
        });
        if (!rec.ok) {
          setTeleopMsg(rec.message || "主臂遥操切换失败");
        }
      } catch (err) {
        setTeleopMsg(err instanceof Error ? err.message : "主臂遥操切换失败");
      } finally {
        setTeleopBusy(false);
      }
    },
    [sendCommand]
  );

  const leftPhaseMeta = TELEOP_PHASE_META[teleop?.left.phase ?? "idle"] ?? TELEOP_PHASE_META.idle;
  const rightPhaseMeta = TELEOP_PHASE_META[teleop?.right.phase ?? "idle"] ?? TELEOP_PHASE_META.idle;

  return (
    <div className="layout layout-manip">
      <ArmPanel
        side="left"
        arm={telemetry?.left_arm}
        estopDisabled={estopDisabled}
        teleopActive={teleopActive}
        teleopArm={teleop?.left}
        keyboardActive={kbTarget === "left"}
        onToggleKeyboard={() => setKbTarget((cur) => (cur === "left" ? "off" : "left"))}
        sendCommand={sendCommand}
        sendStream={sendStream}
      />

      <div className="column">
        <div className="teleop-strip">
          <div className="teleop-strip-left">
            <span className="teleop-strip-title">双臂控制源</span>
            <span className={`lift-pill ${teleopActive ? "lift-pill-warn" : "lift-pill-ok"}`}>
              {teleopActive ? "主臂遥操" : "Web 控制台"}
            </span>
            <span className="teleop-strip-meta">
              <span className={`dot ${leaderOnline ? "dot-ready" : ""}`} />
              主臂遥操电脑 ({teleop?.leader_host ?? "192.168.1.149"})：
              {leaderOnline ? "在线" : "未收到心跳"}
              {!teleopActive && leaderOnline && teleop?.left.leader_hz ? (
                <span className="mono"> · L {teleop.left.leader_hz.toFixed(0)}Hz / R {teleop.right.leader_hz.toFixed(0)}Hz</span>
              ) : null}
            </span>
            {teleopActive && (
              <span className="teleop-strip-phases">
                <span className={leftPhaseMeta.cls}>左：{leftPhaseMeta.label}</span>
                <span className={rightPhaseMeta.cls}>右：{rightPhaseMeta.label}</span>
              </span>
            )}
          </div>
          <div className="teleop-strip-right">
            {teleopActive ? (
              <button
                type="button"
                className="btn btn-xs btn-primary btn-emph"
                disabled={teleopBusy}
                onClick={() => void toggleTeleop(false)}
              >
                {teleopBusy ? "切回中…" : "切回控制台"}
              </button>
            ) : (
              <button
                type="button"
                className="btn btn-xs btn-soft btn-emph"
                disabled={teleopBusy || estopDisabled}
                title="暂停网页端双臂 CAN 发送并拉起 Wi-Fi 遥操高跟随（0xAD），底盘/升降/相机/三维孪生保持在线"
                onClick={() => void toggleTeleop(true)}
              >
                {teleopBusy ? "启动中…" : "切入主臂遥操"}
              </button>
            )}
          </div>
          {(teleopMsg || teleop?.last_error) && (
            <div className="teleop-strip-err">{teleopMsg || teleop?.last_error}</div>
          )}
        </div>

        <div className="stage-top-split cam-scene-main">
          <CameraPanel
            cameraId="scene"
            title="中央场景相机"
            subtitle="双臂工作区"
            showDepthToggle
            onQueryDepth={queryDepth}
          />
          <Suspense fallback={<section className="cam viewport-3d"><div className="viewport-overlay">加载三维引擎…</div></section>}>
            <RobotViewport3D
              telemetry={telemetry}
              title="双臂三维模型"
              subtitle={teleopActive ? "主臂遥操实时镜像" : "实时关节 · 自碰撞高亮"}
              defaultPreset="arms"
            />
          </Suspense>
        </div>
        <div className="wrist-row wrist-row-3">
          <CameraPanel cameraId="left_wrist" title="左腕相机" showDepthToggle onQueryDepth={queryDepth} />
          <CameraPanel cameraId="navis_front" title="底盘前视相机" subtitle="Navis · 低位" showDepthToggle />
          <CameraPanel cameraId="right_wrist" title="右腕相机" showDepthToggle onQueryDepth={queryDepth} />
        </div>

        <LiftControlPanel
          telemetry={telemetry}
          sendCommand={sendCommand}
          variant="wide"
          showDualArmShortcuts
        />
      </div>

      <ArmPanel
        side="right"
        arm={telemetry?.right_arm}
        estopDisabled={estopDisabled}
        teleopActive={teleopActive}
        teleopArm={teleop?.right}
        keyboardActive={kbTarget === "right"}
        onToggleKeyboard={() => setKbTarget((cur) => (cur === "right" ? "off" : "right"))}
        sendCommand={sendCommand}
        sendStream={sendStream}
      />
    </div>
  );
};
