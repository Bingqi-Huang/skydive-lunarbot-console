import React, { useCallback, useEffect, useRef, useState } from "react";
import { CameraPanel } from "../components/CameraPanel";
import { RobotViewport3D } from "../components/RobotViewport3D";
import { Field, KV, Panel, Segmented } from "../components/ui";
import type { RobotConsoleClient } from "../store/robotStore";
import type { ArmState } from "../types";

interface ManipulationPageProps {
  client: RobotConsoleClient;
}

type Preset = "home" | "stow" | "top_down" | "lift_test";
type KeyboardArmTarget = "off" | "left" | "right";
type TwistAxis = "fx" | "bx" | "ly" | "ry" | "uz" | "dz" | "yw_p" | "yw_n" | "pt_u" | "pt_d" | "rl_p" | "rl_n";

const ARM_SPEED_TIERS = [
  { value: 0, label: "慢 35mm/s", lin: 0.035, rot: 0.30 },
  { value: 1, label: "中 75mm/s", lin: 0.075, rot: 0.60 },
  { value: 2, label: "快 120mm/s", lin: 0.120, rot: 1.00 },
];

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

function axesToTwist(axes: Set<TwistAxis>, linSpeed: number, rotSpeed: number) {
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
  keyboardActive: boolean;
  onToggleKeyboard: () => void;
  sendCommand: (payload: Record<string, unknown>) => Promise<unknown>;
  sendStream: (payload: Record<string, unknown>) => void;
}

const ArmPanel: React.FC<ArmPanelProps> = ({
  side,
  arm,
  estopDisabled,
  keyboardActive,
  onToggleKeyboard,
  sendCommand,
  sendStream,
}) => {
  const [tierIdx, setTierIdx] = useState(1);
  const [activeAxes, setActiveAxes] = useState<Set<TwistAxis>>(() => new Set());

  const heldKeysRef = useRef<Set<TwistAxis>>(new Set());
  const heldPointersRef = useRef<Map<number, TwistAxis>>(new Map());
  const timerRef = useRef<number | null>(null);
  const tierIdxRef = useRef(tierIdx);
  tierIdxRef.current = tierIdx;
  const estopRef = useRef(estopDisabled);
  estopRef.current = estopDisabled;

  const computeUnion = useCallback((): Set<TwistAxis> => {
    const u = new Set<TwistAxis>(heldKeysRef.current);
    for (const ax of heldPointersRef.current.values()) {
      u.add(ax);
    }
    return u;
  }, []);

  const stopStream = useCallback(
    (emitZero: boolean) => {
      if (timerRef.current !== null) {
        window.clearInterval(timerRef.current);
        timerRef.current = null;
      }
      if (emitZero) {
        sendStream({
          cmd: "arm_twist",
          arm: side,
          vx: 0,
          vy: 0,
          vz: 0,
          wx: 0,
          wy: 0,
          wz: 0,
          duration_s: 0.1,
        });
      }
    },
    [sendStream, side]
  );

  const syncStreaming = useCallback(() => {
    if (estopRef.current) {
      heldKeysRef.current.clear();
      heldPointersRef.current.clear();
      setActiveAxes(new Set());
      stopStream(true);
      return;
    }

    const union = computeUnion();
    setActiveAxes(union);
    const tier = ARM_SPEED_TIERS[tierIdxRef.current] ?? ARM_SPEED_TIERS[1];
    const twist = axesToTwist(union, tier.lin, tier.rot);
    const moving =
      Math.abs(twist.vx) > 1e-4 ||
      Math.abs(twist.vy) > 1e-4 ||
      Math.abs(twist.vz) > 1e-4 ||
      Math.abs(twist.wx) > 1e-4 ||
      Math.abs(twist.wy) > 1e-4 ||
      Math.abs(twist.wz) > 1e-4;

    if (!moving) {
      stopStream(true);
      return;
    }

    const emit = () => {
      const cur = computeUnion();
      const t = ARM_SPEED_TIERS[tierIdxRef.current] ?? ARM_SPEED_TIERS[1];
      const tw = axesToTwist(cur, t.lin, t.rot);
      if (
        Math.abs(tw.vx) < 1e-4 &&
        Math.abs(tw.vy) < 1e-4 &&
        Math.abs(tw.vz) < 1e-4 &&
        Math.abs(tw.wx) < 1e-4 &&
        Math.abs(tw.wy) < 1e-4 &&
        Math.abs(tw.wz) < 1e-4
      ) {
        stopStream(true);
        return;
      }
      sendStream({ cmd: "arm_twist", arm: side, ...tw, duration_s: 0.22 });
    };

    emit();
    if (timerRef.current === null) {
      timerRef.current = window.setInterval(emit, 50);
    }
  }, [computeUnion, sendStream, side, stopStream]);

  const releaseAll = useCallback(() => {
    if (heldKeysRef.current.size === 0 && heldPointersRef.current.size === 0 && timerRef.current === null) {
      return;
    }
    heldKeysRef.current.clear();
    heldPointersRef.current.clear();
    setActiveAxes(new Set());
    stopStream(true);
  }, [stopStream]);

  useEffect(() => {
    if (estopDisabled) releaseAll();
  }, [estopDisabled, releaseAll]);

  useEffect(() => {
    const onBlurOrHide = () => {
      if (document.hidden) releaseAll();
    };
    window.addEventListener("blur", releaseAll);
    document.addEventListener("visibilitychange", onBlurOrHide);
    return () => {
      window.removeEventListener("blur", releaseAll);
      document.removeEventListener("visibilitychange", onBlurOrHide);
      releaseAll();
    };
  }, [releaseAll]);

  useEffect(() => {
    if (!keyboardActive) {
      if (heldKeysRef.current.size > 0) {
        heldKeysRef.current.clear();
        syncStreaming();
      }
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
        syncStreaming();
      }
    };

    const onKeyUp = (e: KeyboardEvent) => {
      const ax = KEY_TO_AXIS[e.key.toLowerCase()];
      if (ax && heldKeysRef.current.delete(ax)) {
        syncStreaming();
      }
    };

    window.addEventListener("keydown", onKeyDown);
    window.addEventListener("keyup", onKeyUp);
    return () => {
      window.removeEventListener("keydown", onKeyDown);
      window.removeEventListener("keyup", onKeyUp);
      if (heldKeysRef.current.size > 0) {
        heldKeysRef.current.clear();
        syncStreaming();
      }
    };
  }, [keyboardActive, syncStreaming]);

  const holdProps = (axis: TwistAxis) => ({
    onPointerDown: (e: React.PointerEvent<HTMLButtonElement>) => {
      if (estopDisabled) return;
      e.preventDefault();
      try {
        e.currentTarget.setPointerCapture(e.pointerId);
      } catch {
        // ignore synthetic events
      }
      heldPointersRef.current.set(e.pointerId, axis);
      syncStreaming();
    },
    onPointerUp: (e: React.PointerEvent<HTMLButtonElement>) => {
      if (heldPointersRef.current.delete(e.pointerId)) syncStreaming();
    },
    onPointerCancel: (e: React.PointerEvent<HTMLButtonElement>) => {
      if (heldPointersRef.current.delete(e.pointerId)) syncStreaming();
    },
    onLostPointerCapture: (e: React.PointerEvent<HTMLButtonElement>) => {
      if (heldPointersRef.current.delete(e.pointerId)) syncStreaming();
    },
    onContextMenu: (e: React.MouseEvent) => e.preventDefault(),
  });

  const preset = (p: Preset) => void sendCommand({ cmd: "arm_preset", arm: side, preset: p });
  const grip = (action: "open" | "close") => void sendCommand({ cmd: "arm_gripper", arm: side, action });

  const pose = arm?.end_pose;
  const vel = arm?.tcp_vel_base;

  return (
    <Panel
      title={side === "left" ? "左臂" : "右臂"}
      extra={
        <div style={{ display: "flex", alignItems: "center", gap: 6 }}>
          <button
            type="button"
            className={`tool ${keyboardActive ? "on" : ""}`}
            title="开启后可用 WASD/RF 平移，QE/IK/JL 旋转"
            onClick={onToggleKeyboard}
          >
            键盘
          </button>
          <span className="mono">Base 微分</span>
        </div>
      }
      fill
      scroll
    >
      <Field label="微分速度档位" aside="按住持续跟踪">
        <Segmented<number>
          options={ARM_SPEED_TIERS.map((t) => ({ value: t.value, label: t.label }))}
          value={tierIdx}
          onChange={setTierIdx}
        />
      </Field>

      <div className="arm-pad">
        <button
          type="button"
          className={`btn ${activeAxes.has("fx") ? "held" : ""}`}
          style={{ gridColumn: 2, gridRow: 1 }}
          disabled={estopDisabled}
          {...holdProps("fx")}
        >
          前 X+
        </button>
        <button
          type="button"
          className={`btn ${activeAxes.has("ly") ? "held" : ""}`}
          style={{ gridColumn: 1, gridRow: 2 }}
          disabled={estopDisabled}
          {...holdProps("ly")}
        >
          左 Y+
        </button>
        <div className="pad-hint" style={{ gridColumn: 2, gridRow: 2 }}>
          XY
        </div>
        <button
          type="button"
          className={`btn ${activeAxes.has("ry") ? "held" : ""}`}
          style={{ gridColumn: 3, gridRow: 2 }}
          disabled={estopDisabled}
          {...holdProps("ry")}
        >
          右 Y−
        </button>
        <button
          type="button"
          className={`btn ${activeAxes.has("bx") ? "held" : ""}`}
          style={{ gridColumn: 2, gridRow: 3 }}
          disabled={estopDisabled}
          {...holdProps("bx")}
        >
          后 X−
        </button>
        <button
          type="button"
          className={`btn btn-z ${activeAxes.has("uz") ? "held" : ""}`}
          style={{ gridColumn: 4, gridRow: 1 }}
          disabled={estopDisabled}
          {...holdProps("uz")}
        >
          上 Z+
        </button>
        <div className="pad-hint z" style={{ gridColumn: 4, gridRow: 2 }}>
          Z
        </div>
        <button
          type="button"
          className={`btn btn-z ${activeAxes.has("dz") ? "held" : ""}`}
          style={{ gridColumn: 4, gridRow: 3 }}
          disabled={estopDisabled}
          {...holdProps("dz")}
        >
          下 Z−
        </button>
      </div>

      <Field label="姿态角速度 (Base 系)">
        <div className="btn-grid-3">
          <button
            type="button"
            className={`btn btn-rot ${activeAxes.has("yw_p") ? "held" : ""}`}
            disabled={estopDisabled}
            {...holdProps("yw_p")}
          >
            偏航 ↺
          </button>
          <button
            type="button"
            className={`btn btn-rot ${activeAxes.has("pt_u") ? "held" : ""}`}
            disabled={estopDisabled}
            {...holdProps("pt_u")}
          >
            俯仰 仰
          </button>
          <button
            type="button"
            className={`btn btn-rot ${activeAxes.has("rl_p") ? "held" : ""}`}
            disabled={estopDisabled}
            {...holdProps("rl_p")}
          >
            横滚 ↺
          </button>
          <button
            type="button"
            className={`btn btn-rot ${activeAxes.has("yw_n") ? "held" : ""}`}
            disabled={estopDisabled}
            {...holdProps("yw_n")}
          >
            偏航 ↻
          </button>
          <button
            type="button"
            className={`btn btn-rot ${activeAxes.has("pt_d") ? "held" : ""}`}
            disabled={estopDisabled}
            {...holdProps("pt_d")}
          >
            俯仰 俯
          </button>
          <button
            type="button"
            className={`btn btn-rot ${activeAxes.has("rl_n") ? "held" : ""}`}
            disabled={estopDisabled}
            {...holdProps("rl_n")}
          >
            横滚 ↻
          </button>
        </div>
      </Field>

      <div className="divider" />

      <Field label="夹爪" aside={arm ? `${(arm.gripper_width_m * 1000).toFixed(0)} mm` : "—"}>
        <div className="meter">
          <i style={{ width: `${arm?.gripper_pct ?? 0}%` }} />
        </div>
      </Field>
      <div className="btn-row">
        <button type="button" className="btn btn-soft" disabled={estopDisabled} onClick={() => grip("open")}>
          张开
        </button>
        <button type="button" className="btn btn-primary" disabled={estopDisabled} onClick={() => grip("close")}>
          闭合
        </button>
      </div>

      <Field label="预设姿态">
        <div className="btn-grid-2">
          <button type="button" className="btn btn-sm" disabled={estopDisabled} onClick={() => preset("top_down")}>
            俯视预抓
          </button>
          <button type="button" className="btn btn-sm" disabled={estopDisabled} onClick={() => preset("lift_test")}>
            试提 5 cm
          </button>
          <button type="button" className="btn btn-sm" disabled={estopDisabled} onClick={() => preset("stow")}>
            收臂
          </button>
          <button type="button" className="btn btn-sm" disabled={estopDisabled} onClick={() => preset("home")}>
            归位
          </button>
        </div>
      </Field>

      <div className="kv-list">
        <KV
          label="TCP 位置 (mm)"
          value={pose ? `${(pose.x * 1000).toFixed(0)}, ${(pose.y * 1000).toFixed(0)}, ${(pose.z * 1000).toFixed(0)}` : "—"}
        />
        <KV
          label="TCP 速度 (mm/s)"
          value={vel ? `${(vel[0] * 1000).toFixed(0)}, ${(vel[1] * 1000).toFixed(0)}, ${(vel[2] * 1000).toFixed(0)}` : "—"}
        />
        <KV label="夹爪朝下偏角" value={arm ? `${arm.deg_from_down.toFixed(1)}°` : "—"} />
      </div>
      {arm?.warning && (
        <p
          className={`note ${
            arm.ik_status === "rejected_collision" || arm.ik_status === "rejected_ik" ? "note-danger" : "note-warn"
          }`}
        >
          {arm.warning}
        </p>
      )}
    </Panel>
  );
};

export const ManipulationPage: React.FC<ManipulationPageProps> = ({ client }) => {
  const { telemetry, sendCommand, sendStream, queryDepth } = client;
  const [liftStep, setLiftStep] = useState(0.05);
  const [kbTarget, setKbTarget] = useState<KeyboardArmTarget>("off");
  const estopDisabled = telemetry?.action_state === "ESTOP";
  const send = (payload: Record<string, unknown>) => void sendCommand(payload);

  return (
    <div className="layout layout-manip">
      <ArmPanel
        side="left"
        arm={telemetry?.left_arm}
        estopDisabled={estopDisabled}
        keyboardActive={kbTarget === "left"}
        onToggleKeyboard={() => setKbTarget((cur) => (cur === "left" ? "off" : "left"))}
        sendCommand={sendCommand}
        sendStream={sendStream}
      />

      <div className="column">
        <div className="stage-top-split cam-scene-main">
          <CameraPanel
            cameraId="scene"
            title="中央场景相机"
            subtitle="双臂工作区"
            showDepthToggle
            onQueryDepth={queryDepth}
          />
          <RobotViewport3D
            telemetry={telemetry}
            title="双臂三维模型"
            subtitle="实时关节同步 · 自碰撞高亮"
            defaultPreset="arms"
          />
        </div>
        <div className="wrist-row">
          <CameraPanel cameraId="left_wrist" title="左腕相机" showDepthToggle onQueryDepth={queryDepth} />
          <CameraPanel cameraId="right_wrist" title="右腕相机" showDepthToggle onQueryDepth={queryDepth} />
        </div>

        <Panel className="lift-panel">
          <div className="lift-readout">
            <span>
              <span className="label">升降</span>
              <span className="big">{telemetry ? (telemetry.lift.height_m * 100).toFixed(1) : "—"}</span>
              <span className="label"> cm</span>
            </span>
            <span>
              <span className="label">双臂间距</span>
              <span className={`mono ${telemetry?.safety.gap_warn ? "tone-danger" : ""}`}>
                {telemetry ? `${(telemetry.safety.dual_arm_gap_m * 100).toFixed(1)} cm` : "—"}
              </span>
            </span>
          </div>
          <div className="lift-controls">
            <Segmented<number>
              options={[0.02, 0.05, 0.1].map((v) => ({ value: v, label: `${(v * 100).toFixed(0)} cm` }))}
              value={liftStep}
              onChange={setLiftStep}
            />
            <button type="button" className="btn btn-z" disabled={estopDisabled} onClick={() => send({ cmd: "lift", mode: "step", delta_m: liftStep })}>
              升高
            </button>
            <button type="button" className="btn btn-z" disabled={estopDisabled} onClick={() => send({ cmd: "lift", mode: "step", delta_m: -liftStep })}>
              降低
            </button>
            <button type="button" className="btn" disabled={estopDisabled} onClick={() => send({ cmd: "lift", mode: "preset", preset: "table" })}>
              桌面位
            </button>
            <button type="button" className="btn" disabled={estopDisabled} onClick={() => send({ cmd: "lift", mode: "preset", preset: "travel" })}>
              行走位
            </button>
          </div>
        </Panel>
      </div>

      <ArmPanel
        side="right"
        arm={telemetry?.right_arm}
        estopDisabled={estopDisabled}
        keyboardActive={kbTarget === "right"}
        onToggleKeyboard={() => setKbTarget((cur) => (cur === "right" ? "off" : "right"))}
        sendCommand={sendCommand}
        sendStream={sendStream}
      />
    </div>
  );
};
