import React, { useState } from "react";
import { CameraPanel } from "../components/CameraPanel";
import { Field, KV, Panel, Segmented, fmtSigned } from "../components/ui";
import type { RobotConsoleClient } from "../store/robotStore";
import type { ArmState } from "../types";

interface ManipulationPageProps {
  client: RobotConsoleClient;
}

type Frame = "base" | "tool";
type Preset = "home" | "stow" | "top_down" | "lift_test";

interface ArmPanelProps {
  side: "left" | "right";
  arm: ArmState | undefined;
  disabled: boolean;
  send: (payload: Record<string, unknown>) => void;
}

const ArmPanel: React.FC<ArmPanelProps> = ({ side, arm, disabled, send }) => {
  const [stepMm, setStepMm] = useState(20);
  const [rotDeg, setRotDeg] = useState(15);
  const [frame, setFrame] = useState<Frame>("base");

  const s = stepMm / 1000;
  const r = (rotDeg * Math.PI) / 180;

  const move = (dx = 0, dy = 0, dz = 0, dpitch = 0, dyaw = 0) =>
    send({ cmd: "arm_delta", arm: side, frame, dx, dy, dz, droll: 0, dpitch, dyaw });
  const preset = (p: Preset) => send({ cmd: "arm_preset", arm: side, preset: p });
  const grip = (action: "open" | "close") => send({ cmd: "arm_gripper", arm: side, action });

  const pose = arm?.end_pose;
  const delta = arm?.last_delta;

  return (
    <Panel
      title={side === "left" ? "左臂" : "右臂"}
      extra={<span className="mono">PiperX · {side === "left" ? "L" : "R"}</span>}
      fill
      scroll
    >
      <Field label="平移步长">
        <Segmented<number>
          options={[50, 20, 5].map((v) => ({ value: v, label: `${v} mm` }))}
          value={stepMm}
          onChange={setStepMm}
        />
      </Field>
      <Field label="参考坐标系">
        <Segmented<Frame>
          options={[
            { value: "base", label: "机身" },
            { value: "tool", label: "夹爪" },
          ]}
          value={frame}
          onChange={setFrame}
        />
      </Field>

      <div className="arm-pad">
        <button type="button" className="btn" style={{ gridColumn: 2, gridRow: 1 }} disabled={disabled} onClick={() => move(s)}>
          前
        </button>
        <button type="button" className="btn" style={{ gridColumn: 1, gridRow: 2 }} disabled={disabled} onClick={() => move(0, s)}>
          左
        </button>
        <div className="pad-hint" style={{ gridColumn: 2, gridRow: 2 }}>
          XY
        </div>
        <button type="button" className="btn" style={{ gridColumn: 3, gridRow: 2 }} disabled={disabled} onClick={() => move(0, -s)}>
          右
        </button>
        <button type="button" className="btn" style={{ gridColumn: 2, gridRow: 3 }} disabled={disabled} onClick={() => move(-s)}>
          后
        </button>
        <button type="button" className="btn btn-z" style={{ gridColumn: 4, gridRow: 1 }} disabled={disabled} onClick={() => move(0, 0, s)}>
          上
        </button>
        <div className="pad-hint z" style={{ gridColumn: 4, gridRow: 2 }}>
          Z
        </div>
        <button type="button" className="btn btn-z" style={{ gridColumn: 4, gridRow: 3 }} disabled={disabled} onClick={() => move(0, 0, -s)}>
          下
        </button>
      </div>

      <Field label="旋转">
        <Segmented<number>
          options={[15, 5].map((v) => ({ value: v, label: `${v}°` }))}
          value={rotDeg}
          onChange={setRotDeg}
        />
      </Field>
      <div className="btn-grid-2">
        <button type="button" className="btn btn-rot" disabled={disabled} onClick={() => move(0, 0, 0, 0, r)}>
          偏航 ↺
        </button>
        <button type="button" className="btn btn-rot" disabled={disabled} onClick={() => move(0, 0, 0, 0, -r)}>
          偏航 ↻
        </button>
        <button type="button" className="btn btn-rot" disabled={disabled} onClick={() => move(0, 0, 0, -r)}>
          俯仰 仰
        </button>
        <button type="button" className="btn btn-rot" disabled={disabled} onClick={() => move(0, 0, 0, r)}>
          俯仰 俯
        </button>
      </div>

      <div className="divider" />

      <Field label="夹爪" aside={arm ? `${(arm.gripper_width_m * 1000).toFixed(0)} mm` : "—"}>
        <div className="meter">
          <i style={{ width: `${arm?.gripper_pct ?? 0}%` }} />
        </div>
      </Field>
      <div className="btn-row">
        <button type="button" className="btn btn-soft" disabled={disabled} onClick={() => grip("open")}>
          张开
        </button>
        <button type="button" className="btn btn-primary" disabled={disabled} onClick={() => grip("close")}>
          闭合
        </button>
      </div>

      <Field label="预设姿态">
        <div className="btn-grid-2">
          <button type="button" className="btn btn-sm" disabled={disabled} onClick={() => preset("top_down")}>
            俯视预抓
          </button>
          <button type="button" className="btn btn-sm" disabled={disabled} onClick={() => preset("lift_test")}>
            试提 5 cm
          </button>
          <button type="button" className="btn btn-sm" disabled={disabled} onClick={() => preset("stow")}>
            收臂
          </button>
          <button type="button" className="btn btn-sm" disabled={disabled} onClick={() => preset("home")}>
            归位
          </button>
        </div>
      </Field>

      <div className="kv-list">
        <KV
          label="末端位置"
          value={pose ? `${(pose.x * 1000).toFixed(0)}, ${(pose.y * 1000).toFixed(0)}, ${(pose.z * 1000).toFixed(0)}` : "—"}
        />
        <KV label="夹爪朝下偏角" value={arm ? `${arm.deg_from_down.toFixed(1)}°` : "—"} />
        <KV
          label="上一步位移"
          value={delta ? `${fmtSigned(delta.dx_mm)}, ${fmtSigned(delta.dy_mm)}, ${fmtSigned(delta.dz_mm)}` : "—"}
        />
      </div>
      {arm?.warning && <p className="note note-warn">{arm.warning}</p>}
    </Panel>
  );
};

export const ManipulationPage: React.FC<ManipulationPageProps> = ({ client }) => {
  const { telemetry, sendCommand, queryDepth } = client;
  const [liftStep, setLiftStep] = useState(0.05);
  const disabled = telemetry?.action_state === "ESTOP" || telemetry?.action_state === "BUSY";
  const send = (payload: Record<string, unknown>) => void sendCommand(payload);

  return (
    <div className="layout layout-manip">
      <ArmPanel side="left" arm={telemetry?.left_arm} disabled={disabled} send={send} />

      <div className="column">
        <CameraPanel
          cameraId="scene"
          title="中央场景相机"
          subtitle="双臂工作区"
          showDepthToggle
          onQueryDepth={queryDepth}
          className="cam-scene-main"
        />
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
            <button type="button" className="btn btn-z" disabled={disabled} onClick={() => send({ cmd: "lift", mode: "step", delta_m: liftStep })}>
              升高
            </button>
            <button type="button" className="btn btn-z" disabled={disabled} onClick={() => send({ cmd: "lift", mode: "step", delta_m: -liftStep })}>
              降低
            </button>
            <button type="button" className="btn" disabled={disabled} onClick={() => send({ cmd: "lift", mode: "preset", preset: "table" })}>
              桌面位
            </button>
            <button type="button" className="btn" disabled={disabled} onClick={() => send({ cmd: "lift", mode: "preset", preset: "travel" })}>
              行走位
            </button>
          </div>
        </Panel>
      </div>

      <ArmPanel side="right" arm={telemetry?.right_arm} disabled={disabled} send={send} />
    </div>
  );
};
