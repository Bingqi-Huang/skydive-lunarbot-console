import React, { useCallback, useEffect, useRef, useState } from "react";

export type ArmRefFrame = "base" | "tool";

export interface ArmTwistVec {
  vx: number;
  vy: number;
  vz: number;
  wx: number;
  wy: number;
  wz: number;
}

export interface ArmDeltaVec {
  dx: number;
  dy: number;
  dz: number;
  droll: number;
  dpitch: number;
  dyaw: number;
}

export interface ArmTrackpadControlProps {
  side: "left" | "right";
  frame: ArmRefFrame;
  speedLinMps: number;
  speedRotRps: number;
  stepLinM: number;
  stepRotDeg: number;
  disabled?: boolean;
  onEmitTwist: (twist: ArmTwistVec) => void;
  onStopTwist: () => void;
  onEmitDelta: (delta: ArmDeltaVec) => void;
}

const DRAG_THRESHOLD_PX = 6;
const HOLD_THRESHOLD_MS = 180;
const DRAG_DEADZONE = 0.12;
const TAP_DEADZONE = 0.15;
const CARDINAL_SNAP_RAD = (18 * Math.PI) / 180;

const ZERO_TWIST: ArmTwistVec = { vx: 0, vy: 0, vz: 0, wx: 0, wy: 0, wz: 0 };

function responseCurve(mag: number): number {
  if (mag <= DRAG_DEADZONE) return 0;
  const s = Math.min(1, (mag - DRAG_DEADZONE) / (1 - DRAG_DEADZONE));
  // Smooth quadratic blend: fine micro-control near center, full macro speed near rim.
  return 0.35 * s + 0.65 * s * s;
}

function clampDisk(nx: number, ny: number): { nx: number; ny: number; r: number } {
  const r = Math.hypot(nx, ny);
  if (r > 1) {
    return { nx: nx / r, ny: ny / r, r: 1 };
  }
  return { nx, ny, r };
}

function snapCardinalOrUnit(a: number, b: number): [number, number] {
  const r = Math.hypot(a, b);
  if (r < 1e-6) return [0, 0];
  const ua = a / r;
  const ub = b / r;
  const ang = Math.atan2(ub, ua);
  const cardinals: [number, number, number][] = [
    [0, 1, 0],
    [Math.PI / 2, 0, 1],
    [-Math.PI / 2, 0, -1],
    [Math.PI, -1, 0],
    [-Math.PI, -1, 0],
  ];
  for (const [targetAng, ca, cb] of cardinals) {
    if (Math.abs(ang - targetAng) <= CARDINAL_SNAP_RAD) {
      return [ca, cb];
    }
  }
  return [ua, ub];
}

function round4(v: number): number {
  return Number(v.toFixed(4));
}

type PadKind = "xy" | "z" | "py" | "roll";

interface ActiveGesture {
  kind: PadKind;
  pointerId: number;
  startX: number;
  startY: number;
  nx: number;
  ny: number;
  dragging: boolean;
  holdTimer: number | null;
}

export const ArmTrackpadControl: React.FC<ArmTrackpadControlProps> = ({
  side,
  frame,
  speedLinMps,
  speedRotRps,
  stepLinM,
  stepRotDeg,
  disabled = false,
  onEmitTwist,
  onStopTwist,
  onEmitDelta,
}) => {
  const [xyPuck, setXyPuck] = useState<{ nx: number; ny: number; active: boolean }>({
    nx: 0,
    ny: 0,
    active: false,
  });
  const [zThumb, setZThumb] = useState<{ ny: number; active: boolean }>({ ny: 0, active: false });
  const [pyPuck, setPyPuck] = useState<{ nx: number; ny: number; active: boolean }>({
    nx: 0,
    ny: 0,
    active: false,
  });
  const [rollThumb, setRollThumb] = useState<{ nx: number; active: boolean }>({ nx: 0, active: false });

  const [posReadout, setPosReadout] = useState<string>("");
  const [rotReadout, setRotReadout] = useState<string>("");
  const [xyRipple, setXyRipple] = useState<{ xPct: number; yPct: number; key: number } | null>(null);
  const [pyRipple, setPyRipple] = useState<{ xPct: number; yPct: number; key: number } | null>(null);

  const xyRef = useRef<HTMLDivElement | null>(null);
  const zRef = useRef<HTMLDivElement | null>(null);
  const pyRef = useRef<HTMLDivElement | null>(null);
  const rollRef = useRef<HTMLDivElement | null>(null);

  const gestureRef = useRef<ActiveGesture | null>(null);
  const intervalRef = useRef<number | null>(null);
  const feedbackTimerRef = useRef<number | null>(null);

  const propsRef = useRef({
    frame,
    speedLinMps,
    speedRotRps,
    stepLinM,
    stepRotDeg,
    disabled,
    onEmitTwist,
    onStopTwist,
    onEmitDelta,
  });
  propsRef.current = {
    frame,
    speedLinMps,
    speedRotRps,
    stepLinM,
    stepRotDeg,
    disabled,
    onEmitTwist,
    onStopTwist,
    onEmitDelta,
  };

  const resetVisuals = useCallback(() => {
    setXyPuck({ nx: 0, ny: 0, active: false });
    setZThumb({ ny: 0, active: false });
    setPyPuck({ nx: 0, ny: 0, active: false });
    setRollThumb({ nx: 0, active: false });
  }, []);

  const flashReadout = useCallback((group: "pos" | "rot", text: string) => {
    if (group === "pos") {
      setPosReadout(text);
    } else {
      setRotReadout(text);
    }
    if (feedbackTimerRef.current !== null) {
      window.clearTimeout(feedbackTimerRef.current);
    }
    feedbackTimerRef.current = window.setTimeout(() => {
      setPosReadout("");
      setRotReadout("");
      feedbackTimerRef.current = null;
    }, 1200);
  }, []);

  const computeTwistForGesture = useCallback((g: ActiveGesture): ArmTwistVec => {
    const { speedLinMps: vLin, speedRotRps: vRot } = propsRef.current;
    if (g.kind === "xy") {
      const r = Math.hypot(g.nx, g.ny);
      const gain = responseCurve(r);
      if (gain <= 0 || r < 1e-6) return ZERO_TWIST;
      // Screen UP (-ny) = +X forward/approach; Screen LEFT (-nx) = +Y left
      const vx = round4((-g.ny / r) * gain * vLin);
      const vy = round4((-g.nx / r) * gain * vLin);
      return { vx, vy, vz: 0, wx: 0, wy: 0, wz: 0 };
    }
    if (g.kind === "z") {
      const mag = Math.abs(g.ny);
      const gain = responseCurve(mag);
      if (gain <= 0) return ZERO_TWIST;
      const vz = round4(Math.sign(-g.ny) * gain * vLin);
      return { vx: 0, vy: 0, vz, wx: 0, wy: 0, wz: 0 };
    }
    if (g.kind === "py") {
      const r = Math.hypot(g.nx, g.ny);
      const gain = responseCurve(r);
      if (gain <= 0 || r < 1e-6) return ZERO_TWIST;
      // Screen UP (-ny) = 仰 (-wy); Screen DOWN (+ny) = 俯 (+wy); Screen LEFT (-nx) = 左偏 (+wz)
      const wy = round4((g.ny / r) * gain * vRot);
      const wz = round4((-g.nx / r) * gain * vRot);
      return { vx: 0, vy: 0, vz: 0, wx: 0, wy, wz };
    }
    // roll: Screen LEFT (-nx) = 左滚 ↺ (+wx); Screen RIGHT (+nx) = 右滚 ↻ (-wx)
    const mag = Math.abs(g.nx);
    const gain = responseCurve(mag);
    if (gain <= 0) return ZERO_TWIST;
    const wx = round4(Math.sign(-g.nx) * gain * vRot);
    return { vx: 0, vy: 0, vz: 0, wx, wy: 0, wz: 0 };
  }, []);

  const updateDragReadout = useCallback((kind: PadKind, tw: ArmTwistVec) => {
    if (kind === "xy") {
      setPosReadout(`${tw.vx * 1000 >= 0 ? "+" : ""}${(tw.vx * 1000).toFixed(0)}, ${tw.vy * 1000 >= 0 ? "+" : ""}${(tw.vy * 1000).toFixed(0)} mm/s`);
    } else if (kind === "z") {
      setPosReadout(`Z ${tw.vz * 1000 >= 0 ? "+" : ""}${(tw.vz * 1000).toFixed(0)} mm/s`);
    } else if (kind === "py") {
      setRotReadout(`俯仰 ${tw.wy >= 0 ? "+" : ""}${tw.wy.toFixed(2)} · 偏航 ${tw.wz >= 0 ? "+" : ""}${tw.wz.toFixed(2)} r/s`);
    } else {
      setRotReadout(`横滚 ${tw.wx >= 0 ? "+" : ""}${tw.wx.toFixed(2)} r/s`);
    }
  }, []);

  const stopActiveGesture = useCallback(
    (emitStopIfDragging: boolean) => {
      const g = gestureRef.current;
      if (g && g.holdTimer !== null) {
        window.clearTimeout(g.holdTimer);
        g.holdTimer = null;
      }
      if (intervalRef.current !== null) {
        window.clearInterval(intervalRef.current);
        intervalRef.current = null;
      }
      const wasDragging = Boolean(g?.dragging);
      gestureRef.current = null;
      resetVisuals();
      if (emitStopIfDragging && wasDragging) {
        propsRef.current.onStopTwist();
        setPosReadout("");
        setRotReadout("");
      }
    },
    [resetVisuals]
  );

  useEffect(() => {
    if (disabled) {
      stopActiveGesture(true);
    }
  }, [disabled, stopActiveGesture]);

  useEffect(() => {
    const onBlur = () => stopActiveGesture(true);
    const onVis = () => {
      if (document.hidden) stopActiveGesture(true);
    };
    window.addEventListener("blur", onBlur);
    document.addEventListener("visibilitychange", onVis);
    return () => {
      window.removeEventListener("blur", onBlur);
      document.removeEventListener("visibilitychange", onVis);
      if (feedbackTimerRef.current !== null) {
        window.clearTimeout(feedbackTimerRef.current);
      }
      stopActiveGesture(true);
    };
  }, [stopActiveGesture]);

  const startStreamingForActive = useCallback(() => {
    const g = gestureRef.current;
    if (!g || propsRef.current.disabled) return;
    g.dragging = true;

    const emitNow = () => {
      const cur = gestureRef.current;
      if (!cur || !cur.dragging || propsRef.current.disabled) {
        stopActiveGesture(true);
        return;
      }
      const tw = computeTwistForGesture(cur);
      updateDragReadout(cur.kind, tw);
      propsRef.current.onEmitTwist(tw);
    };

    emitNow();
    if (intervalRef.current === null) {
      intervalRef.current = window.setInterval(emitNow, 50);
    }
  }, [computeTwistForGesture, stopActiveGesture, updateDragReadout]);

  const readNormalized = (kind: PadKind, clientX: number, clientY: number): { nx: number; ny: number } => {
    const el =
      kind === "xy"
        ? xyRef.current
        : kind === "z"
          ? zRef.current
          : kind === "py"
            ? pyRef.current
            : rollRef.current;
    if (!el) return { nx: 0, ny: 0 };
    const rect = el.getBoundingClientRect();
    const cx = rect.left + rect.width * 0.5;
    const cy = rect.top + rect.height * 0.5;
    if (kind === "xy" || kind === "py") {
      const radius = Math.max(1, Math.min(rect.width, rect.height) * 0.5 - 14);
      const rawX = (clientX - cx) / radius;
      const rawY = (clientY - cy) / radius;
      const d = clampDisk(rawX, rawY);
      return { nx: d.nx, ny: d.ny };
    }
    if (kind === "z") {
      const halfH = Math.max(1, rect.height * 0.5 - 14);
      const ny = Math.max(-1, Math.min(1, (clientY - cy) / halfH));
      return { nx: 0, ny };
    }
    const halfW = Math.max(1, rect.width * 0.5 - 14);
    const nx = Math.max(-1, Math.min(1, (clientX - cx) / halfW));
    return { nx, ny: 0 };
  };

  const applyVisual = (kind: PadKind, nx: number, ny: number, active: boolean) => {
    if (kind === "xy") setXyPuck({ nx, ny, active });
    else if (kind === "z") setZThumb({ ny, active });
    else if (kind === "py") setPyPuck({ nx, ny, active });
    else setRollThumb({ nx, active });
  };

  const emitTapStep = (kind: PadKind, nx: number, ny: number) => {
    const { stepLinM: linStep, stepRotDeg: rotDeg, onEmitDelta: emit } = propsRef.current;
    const rotRad = (rotDeg * Math.PI) / 180;

    if (kind === "xy") {
      const r = Math.hypot(nx, ny);
      if (r < TAP_DEADZONE) return;
      const [uFwd, uLeft] = snapCardinalOrUnit(-ny, -nx);
      const dx = round4(uFwd * linStep);
      const dy = round4(uLeft * linStep);
      emit({ dx, dy, dz: 0, droll: 0, dpitch: 0, dyaw: 0 });
      setXyRipple({ xPct: 50 + nx * 38, yPct: 50 + ny * 38, key: Date.now() });
      flashReadout(
        "pos",
        `点按 Δ(${dx * 1000 >= 0 ? "+" : ""}${(dx * 1000).toFixed(0)}, ${dy * 1000 >= 0 ? "+" : ""}${(dy * 1000).toFixed(0)}) mm`
      );
      return;
    }

    if (kind === "z") {
      if (Math.abs(ny) < TAP_DEADZONE) return;
      const dz = round4(Math.sign(-ny) * linStep);
      emit({ dx: 0, dy: 0, dz, droll: 0, dpitch: 0, dyaw: 0 });
      flashReadout("pos", `点按 Z ${dz > 0 ? "+" : ""}${(dz * 1000).toFixed(0)} mm`);
      return;
    }

    if (kind === "py") {
      const r = Math.hypot(nx, ny);
      if (r < TAP_DEADZONE) return;
      const [uPitchDown, uYawLeft] = snapCardinalOrUnit(ny, -nx);
      const dpitch = round4(uPitchDown * rotRad);
      const dyaw = round4(uYawLeft * rotRad);
      emit({ dx: 0, dy: 0, dz: 0, droll: 0, dpitch, dyaw });
      setPyRipple({ xPct: 50 + nx * 38, yPct: 50 + ny * 38, key: Date.now() });
      const pDeg = Math.round((dpitch * 180) / Math.PI);
      const yDeg = Math.round((dyaw * 180) / Math.PI);
      flashReadout("rot", `点按 俯仰${pDeg >= 0 ? "+" : ""}${pDeg}° · 偏航${yDeg >= 0 ? "+" : ""}${yDeg}°`);
      return;
    }

    if (Math.abs(nx) < TAP_DEADZONE) return;
    const droll = round4(Math.sign(-nx) * rotRad);
    emit({ dx: 0, dy: 0, dz: 0, droll, dpitch: 0, dyaw: 0 });
    flashReadout("rot", `点按 横滚 ${droll > 0 ? "+" : "-"}${rotDeg}°`);
  };

  const makePointerHandlers = (kind: PadKind) => ({
    onPointerDown: (e: React.PointerEvent<HTMLDivElement>) => {
      if (propsRef.current.disabled) return;
      if (gestureRef.current !== null) return;
      e.preventDefault();
      try {
        e.currentTarget.setPointerCapture(e.pointerId);
      } catch {
        // ignore synthetic events without pointer capture support
      }
      const { nx, ny } = readNormalized(kind, e.clientX, e.clientY);
      applyVisual(kind, nx, ny, true);

      const holdTimer = window.setTimeout(() => {
        const cur = gestureRef.current;
        if (!cur || cur.pointerId !== e.pointerId || cur.dragging) return;
        cur.holdTimer = null;
        startStreamingForActive();
      }, HOLD_THRESHOLD_MS);

      gestureRef.current = {
        kind,
        pointerId: e.pointerId,
        startX: e.clientX,
        startY: e.clientY,
        nx,
        ny,
        dragging: false,
        holdTimer,
      };
    },
    onPointerMove: (e: React.PointerEvent<HTMLDivElement>) => {
      const g = gestureRef.current;
      if (!g || g.pointerId !== e.pointerId || g.kind !== kind) return;
      e.preventDefault();
      const { nx, ny } = readNormalized(kind, e.clientX, e.clientY);
      g.nx = nx;
      g.ny = ny;
      applyVisual(kind, nx, ny, true);

      if (!g.dragging && Math.hypot(e.clientX - g.startX, e.clientY - g.startY) > DRAG_THRESHOLD_PX) {
        if (g.holdTimer !== null) {
          window.clearTimeout(g.holdTimer);
          g.holdTimer = null;
        }
        startStreamingForActive();
      }
    },
    onPointerUp: (e: React.PointerEvent<HTMLDivElement>) => {
      const g = gestureRef.current;
      if (!g || g.pointerId !== e.pointerId || g.kind !== kind) return;
      e.preventDefault();
      const wasDragging = g.dragging;
      const finalNx = g.nx;
      const finalNy = g.ny;
      stopActiveGesture(true);
      if (!wasDragging && !propsRef.current.disabled) {
        emitTapStep(kind, finalNx, finalNy);
      }
    },
    onPointerCancel: (e: React.PointerEvent<HTMLDivElement>) => {
      const g = gestureRef.current;
      if (!g || g.pointerId !== e.pointerId) return;
      stopActiveGesture(true);
    },
    onLostPointerCapture: (e: React.PointerEvent<HTMLDivElement>) => {
      const g = gestureRef.current;
      if (!g || g.pointerId !== e.pointerId) return;
      stopActiveGesture(true);
    },
    onContextMenu: (e: React.MouseEvent) => e.preventDefault(),
  });

  const isTool = frame === "tool";
  const xyLabels = isTool
    ? { top: "伸入", bottom: "退回", left: "左移", right: "右移" }
    : { top: "前 X+", bottom: "后 X−", left: "左 Y+", right: "右 Y−" };

  const xyPuckOffset = 50; // max px travel inside 144px pad (keeps puck inside ring)
  const pyPuckOffset = 42; // max px travel inside 124px pad
  const zTravelPx = 50;
  const rollTravelPx = 74;

  return (
    <div className={`trackpad-suite ${disabled ? "is-disabled" : ""}`} data-arm={side} data-frame={frame}>
      {/* Group 1: Position (2D XY Trackpad + Vertical Z Bar) */}
      <div className="tp-group">
        <div className="tp-group-head">
          <span className="tp-group-label">{isTool ? "位置 · 指尖系 (沿夹爪)" : "位置 · 基座系 (XY / Z)"}</span>
          <span className={`tp-readout mono ${posReadout ? "active" : ""}`}>
            {posReadout || `拖拽连续 · 点按 ${(stepLinM * 100).toFixed(0)}cm`}
          </span>
        </div>

        <div className="tp-pos-row">
          <div
            ref={xyRef}
            className={`tp-disk tp-disk-xy ${xyPuck.active ? "active" : ""}`}
            role="application"
            aria-label={`${side === "left" ? "左臂" : "右臂"} XY 平面触控盘`}
            {...makePointerHandlers("xy")}
          >
            <svg className="tp-svg" viewBox="-100 -100 200 200" aria-hidden="true">
              <circle cx="0" cy="0" r="50" className="tp-ring-inner" />
              <line x1="-88" y1="0" x2="88" y2="0" className="tp-cross" />
              <line x1="0" y1="-88" x2="0" y2="88" className="tp-cross" />
              {/* 4 subtle diagonal markers */}
              <circle cx="62" cy="-62" r="2.2" className="tp-diag-dot" />
              <circle cx="-62" cy="-62" r="2.2" className="tp-diag-dot" />
              <circle cx="62" cy="62" r="2.2" className="tp-diag-dot" />
              <circle cx="-62" cy="62" r="2.2" className="tp-diag-dot" />
              {xyPuck.active && (
                <line
                  x1="0"
                  y1="0"
                  x2={xyPuck.nx * 72}
                  y2={xyPuck.ny * 72}
                  className="tp-vec-line"
                />
              )}
            </svg>
            <span className="tp-cardinal tp-top">{xyLabels.top}</span>
            <span className="tp-cardinal tp-bottom">{xyLabels.bottom}</span>
            <span className="tp-cardinal tp-left">{xyLabels.left}</span>
            <span className="tp-cardinal tp-right">{xyLabels.right}</span>
            {xyRipple && (
              <span
                key={xyRipple.key}
                className="tp-ripple"
                style={{ left: `${xyRipple.xPct}%`, top: `${xyRipple.yPct}%` }}
              />
            )}
            <div
              className={`tp-puck ${xyPuck.active ? "dragging" : ""}`}
              style={{
                transform: `translate(calc(-50% + ${(xyPuck.nx * xyPuckOffset).toFixed(1)}px), calc(-50% + ${(xyPuck.ny * xyPuckOffset).toFixed(1)}px))`,
              }}
            >
              <span className="tp-puck-core" />
            </div>
          </div>

          <div
            ref={zRef}
            className={`tp-bar-v tp-bar-z ${zThumb.active ? "active" : ""}`}
            role="slider"
            aria-label={`${side === "left" ? "左臂" : "右臂"} Z 轴高度滑条`}
            aria-valuemin={-1}
            aria-valuemax={1}
            aria-valuenow={Number((-zThumb.ny).toFixed(2))}
            {...makePointerHandlers("z")}
          >
            <span className="tp-bar-cap tp-bar-top">{isTool ? "上" : "Z+"}</span>
            <span className="tp-bar-midline-h" />
            <span className="tp-bar-cap tp-bar-bottom">{isTool ? "下" : "Z−"}</span>
            <div
              className={`tp-thumb-h ${zThumb.active ? "dragging" : ""}`}
              style={{
                transform: `translate(-50%, calc(-50% + ${(zThumb.ny * zTravelPx).toFixed(1)}px))`,
              }}
            />
          </div>
        </div>
      </div>

      {/* Group 2: Orientation (2D Pitch/Yaw Trackpad + Horizontal Roll Bar) */}
      <div className="tp-group">
        <div className="tp-group-head">
          <span className="tp-group-label">{isTool ? "姿态 · 绕指尖 (Tool)" : "姿态 · 绕指尖 (Base)"}</span>
          <span className={`tp-readout mono ${rotReadout ? "active" : ""}`}>
            {rotReadout || `点按 ${stepRotDeg}°`}
          </span>
        </div>

        <div className="tp-rot-stack">
          <div
            ref={pyRef}
            className={`tp-disk tp-disk-rot ${pyPuck.active ? "active" : ""}`}
            role="application"
            aria-label={`${side === "left" ? "左臂" : "右臂"} 俯仰与偏航触控盘`}
            {...makePointerHandlers("py")}
          >
            <svg className="tp-svg" viewBox="-100 -100 200 200" aria-hidden="true">
              <circle cx="0" cy="0" r="50" className="tp-ring-inner" />
              <line x1="-88" y1="0" x2="88" y2="0" className="tp-cross" />
              <line x1="0" y1="-88" x2="0" y2="88" className="tp-cross" />
              <circle cx="62" cy="-62" r="2.2" className="tp-diag-dot" />
              <circle cx="-62" cy="-62" r="2.2" className="tp-diag-dot" />
              <circle cx="62" cy="62" r="2.2" className="tp-diag-dot" />
              <circle cx="-62" cy="62" r="2.2" className="tp-diag-dot" />
              {pyPuck.active && (
                <line
                  x1="0"
                  y1="0"
                  x2={pyPuck.nx * 72}
                  y2={pyPuck.ny * 72}
                  className="tp-vec-line"
                />
              )}
            </svg>
            <span className="tp-cardinal tp-top">仰</span>
            <span className="tp-cardinal tp-bottom">俯</span>
            <span className="tp-cardinal tp-left">左偏</span>
            <span className="tp-cardinal tp-right">右偏</span>
            {pyRipple && (
              <span
                key={pyRipple.key}
                className="tp-ripple"
                style={{ left: `${pyRipple.xPct}%`, top: `${pyRipple.yPct}%` }}
              />
            )}
            <div
              className={`tp-puck tp-puck-rot ${pyPuck.active ? "dragging" : ""}`}
              style={{
                transform: `translate(calc(-50% + ${(pyPuck.nx * pyPuckOffset).toFixed(1)}px), calc(-50% + ${(pyPuck.ny * pyPuckOffset).toFixed(1)}px))`,
              }}
            >
              <span className="tp-puck-core" />
            </div>
          </div>

          <div
            ref={rollRef}
            className={`tp-bar-h tp-bar-roll ${rollThumb.active ? "active" : ""}`}
            role="slider"
            aria-label={`${side === "left" ? "左臂" : "右臂"} 横滚滑条`}
            aria-valuemin={-1}
            aria-valuemax={1}
            aria-valuenow={Number((-rollThumb.nx).toFixed(2))}
            {...makePointerHandlers("roll")}
          >
            <span className="tp-bar-cap tp-bar-left">左滚 ↺</span>
            <span className="tp-bar-midline-v" />
            <span className="tp-bar-cap tp-bar-right">右滚 ↻</span>
            <div
              className={`tp-thumb-v ${rollThumb.active ? "dragging" : ""}`}
              style={{
                transform: `translate(calc(-50% + ${(rollThumb.nx * rollTravelPx).toFixed(1)}px), -50%)`,
              }}
            />
          </div>
        </div>
      </div>
    </div>
  );
};
