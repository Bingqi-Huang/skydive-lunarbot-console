"""Closed-loop force-threshold gripper controller shared by Real and Mock backends.

Implements intuitive tactile-free force-feedback grasping using the PiPER-X AgxGripper
feedback stream (width in m, gripping force in N, and FOC thermal/current status):

1. ``command_close(force_n)`` enters ``closing`` and smoothly drives the jaws inward toward
   ``0.0 m`` at controlled speed while capping firmware force at ``force_threshold_n``.
2. When measured force reaches the threshold (with stability confirmation so noise spikes
   don't false-trigger), it locks into ``holding`` at ``measured_width - hold_preload_m``
   (a gentle 2 mm elastic preload rather than slamming against 0 mm).
3. While ``holding``, if measured force drops below ``retighten_ratio * threshold`` (e.g.
   soft object compression or micro-slip), it automatically resumes gentle closing until
   measured force recovers to threshold and re-locks ``holding``.
4. If the jaws reach ``<= empty_width_m`` (2 mm) with low force, it transitions to
   ``closed_empty`` and drops command force to standby (0.5 N) to avoid coil overheating.
5. Hardware thermal/overcurrent faults immediately lock current width at standby force.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

GripperStateMode = Literal["open", "closing", "holding", "closed_empty", "positioning"]

_THERMAL_OVERCURRENT_TOKENS: tuple[str, ...] = ("过温", "过流", "overheat", "overcurrent")


def is_gripper_thermal_or_overcurrent_fault(fault_text: str | None) -> bool:
    """Return True when the gripper reports thermal overheating or overcurrent."""
    if not fault_text:
        return False
    low = str(fault_text).lower()
    return any(tok in low for tok in _THERMAL_OVERCURRENT_TOKENS)


@dataclass
class GripperTickOutput:
    """Command emitted by ``ForceGripperController.step()`` for the current 20 Hz tick."""

    should_send: bool
    cmd_width_m: float
    cmd_force_n: float
    state: GripperStateMode
    force_threshold_n: float
    note: str = ""


class ForceGripperController:
    """Per-arm 20 Hz closed-loop force-threshold gripper state machine."""

    def __init__(
        self,
        *,
        max_width_m: float = 0.10,
        default_force_n: float = 1.2,
        min_force_n: float = 0.5,
        max_force_n: float = 3.0,
        close_speed_mps: float = 0.08,
        retighten_speed_mps: float = 0.025,
        hold_preload_m: float = 0.002,
        force_reach_ratio: float = 0.90,
        retighten_ratio: float = 0.75,
        contact_confirm_s: float = 0.12,
        retighten_confirm_s: float = 0.10,
        empty_width_m: float = 0.002,
        empty_confirm_s: float = 0.20,
        initial_width_m: float = 0.0,
    ) -> None:
        self.max_width_m = max(0.01, float(max_width_m))
        self.min_force_n = float(min_force_n)
        self.max_force_n = float(max_force_n)
        self.force_threshold_n = self._clamp_force(default_force_n)
        self.close_speed_mps = max(0.005, float(close_speed_mps))
        self.retighten_speed_mps = max(0.005, float(retighten_speed_mps))
        self.hold_preload_m = max(0.0, float(hold_preload_m))
        self.force_reach_ratio = float(force_reach_ratio)
        self.retighten_ratio = float(retighten_ratio)
        self.contact_confirm_s = max(0.0, float(contact_confirm_s))
        self.retighten_confirm_s = max(0.0, float(retighten_confirm_s))
        self.empty_width_m = max(0.0005, float(empty_width_m))
        self.empty_confirm_s = max(0.0, float(empty_confirm_s))

        init_w = self._clamp_width(initial_width_m)
        self.state: GripperStateMode = "open" if init_w >= self.max_width_m - 0.005 else "closed_empty"
        self.cmd_width_m: float = init_w
        self.cmd_force_n: float = self.min_force_n
        self._retightening: bool = False
        self._contact_accum_s: float = 0.0
        self._low_force_accum_s: float = 0.0
        self._empty_accum_s: float = 0.0
        self._prev_measured_width_m: float = init_w
        self._last_sent_width_m: float = init_w
        self._last_sent_force_n: float = self.min_force_n
        self._pending_initial_send: bool = False
        self._thermal_warned: bool = False

    def _clamp_width(self, width_m: float) -> float:
        return round(max(0.0, min(self.max_width_m, float(width_m))), 4)

    def _clamp_force(self, force_n: float) -> float:
        return round(max(self.min_force_n, min(self.max_force_n, float(force_n))), 2)

    def _reset_timers(self) -> None:
        self._contact_accum_s = 0.0
        self._low_force_accum_s = 0.0
        self._empty_accum_s = 0.0

    def command_open(self, force_n: float | None = None) -> GripperTickOutput:
        if force_n is not None:
            self.force_threshold_n = self._clamp_force(force_n)
        self.state = "open"
        self._retightening = False
        self._thermal_warned = False
        self._reset_timers()
        self.cmd_width_m = self.max_width_m
        self.cmd_force_n = self.min_force_n
        self._last_sent_width_m = self.cmd_width_m
        self._last_sent_force_n = self.cmd_force_n
        self._pending_initial_send = False
        return GripperTickOutput(
            should_send=True,
            cmd_width_m=self.cmd_width_m,
            cmd_force_n=self.cmd_force_n,
            state=self.state,
            force_threshold_n=self.force_threshold_n,
            note="张开夹爪",
        )

    def command_close(
        self,
        measured_width_m: float,
        measured_force_n: float = 0.0,
        force_n: float | None = None,
        fault_text: str = "",
    ) -> GripperTickOutput:
        if force_n is not None:
            self.force_threshold_n = self._clamp_force(force_n)
        meas_w = self._clamp_width(measured_width_m)
        meas_f = abs(float(measured_force_n))
        self._prev_measured_width_m = meas_w
        self._reset_timers()

        if is_gripper_thermal_or_overcurrent_fault(fault_text):
            self._retightening = False
            self._thermal_warned = True
            self.cmd_width_m = meas_w
            self.cmd_force_n = self.min_force_n
            self._last_sent_width_m = self.cmd_width_m
            self._last_sent_force_n = self.cmd_force_n
            self.state = "holding" if meas_w > self.empty_width_m else "closed_empty"
            return GripperTickOutput(
                should_send=True,
                cmd_width_m=self.cmd_width_m,
                cmd_force_n=self.cmd_force_n,
                state=self.state,
                force_threshold_n=self.force_threshold_n,
                note=f"夹爪保护降力保持 ({fault_text})",
            )

        self._thermal_warned = False

        # If already firmly holding at or above the requested threshold, update hold force in place
        if self.state == "holding" and meas_w > self.empty_width_m and meas_f >= self.force_threshold_n * self.force_reach_ratio:
            self.cmd_width_m = self._clamp_width(meas_w - self.hold_preload_m)
            self.cmd_force_n = self.force_threshold_n
            self._last_sent_width_m = self.cmd_width_m
            self._last_sent_force_n = self.cmd_force_n
            return GripperTickOutput(
                should_send=True,
                cmd_width_m=self.cmd_width_m,
                cmd_force_n=self.cmd_force_n,
                state=self.state,
                force_threshold_n=self.force_threshold_n,
                note=f"已夹持 ({meas_w * 1000:.0f}mm · {meas_f:.2f}N)",
            )

        self.state = "closing"
        self._retightening = False
        # Start smoothly just inside current measured width so firmware begins closing right away
        step0 = min(self.close_speed_mps * 0.05, 0.006)
        self.cmd_width_m = self._clamp_width(max(0.0, meas_w - step0))
        self.cmd_force_n = self.force_threshold_n
        self._last_sent_width_m = self.cmd_width_m
        self._last_sent_force_n = self.cmd_force_n
        return GripperTickOutput(
            should_send=True,
            cmd_width_m=self.cmd_width_m,
            cmd_force_n=self.cmd_force_n,
            state=self.state,
            force_threshold_n=self.force_threshold_n,
            note=f"力反馈闭合中 (目标 ≥ {self.force_threshold_n:.1f}N)",
        )

    def command_set_width(
        self,
        width_m: float,
        force_n: float | None = None,
        measured_width_m: float | None = None,
        fault_text: str = "",
    ) -> GripperTickOutput:
        if force_n is not None:
            self.force_threshold_n = self._clamp_force(force_n)
        self._retightening = False
        self._reset_timers()
        target_w = self._clamp_width(width_m)
        if target_w >= self.max_width_m - 0.003:
            self.state = "open"
        elif target_w <= self.empty_width_m:
            self.state = "closed_empty"
        else:
            self.state = "positioning"

        if is_gripper_thermal_or_overcurrent_fault(fault_text) and target_w < self.max_width_m - 0.003:
            self._thermal_warned = True
            hold_w = self._clamp_width(measured_width_m) if measured_width_m is not None else target_w
            self.cmd_width_m = hold_w
            self.cmd_force_n = self.min_force_n
            self._last_sent_width_m = self.cmd_width_m
            self._last_sent_force_n = self.cmd_force_n
            return GripperTickOutput(
                should_send=True,
                cmd_width_m=self.cmd_width_m,
                cmd_force_n=self.cmd_force_n,
                state=self.state,
                force_threshold_n=self.force_threshold_n,
                note=f"夹爪保护降力 ({fault_text})",
            )

        self._thermal_warned = False
        self.cmd_width_m = target_w
        self.cmd_force_n = self.force_threshold_n if target_w < self.max_width_m - 0.003 else self.min_force_n
        self._last_sent_width_m = self.cmd_width_m
        self._last_sent_force_n = self.cmd_force_n
        return GripperTickOutput(
            should_send=True,
            cmd_width_m=self.cmd_width_m,
            cmd_force_n=self.cmd_force_n,
            state=self.state,
            force_threshold_n=self.force_threshold_n,
            note=f"设定宽度 {target_w * 1000:.0f}mm",
        )

    def halt_on_estop(self, measured_width_m: float) -> None:
        """Freeze closed-loop advancement on E-Stop/watchdog without opening a grasped object."""
        meas_w = self._clamp_width(measured_width_m)
        self._reset_timers()
        self._retightening = False
        if self.state == "closing":
            self.state = "closed_empty" if meas_w <= self.empty_width_m else "positioning"
            self.cmd_width_m = meas_w

    def halt_on_feedback_loss(self, measured_width_m: float) -> None:
        """Freeze gripper advancement when encoder/force feedback is missing or stale."""
        meas_w = self._clamp_width(measured_width_m)
        self._reset_timers()
        self._retightening = False
        if self.state == "closing" or (self.state == "closed_empty" and meas_w > self.empty_width_m):
            self.state = "positioning"
            self.cmd_width_m = meas_w

    def sync_passive(self, measured_width_m: float) -> None:
        """Synchronize passive state after hardware reconnect or preset fold."""
        meas_w = self._clamp_width(measured_width_m)
        self._prev_measured_width_m = meas_w
        if self.state not in ("closing", "holding"):
            if meas_w >= self.max_width_m - 0.005:
                self.state = "open"
            elif meas_w <= self.empty_width_m:
                self.state = "closed_empty"
            else:
                self.state = "positioning"

    def step(
        self,
        dt: float,
        measured_width_m: float,
        measured_force_n: float,
        fault_text: str = "",
    ) -> GripperTickOutput:
        """Advance closed-loop force-threshold control by one tick (dt ≈ 0.05 s)."""
        dt_s = max(0.005, float(dt))
        meas_w = self._clamp_width(measured_width_m)
        meas_f = abs(float(measured_force_n))
        width_delta = abs(meas_w - self._prev_measured_width_m)
        self._prev_measured_width_m = meas_w

        # Thermal / overcurrent protection: never keep pushing inward or holding high force during a hardware fault
        if is_gripper_thermal_or_overcurrent_fault(fault_text):
            if self.state in ("closing", "holding", "positioning"):
                self._retightening = False
                self._reset_timers()
                self.cmd_width_m = meas_w
                self.cmd_force_n = self.min_force_n
                should_send = not self._thermal_warned or self._last_sent_force_n > self.min_force_n + 1e-3
                self._thermal_warned = True
                if should_send:
                    self._last_sent_width_m = self.cmd_width_m
                    self._last_sent_force_n = self.cmd_force_n
                if self.state == "closing":
                    self.state = "holding" if meas_w > self.empty_width_m else "closed_empty"
                return GripperTickOutput(
                    should_send=should_send,
                    cmd_width_m=self.cmd_width_m,
                    cmd_force_n=self.cmd_force_n,
                    state=self.state,
                    force_threshold_n=self.force_threshold_n,
                    note=f"夹爪保护降力保持 ({fault_text})",
                )

        if self.state == "closing":
            reach_thresh = self.force_threshold_n * self.force_reach_ratio
            # 1. Force reached threshold on an object -> confirm & lock into holding
            if meas_f >= reach_thresh and meas_w > self.empty_width_m:
                self._empty_accum_s = 0.0
                if meas_f >= self.force_threshold_n * 1.05:
                    self._contact_accum_s = self.contact_confirm_s
                elif width_delta <= 0.0015 or meas_f >= self.force_threshold_n:
                    self._contact_accum_s += dt_s
                else:
                    self._contact_accum_s += 0.5 * dt_s

                if self._contact_accum_s >= self.contact_confirm_s:
                    self.state = "holding"
                    self._retightening = False
                    self._reset_timers()
                    self.cmd_width_m = self._clamp_width(max(0.0, meas_w - self.hold_preload_m))
                    self.cmd_force_n = self.force_threshold_n
                    return self._emit_if_changed(
                        f"已达到夹持力阈值 ({meas_f:.2f}N ≥ {self.force_threshold_n:.1f}N)，锁定保持 ({meas_w * 1000:.0f}mm)"
                    )
                # Hold current command while confirming contact (do not advance further into the object)
                return GripperTickOutput(
                    should_send=False,
                    cmd_width_m=self.cmd_width_m,
                    cmd_force_n=self.cmd_force_n,
                    state=self.state,
                    force_threshold_n=self.force_threshold_n,
                )

            self._contact_accum_s = 0.0

            # 2. Reached 0 mm without force -> empty close, drop force to low standby
            if meas_w <= self.empty_width_m and self.cmd_width_m <= self.empty_width_m and meas_f < self.force_threshold_n * 0.5:
                self._empty_accum_s += dt_s
                if self._empty_accum_s >= self.empty_confirm_s:
                    self.state = "closed_empty"
                    self._retightening = False
                    self._reset_timers()
                    self.cmd_width_m = 0.0
                    self.cmd_force_n = self.min_force_n
                    return self._emit_if_changed("夹爪已完全闭合（未检测到物体）", force_send=True)
                return GripperTickOutput(
                    should_send=False,
                    cmd_width_m=self.cmd_width_m,
                    cmd_force_n=self.cmd_force_n,
                    state=self.state,
                    force_threshold_n=self.force_threshold_n,
                )

            self._empty_accum_s = 0.0

            # 3. Continue closing smoothly inward (keep command within a small lead ahead of measured jaws)
            speed = self.retighten_speed_mps if self._retightening else self.close_speed_mps
            max_lead = 0.008 if not self._retightening else 0.004
            next_w = max(0.0, min(self.cmd_width_m - speed * dt_s, meas_w - speed * dt_s))
            next_w = max(next_w, meas_w - max_lead)
            self.cmd_width_m = self._clamp_width(next_w)
            self.cmd_force_n = self.force_threshold_n
            return self._emit_if_changed()

        if self.state == "holding":
            low_thresh = self.force_threshold_n * self.retighten_ratio
            if meas_f < low_thresh:
                self._low_force_accum_s += dt_s
                if self._low_force_accum_s >= self.retighten_confirm_s:
                    if meas_w <= self.empty_width_m:
                        self.state = "closed_empty"
                        self._reset_timers()
                        self.cmd_width_m = 0.0
                        self.cmd_force_n = self.min_force_n
                        return self._emit_if_changed("夹持物体脱落（已空合）", force_send=True)
                    # Force dropped below threshold -> resume gentle closing to recover grasp force
                    self.state = "closing"
                    self._retightening = True
                    self._reset_timers()
                    step_in = self.retighten_speed_mps * dt_s
                    self.cmd_width_m = self._clamp_width(max(0.0, min(self.cmd_width_m, meas_w) - step_in))
                    self.cmd_force_n = self.force_threshold_n
                    return self._emit_if_changed(
                        f"夹持力下降 ({meas_f:.2f}N < {low_thresh:.2f}N)，自动补紧中",
                        force_send=True,
                    )
            else:
                self._low_force_accum_s = 0.0

            return GripperTickOutput(
                should_send=False,
                cmd_width_m=self.cmd_width_m,
                cmd_force_n=self.cmd_force_n,
                state=self.state,
                force_threshold_n=self.force_threshold_n,
            )

        # open / closed_empty / positioning -> passive
        return GripperTickOutput(
            should_send=False,
            cmd_width_m=self.cmd_width_m,
            cmd_force_n=self.cmd_force_n,
            state=self.state,
            force_threshold_n=self.force_threshold_n,
        )

    def _emit_if_changed(self, note: str = "", *, force_send: bool = False) -> GripperTickOutput:
        changed = (
            force_send
            or abs(self.cmd_width_m - self._last_sent_width_m) >= 0.0005
            or abs(self.cmd_force_n - self._last_sent_force_n) >= 0.05
        )
        if changed:
            self._last_sent_width_m = self.cmd_width_m
            self._last_sent_force_n = self.cmd_force_n
        return GripperTickOutput(
            should_send=changed,
            cmd_width_m=self.cmd_width_m,
            cmd_force_n=self.cmd_force_n,
            state=self.state,
            force_threshold_n=self.force_threshold_n,
            note=note,
        )
