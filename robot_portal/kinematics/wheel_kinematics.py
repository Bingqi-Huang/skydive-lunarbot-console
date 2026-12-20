"""Four-Wheel Independent Steering & Drive (4WIS/4WID) kinematics for AgileX Ranger Mini 3.0.

Uses exact CAD kingpin coordinates (in base_link, meters) and nominal tire radius R = 0.100 m
matching ``assets/mjcf/lunarbot_full.xml`` and ``assets/urdf/lunarbot_full.urdf``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

# Exact CAD steering kingpin XY positions in base_link [m]: [fl, fr, rl, rr]
WHEEL_ORDER: tuple[str, str, str, str] = ("fl", "fr", "rl", "rr")
KINGPIN_XY_M: tuple[tuple[float, float], ...] = (
    (0.246, 0.185142),   # fl
    (0.246, -0.185142),  # fr
    (-0.248, 0.187215),  # rl
    (-0.248, -0.187214), # rr
)
WHEEL_RADIUS_M: float = 0.100
STEER_LIMIT_RAD: float = 2.1
MAX_STEER_SLEW_RPS: float = 8.0


def _wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class WheelKinematicsState:
    steering_rad: list[float]
    spin_rad: list[float]
    omega_rps: list[float]


class FourWheelSteeringKinematics:
    """Stateful 4WIS swerve-drive kinematics mapping body twist (vx, vy, wz) -> wheel angles."""

    def __init__(
        self,
        wheel_radius_m: float = WHEEL_RADIUS_M,
        steer_limit_rad: float = STEER_LIMIT_RAD,
        max_steer_slew_rps: float = MAX_STEER_SLEW_RPS,
    ) -> None:
        self._r = float(wheel_radius_m)
        self._steer_lim = float(steer_limit_rad)
        self._max_slew = float(max_steer_slew_rps)
        self._steering = [0.0, 0.0, 0.0, 0.0]
        self._spin = [0.0, 0.0, 0.0, 0.0]
        self._omega = [0.0, 0.0, 0.0, 0.0]

    @property
    def steering_rad(self) -> list[float]:
        return [round(v, 5) for v in self._steering]

    @property
    def spin_rad(self) -> list[float]:
        return [round(v, 5) for v in self._spin]

    def reset(self) -> None:
        self._steering = [0.0, 0.0, 0.0, 0.0]
        self._spin = [0.0, 0.0, 0.0, 0.0]
        self._omega = [0.0, 0.0, 0.0, 0.0]

    def step(self, vx: float, vy: float, wz: float, dt: float) -> WheelKinematicsState:
        """Advance wheel steering & rolling angles for body velocity (vx, vy, wz) over dt [s]."""
        moving = abs(vx) > 1e-4 or abs(vy) > 1e-4 or abs(wz) > 1e-4
        if not moving:
            self._omega = [0.0, 0.0, 0.0, 0.0]
            return WheelKinematicsState(
                steering_rad=self.steering_rad,
                spin_rad=self.spin_rad,
                omega_rps=list(self._omega),
            )

        max_dsteer = self._max_slew * max(dt, 1e-3)
        for idx, (kx, ky) in enumerate(KINGPIN_XY_M):
            v_ix = vx - wz * ky
            v_iy = vy + wz * kx
            speed = math.hypot(v_ix, v_iy)
            if speed < 1e-5:
                self._omega[idx] = 0.0
                continue

            raw_ang = math.atan2(v_iy, v_ix)
            cur = self._steering[idx]

            # Evaluate direct angle vs 180-deg flipped angle (with reversed wheel spin)
            # Pick the feasible candidate inside [-steer_lim, +steer_lim] closest to current angle.
            candidates: list[tuple[float, float]] = []
            for ang, sign in ((raw_ang, 1.0), (_wrap_pi(raw_ang + math.pi), -1.0)):
                if -self._steer_lim - 1e-6 <= ang <= self._steer_lim + 1e-6:
                    clamped_ang = max(-self._steer_lim, min(self._steer_lim, ang))
                    candidates.append((clamped_ang, sign))

            if candidates:
                tgt_ang, spin_sign = min(candidates, key=lambda c: abs(_wrap_pi(c[0] - cur)))
            else:
                tgt_ang = max(-self._steer_lim, min(self._steer_lim, raw_ang))
                spin_sign = 1.0

            diff = tgt_ang - cur
            if abs(diff) > max_dsteer:
                next_steer = cur + math.copysign(max_dsteer, diff)
            else:
                next_steer = tgt_ang
            self._steering[idx] = max(-self._steer_lim, min(self._steer_lim, next_steer))

            # Cosine-weighted wheel speed while steering aligns to target heading
            align = math.cos(self._steering[idx] - tgt_ang)
            omega = spin_sign * (speed / self._r) * align
            self._omega[idx] = omega
            self._spin[idx] += omega * dt

        return WheelKinematicsState(
            steering_rad=self.steering_rad,
            spin_rad=self.spin_rad,
            omega_rps=[round(w, 4) for w in self._omega],
        )
