"""Configuration loader for robot_portal and mac_console."""

from __future__ import annotations

import os
from pathlib import Path
from typing import Any

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent


def load_robot_config(config_path: str | Path | None = None) -> dict[str, Any]:
    """Load configs/robot.yaml if present, else fall back to configs/robot.example.yaml."""
    candidates: list[Path] = []
    if config_path is not None:
        candidates.append(Path(config_path))
    env_path = os.getenv("LUNARBOT_CONFIG")
    if env_path:
        candidates.append(Path(env_path))
    candidates.extend(
        [
            REPO_ROOT / "configs" / "robot.yaml",
            REPO_ROOT / "configs" / "robot.example.yaml",
        ]
    )

    chosen = next((p for p in candidates if p.exists()), None)
    if chosen is None:
        raise FileNotFoundError(f"No robot config found in {[str(p) for p in candidates]}")

    with chosen.open("r", encoding="utf-8") as fh:
        data: dict[str, Any] = yaml.safe_load(fh) or {}

    # Environment overrides for quick deployment switching
    net = data.setdefault("network", {})
    if os.getenv("PORTAL_HOST"):
        net["portal_host"] = os.environ["PORTAL_HOST"]
    if os.getenv("PORTAL_PORT"):
        net["portal_port"] = int(os.environ["PORTAL_PORT"])
    if os.getenv("MAC_CONSOLE_HOST"):
        net["mac_console_host"] = os.environ["MAC_CONSOLE_HOST"]
    if os.getenv("MAC_CONSOLE_PORT"):
        net["mac_console_port"] = int(os.environ["MAC_CONSOLE_PORT"])

    backend = data.setdefault("backend", {})
    if os.getenv("LUNARBOT_BACKEND"):
        backend["mode"] = os.environ["LUNARBOT_BACKEND"]
    if os.getenv("LUNARBOT_NAV_DRIVER"):
        backend["nav_driver"] = os.environ["LUNARBOT_NAV_DRIVER"]

    navis = data.setdefault("navis", {})
    if os.getenv("LUNARBOT_NAVIS_HOST"):
        navis["host"] = os.environ["LUNARBOT_NAVIS_HOST"]

    arms = data.setdefault("arms", {})
    if os.getenv("LUNARBOT_ARMS_DRIVER"):
        arms["driver"] = os.environ["LUNARBOT_ARMS_DRIVER"]

    lift = data.setdefault("lift", {})
    if os.getenv("LUNARBOT_LIFT_DRIVER"):
        lift["driver"] = os.environ["LUNARBOT_LIFT_DRIVER"]

    return data
