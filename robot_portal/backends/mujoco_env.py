"""Cross-platform (macOS + Linux, CPU-capable, zero-GPU-required) MuJoCo GL configuration.

MUST be called before the very first ``import mujoco`` in the Python process, because
``mujoco.rendering.classic.gl_context`` reads ``MUJOCO_GL`` once at import time.
"""

from __future__ import annotations

import ctypes.util
import os
import platform
from pathlib import Path

_CONFIGURED = False


def configure_mujoco_gl() -> str:
    """Configure MUJOCO_GL for headless/CPU-safe rendering on macOS and Linux."""
    global _CONFIGURED
    if _CONFIGURED:
        return os.environ.get("MUJOCO_GL", "")
    _CONFIGURED = True

    if os.environ.get("MUJOCO_GL"):
        return os.environ["MUJOCO_GL"]

    system = platform.system()
    if system == "Darwin":
        # macOS native CoreOpenGL offscreen context: works on Apple Silicon & Intel without discrete GPU
        # and does not require AppKit main-thread windowing like GLFW.
        os.environ["MUJOCO_GL"] = "cgl"
        return "cgl"

    if system == "Linux":
        force_cpu = os.environ.get("LUNARBOT_CPU_GL", "").lower() in ("1", "true", "yes")
        has_nvidia = Path("/dev/nvidia0").exists()
        has_osmesa = bool(ctypes.util.find_library("OSMesa"))
        has_egl = bool(ctypes.util.find_library("EGL"))

        if force_cpu and has_osmesa:
            os.environ["MUJOCO_GL"] = "osmesa"
            return "osmesa"

        if has_egl:
            os.environ["MUJOCO_GL"] = "egl"
            mesa_icd = Path("/usr/share/glvnd/egl_vendor.d/50_mesa.json")
            if (force_cpu or not has_nvidia) and mesa_icd.exists():
                os.environ.setdefault("__EGL_VENDOR_LIBRARY_FILENAMES", str(mesa_icd))
                os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
            return "egl"

        if has_osmesa:
            os.environ["MUJOCO_GL"] = "osmesa"
            return "osmesa"

        # No EGL/OSMesa installed: let MuJoCo fall back to GLFW if DISPLAY exists, else CPU fallback handles rendering
        return ""

    return ""
