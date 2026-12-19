"""Page 4 reserved voice & local-LLM tool bus (ASR / Ollama / MLX / TTS integration hook)."""

from __future__ import annotations

import re
from typing import Any, Awaitable, Callable

from pydantic import BaseModel

from mac_console.semantic_map import SemanticMapStore
from shared.protocol import (
    AnnotateSemanticRequest,
    CommandEnvelope,
    EStopCommand,
    NavGoalCommand,
)


class VoiceSimulateRequest(BaseModel):
    text: str


ROBOT_TOOL_SCHEMAS: list[dict[str, Any]] = [
    {
        "name": "base_move",
        "description": "持续发送 Ranger Mini 四轮独立转向底盘的全向合成速度矢量 (vx, vy, wz)",
        "parameters": {"vx": "float (m/s)", "vy": "float (m/s)", "wz": "float (rad/s)"},
    },
    {
        "name": "annotate_semantic_landmark",
        "description": "将当前视角或前方物体写入语义地图，并持久化到 Mac 本地语义库",
        "parameters": {"name": "string", "mode": "front | here | camera_click", "note": "string"},
    },
    {
        "name": "navigate_to_landmark",
        "description": "按语义地标名检索坐标并向机载导航模块下发自主导航目标点",
        "parameters": {"landmark_name": "string"},
    },
    {
        "name": "arm_twist",
        "description": "持续控制左/右 PiperX 机械臂末端相对于 base 坐标系的 6 自由度微分速度 (vx, vy, vz, wx, wy, wz)",
        "parameters": {"arm": "left | right", "vx": "float", "vy": "float", "vz": "float", "wx": "float", "wy": "float", "wz": "float"},
    },
    {
        "name": "emergency_stop",
        "description": "立即触发全局急停，切断底盘和双臂运动",
        "parameters": {"reason": "string"},
    },
]


class VoiceInteractionBus:
    """Placeholder voice/LLM orchestrator backed by the exact same robot tools as the GUI."""

    def __init__(
        self,
        semantic_store: SemanticMapStore,
        dispatch_command: Callable[[CommandEnvelope], Awaitable[Any]],
        annotate_fn: Callable[[AnnotateSemanticRequest], Awaitable[Any]],
    ) -> None:
        self.semantic_store = semantic_store
        self._dispatch = dispatch_command
        self._annotate = annotate_fn

    def status(self) -> dict[str, Any]:
        return {
            "asr": {"engine": "mlx-whisper / SenseVoice", "status": "reserved"},
            "llm": {"engine": "Ollama / MLX-LM (Tool Calling)", "status": "reserved"},
            "tts": {"engine": "Kokoro / Qwen3-TTS", "status": "reserved"},
            "tools": ROBOT_TOOL_SCHEMAS,
        }

    async def handle_simulated_utterance(self, text: str) -> dict[str, Any]:
        """Lightweight rule-based router proving Page 4 -> Tool Bus -> Semantic Map / Nav wiring."""
        utterance = text.strip()
        if not utterance:
            return {"reply": "请输入模拟语音指令。", "tool_called": None}

        if any(k in utterance for k in ("急停", "停下", "停止", "estop")):
            receipt = await self._dispatch(
                CommandEnvelope(request_id="voice_estop", payload=EStopCommand(engage=True, reason="voice"))
            )
            return {"reply": f"已通过语音总线触发急停：{receipt.message}", "tool_called": "emergency_stop"}

        # Annotate pattern: "记住这里是X" / "标注前方是X" / "这是X"
        m_tag = re.search(r"(?:记住|标注|标记)(?:这里|当前位置|前方|眼前)?(?:是|为)?\s*([^\s，。,.!！]+)", utterance)
        if m_tag:
            name = m_tag.group(1)
            mode = "here" if ("这里" in utterance or "当前位置" in utterance) else "front"
            lm = await self._annotate(
                AnnotateSemanticRequest(
                    name=name,
                    mode=mode,  # type: ignore[arg-type]
                    note=f"语音口述: {utterance}",
                )
            )
            return {
                "reply": f"已将「{lm.name}」写入语义地图，坐标 ({lm.x:.2f}, {lm.y:.2f})。",
                "tool_called": "annotate_semantic_landmark",
                "result": lm.model_dump(),
            }

        # Navigate pattern: "去X" / "导航到X" / "前往X"
        m_nav = re.search(r"(?:去|前往|导航到|导航去)\s*([^\s，。,.!！]+)", utterance)
        if m_nav:
            target_name = m_nav.group(1)
            lm = self.semantic_store.find_by_name(target_name)
            if lm is None:
                return {
                    "reply": f"语义地图中未找到「{target_name}」，请先在探索页或通过语音标注该位置。",
                    "tool_called": "navigate_to_landmark",
                }
            receipt = await self._dispatch(
                CommandEnvelope(
                    request_id="voice_nav",
                    payload=NavGoalCommand(x=lm.x, y=lm.y, yaw=lm.yaw, label=lm.name),
                )
            )
            return {
                "reply": f"已下发导航目标「{lm.name}」({lm.x:.2f}, {lm.y:.2f})：{receipt.message}",
                "tool_called": "navigate_to_landmark",
                "result": receipt.model_dump(),
            }

        return {
            "reply": (
                f"已收到语音文本「{utterance}」。当前为 Page 4 预留模拟总线，"
                "可试着说「记住前方是茶水间」「前往茶水间」或「急停」来验证工具调用链路。"
            ),
            "tool_called": None,
        }
