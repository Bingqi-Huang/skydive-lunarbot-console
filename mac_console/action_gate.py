"""Explicit READY / BUSY / ESTOP action gate and audit history tailored for ChatGPT Skydive."""

from __future__ import annotations

import asyncio
import time
import uuid
from collections import deque
from dataclasses import dataclass
from typing import Literal

from shared.protocol import ActionReceipt


@dataclass
class ActionLogEntry:
    timestamp_ms: int
    request_id: str
    cmd: str
    ok: bool
    message: str
    clamped: bool = False


class ActionGate:
    """Serializes discrete robot motions so Skydive always sees truthful READY / BUSY state."""

    def __init__(self, history_limit: int = 40) -> None:
        self._lock = asyncio.Lock()
        self._state: Literal["READY", "BUSY", "ESTOP", "ERROR"] = "READY"
        self._last_summary: str = "系统就绪"
        self._history: deque[ActionLogEntry] = deque(maxlen=history_limit)

    @property
    def state(self) -> Literal["READY", "BUSY", "ESTOP", "ERROR"]:
        return self._state

    @property
    def last_summary(self) -> str:
        return self._last_summary

    def new_request_id(self) -> str:
        return uuid.uuid4().hex[:10]

    def set_estop(self, active: bool, summary: str | None = None) -> None:
        self._state = "ESTOP" if active else "READY"
        if summary:
            self._last_summary = summary

    def record(self, receipt: ActionReceipt, *, add_to_history: bool = True) -> None:
        self._last_summary = receipt.message or receipt.cmd
        if not add_to_history and receipt.ok and not receipt.clamped:
            return
        self._history.appendleft(
            ActionLogEntry(
                timestamp_ms=int(time.time() * 1000),
                request_id=receipt.request_id,
                cmd=receipt.cmd,
                ok=receipt.ok,
                message=receipt.message,
                clamped=receipt.clamped,
            )
        )

    def get_history(self) -> list[dict]:
        return [
            {
                "timestamp_ms": item.timestamp_ms,
                "request_id": item.request_id,
                "cmd": item.cmd,
                "ok": item.ok,
                "message": item.message,
                "clamped": item.clamped,
            }
            for item in self._history
        ]

    async def execute_locked(
        self,
        coro_fn,
        *,
        bypass_lock: bool = False,
        record_history: bool = True,
    ) -> ActionReceipt:
        """Run a command coroutine while maintaining explicit BUSY -> READY transitions."""
        if bypass_lock:
            receipt = await coro_fn()
            self.record(receipt, add_to_history=record_history)
            return receipt

        async with self._lock:
            prev_estop = self._state == "ESTOP"
            if not prev_estop:
                self._state = "BUSY"
            try:
                receipt = await coro_fn()
                self.record(receipt, add_to_history=record_history)
                if not prev_estop:
                    self._state = "READY"
                return receipt
            except Exception as exc:
                self._state = "ERROR"
                err_receipt = ActionReceipt(
                    request_id=self.new_request_id(),
                    ok=False,
                    cmd="error",
                    message=f"指令执行异常: {exc}",
                )
                self.record(err_receipt, add_to_history=True)
                self._state = "READY"
                return err_receipt
