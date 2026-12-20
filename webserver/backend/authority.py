from __future__ import annotations

import time
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Callable, Dict, List, Optional


class OperatingMode(str, Enum):
    TELEOP = "TELEOP"
    AUTONOMOUS = "AUTONOMOUS"
    STOPPED = "STOPPED"
    FAULTED = "FAULTED"


@dataclass
class TwistCommand:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


@dataclass
class ActiveTask:
    task_id: str
    action: str
    target: str
    status: str = "running"  # pending | running | completed | cancelled | failed
    step: str = ""
    progress: float = 0.0
    failure_reason: Optional[str] = None


class ControlAuthority:
    """Server-side control authority enforcing mode transitions, software stop latching,
    manual takeover over autonomous tasks, and the teleop deadman watchdog."""

    def __init__(
        self,
        watchdog_ms: int = 500,
        on_event: Optional[Callable[[str, Dict[str, Any]], None]] = None,
    ) -> None:
        self.watchdog_s = watchdog_ms / 1000.0
        self._on_event = on_event

        self.confirmed_mode: OperatingMode = OperatingMode.TELEOP
        self.pending_mode: Optional[OperatingMode] = None
        self.stop_latched: bool = False
        self.stop_reason: Optional[str] = None
        self.faults: List[str] = []

        self.active_control_source: str = "none"
        self.deadman_engaged: bool = False
        self.speed_limit: float = 0.6
        self.current_twist: TwistCommand = TwistCommand()
        self.last_teleop_at: float = 0.0
        self.watchdog_triggered: bool = False

        self.active_task: Optional[ActiveTask] = None

    def _emit(self, event_type: str, payload: Dict[str, Any]) -> None:
        if self._on_event:
            self._on_event(event_type, payload)

    def software_stop(self, reason: str = "Operator Software Stop") -> Dict[str, Any]:
        """Immediately zero velocity, cancel any autonomous task, and latch STOPPED.
        Go2 remains standing; physical E-stop handles motor power cut / Damp."""
        self.current_twist = TwistCommand()
        self.deadman_engaged = False
        self.stop_latched = True
        self.stop_reason = reason
        self.pending_mode = None
        self.confirmed_mode = OperatingMode.STOPPED

        if self.active_task and self.active_task.status in ("pending", "running"):
            self.active_task.status = "cancelled"
            self.active_task.failure_reason = f"Cancelled by software stop: {reason}"
            self._emit("task_cancelled", {"task_id": self.active_task.task_id, "reason": reason})

        self._emit("mode_change", {"mode": self.confirmed_mode.value, "reason": reason})
        return self.snapshot()

    def clear_stop(self) -> Dict[str, Any]:
        """Explicitly clear the software stop latch and return to TELEOP with zero velocity."""
        if self.faults:
            self.confirmed_mode = OperatingMode.FAULTED
            return self.snapshot()
        self.stop_latched = False
        self.stop_reason = None
        self.current_twist = TwistCommand()
        self.confirmed_mode = OperatingMode.TELEOP
        self.pending_mode = None
        self._emit("mode_change", {"mode": self.confirmed_mode.value, "reason": "Stop cleared"})
        return self.snapshot()

    def request_mode(self, target_mode: OperatingMode) -> Dict[str, Any]:
        if target_mode == OperatingMode.STOPPED:
            return self.software_stop("Mode set to STOPPED")
        if self.stop_latched:
            return self.snapshot()
        if self.faults:
            self.confirmed_mode = OperatingMode.FAULTED
            return self.snapshot()

        if target_mode == OperatingMode.TELEOP and self.confirmed_mode == OperatingMode.AUTONOMOUS:
            self._cancel_active_task("Operator manual takeover")

        self.confirmed_mode = target_mode
        self.pending_mode = None
        self.current_twist = TwistCommand()
        self._emit("mode_change", {"mode": self.confirmed_mode.value, "reason": "Operator request"})
        return self.snapshot()

    def _cancel_active_task(self, reason: str) -> None:
        if self.active_task and self.active_task.status in ("pending", "running"):
            self.active_task.status = "cancelled"
            self.active_task.failure_reason = reason
            self._emit("task_cancelled", {"task_id": self.active_task.task_id, "reason": reason})

    def submit_teleop(
        self,
        vx: float,
        vy: float,
        wz: float,
        deadman: bool,
        source: str = "keyboard",
        speed_limit: Optional[float] = None,
        now: Optional[float] = None,
    ) -> TwistCommand:
        ts = now if now is not None else time.monotonic()
        if speed_limit is not None:
            self.speed_limit = max(0.1, min(1.5, float(speed_limit)))

        self.active_control_source = source
        self.deadman_engaged = bool(deadman)

        if self.stop_latched or self.confirmed_mode in (OperatingMode.STOPPED, OperatingMode.FAULTED):
            self.current_twist = TwistCommand()
            return self.current_twist

        if not self.deadman_engaged:
            self.current_twist = TwistCommand()
            self.last_teleop_at = ts
            self.watchdog_triggered = False
            return self.current_twist

        # Manual takeover cancels any active autonomous task immediately.
        if self.confirmed_mode == OperatingMode.AUTONOMOUS:
            self._cancel_active_task("Manual teleop takeover")
            self.confirmed_mode = OperatingMode.TELEOP
            self._emit("mode_change", {"mode": OperatingMode.TELEOP.value, "reason": "Manual takeover"})

        limit = self.speed_limit
        self.current_twist = TwistCommand(
            vx=max(-limit, min(limit, float(vx))),
            vy=max(-limit, min(limit, float(vy))),
            wz=max(-limit * 1.5, min(limit * 1.5, float(wz))),
        )
        self.last_teleop_at = ts
        self.watchdog_triggered = False
        return self.current_twist

    def check_watchdog(self, now: Optional[float] = None) -> bool:
        """Zero velocity if teleop heartbeats have timed out."""
        ts = now if now is not None else time.monotonic()
        has_motion = (
            abs(self.current_twist.vx) > 1e-6
            or abs(self.current_twist.vy) > 1e-6
            or abs(self.current_twist.wz) > 1e-6
        )
        if has_motion and (ts - self.last_teleop_at) > self.watchdog_s:
            self.current_twist = TwistCommand()
            self.deadman_engaged = False
            self.watchdog_triggered = True
            self._emit("watchdog_timeout", {"watchdog_s": self.watchdog_s})
            return True
        return False

    def on_client_disconnect(self) -> None:
        """Ensure disconnected browser never leaves residual velocity or resumes cancelled tasks."""
        self.current_twist = TwistCommand()
        self.deadman_engaged = False
        self.active_control_source = "none"

    def snapshot(self) -> Dict[str, Any]:
        return {
            "confirmed_mode": self.confirmed_mode.value,
            "pending_mode": self.pending_mode.value if self.pending_mode else None,
            "stop_latched": self.stop_latched,
            "stop_reason": self.stop_reason,
            "faults": list(self.faults),
            "active_control_source": self.active_control_source,
            "deadman_engaged": self.deadman_engaged,
            "speed_limit": self.speed_limit,
            "watchdog_triggered": self.watchdog_triggered,
            "twist": {
                "vx": round(self.current_twist.vx, 3),
                "vy": round(self.current_twist.vy, 3),
                "wz": round(self.current_twist.wz, 3),
            },
            "active_task": (
                {
                    "task_id": self.active_task.task_id,
                    "action": self.active_task.action,
                    "target": self.active_task.target,
                    "status": self.active_task.status,
                    "step": self.active_task.step,
                    "progress": self.active_task.progress,
                    "failure_reason": self.active_task.failure_reason,
                }
                if self.active_task
                else None
            ),
        }
