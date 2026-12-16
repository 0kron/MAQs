from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from authority import ActiveTask, ControlAuthority, OperatingMode
from sessions import SessionManager


def test_software_stop_latches_and_cancels_autonomous_task():
    auth = ControlAuthority(watchdog_ms=500)
    auth.confirmed_mode = OperatingMode.AUTONOMOUS
    auth.active_task = ActiveTask(task_id="t1", action="navigate", target="room_a")

    snap = auth.software_stop("Test stop")
    assert snap["confirmed_mode"] == "STOPPED"
    assert snap["stop_latched"] is True
    assert snap["active_task"]["status"] == "cancelled"

    # Teleop must be rejected while latched.
    twist = auth.submit_teleop(0.5, 0.0, 0.2, deadman=True, source="gamepad")
    assert twist.vx == 0.0 and twist.wz == 0.0

    # Clearing stop returns to TELEOP with zero velocity.
    snap = auth.clear_stop()
    assert snap["confirmed_mode"] == "TELEOP"
    assert snap["stop_latched"] is False


def test_manual_takeover_cancels_autonomous_task():
    auth = ControlAuthority(watchdog_ms=500)
    auth.confirmed_mode = OperatingMode.AUTONOMOUS
    auth.active_task = ActiveTask(task_id="t2", action="search", target="victim")

    twist = auth.submit_teleop(0.4, 0.0, 0.0, deadman=True, source="gamepad", now=10.0)
    assert auth.confirmed_mode == OperatingMode.TELEOP
    assert auth.active_task.status == "cancelled"
    assert twist.vx == 0.4


def test_deadman_and_watchdog_zero_velocity():
    auth = ControlAuthority(watchdog_ms=500)
    # Without deadman, velocity is always zero.
    twist = auth.submit_teleop(0.5, 0.0, 0.0, deadman=False, source="keyboard", now=1.0)
    assert twist.vx == 0.0

    # With deadman, velocity is active.
    twist = auth.submit_teleop(0.5, 0.0, 0.0, deadman=True, source="keyboard", now=2.0)
    assert twist.vx == 0.5

    # After 600ms without heartbeat, watchdog zeroes velocity.
    triggered = auth.check_watchdog(now=2.6)
    assert triggered is True
    assert auth.current_twist.vx == 0.0


def test_opt_in_session_saving(tmp_path: Path):
    mgr = SessionManager(sessions_root=str(tmp_path))
    mgr.add_finding(title="Hazmat 1", category="hazmat", payload="Flammable", image_bytes=b"fakejpeg")

    # Nothing written to disk until explicitly saved.
    assert mgr.saved_to_disk is False
    assert list(tmp_path.iterdir()) == []

    result = mgr.save_to_disk(name="comp_run_1")
    assert mgr.saved_to_disk is True
    saved_dir = Path(result["saved_path"])
    assert (saved_dir / "session.json").exists()
    assert len(list((saved_dir / "images").glob("*.jpg"))) == 1
