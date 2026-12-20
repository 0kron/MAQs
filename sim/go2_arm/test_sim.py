"""Headless Fortress smoke test on an isolated transport partition."""
import os
import re
import signal
import subprocess as sp
import sys
import time
from tempfile import TemporaryDirectory
from pathlib import Path

from world import HERE, generate, ET


def sample():
    text = sp.check_output(["ign", "topic", "-t", "/go2_arm/states", "-e", "-n", "1"],
                           timeout=12, text=True)
    header, *joints = text.split("joint {")
    print(header, flush=True)
    angles = {}
    for block in joints:
        name = re.search('name: "([^"]+)"', block)[1]
        if name == "bench":
            continue
        match = re.search(r"position: (\S+)", block)
        angles[name] = float(match[1]) if match else 0.
    print({k: round(v, 4) for k, v in angles.items()}, flush=True)
    assert len(angles) == 19
    assert all(abs(v) < .03 for k, v in angles.items() if k[:2] in ("FL", "FR", "RL", "RR"))
    z = float(re.search(r"z: (\S+)", header)[1])
    assert .31 < z < .36
    return angles


def test_scene(free=False, cad=False):
    os.environ["IGN_IP"] = "127.0.0.1"
    os.environ["IGN_PARTITION"] = f"go2_arm_test_{os.getpid()}"
    with TemporaryDirectory() as d:
        path = Path(d) / "world.sdf"
        ET.ElementTree(generate(free, cad)).write(path, encoding="utf-8")
        sp.run(["ign", "sdf", "-k", str(path)], check=True)
        server = sp.Popen(["ign", "gazebo", "-s", "-r", "-v", "2", str(path)], start_new_session=True)
        try:
            time.sleep(2)
            initial = sample()
            assert max(map(abs, initial.values())) < .03
            sp.run([sys.executable, str(HERE / "move.py"), "--yaw", ".2", "--shoulder", ".14",
                    "--elbow", "-.25", "--wrist", ".11", "--grip", ".08"], check=True)
            time.sleep(2)
            actual = sample()
            for k, v in dict(arm_yaw=.2, arm_shoulder=.14, arm_elbow=-.25, arm_wrist=.11,
                             finger_1_joint=.08, finger_2_joint=.08, finger_3_joint=.08).items():
                assert abs(actual[k] - v) < .01, (k, actual[k], v)
        finally:
            if server.poll() is None:
                os.killpg(server.pid, signal.SIGINT)
                server.wait(timeout=10)


if __name__ == "__main__":
    test_scene("--free" in sys.argv, "--cad" in sys.argv)
