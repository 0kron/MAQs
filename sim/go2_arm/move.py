"""Command the Gazebo-only arm position controllers, angles in radians."""
import argparse
import os
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET


def send(item):
    name, value = item
    subprocess.run(["ign", "topic", "-t", "/go2_arm/" + name, "-m",
                    "ignition.msgs.Double", "-p", f"data: {value}"], check=True, timeout=10)


def main():
    os.environ.setdefault("IGN_IP", "127.0.0.1")
    parser = argparse.ArgumentParser(description=__doc__)
    urdf = ET.parse(Path(__file__).with_name("go2_arm.urdf"))
    for key in ["yaw", "shoulder", "elbow", "wrist", "grip"]:
        parser.add_argument("--" + key, type=float)
    parser.add_argument("--home", action="store_true", help="Return all seven joints to zero")
    inputs = vars(parser.parse_args())
    home = inputs.pop("home")
    targets = {}
    for key, value in inputs.items():
        if value is None and not home:
            continue
        names = [f"finger_{n}_joint" for n in range(1, 4)] if key == "grip" else ["arm_" + key]
        for name in names:
            limit = urdf.find(f"joint[@name='{name}']/limit")
            lo, hi = float(limit.get("lower")), float(limit.get("upper"))
            angle = 0 if value is None else value
            if not lo <= angle <= hi:
                parser.error(f"--{key} must be in [{lo}, {hi}] radians")
            targets[name] = angle
    if not targets:
        parser.error("Specify a joint angle or --home")
    with ThreadPoolExecutor(max_workers=7) as pool:
        list(pool.map(send, targets.items()))


if __name__ == "__main__":
    main()
