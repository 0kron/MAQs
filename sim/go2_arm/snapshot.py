"""Render the test scene with a Gazebo camera, without launching the GUI."""
import ast
import os
from pathlib import Path
import re
import signal
import sys
import subprocess as sp
from tempfile import TemporaryDirectory

from PIL import Image

from world import generate, ET, plugin

os.environ["IGN_IP"] = "127.0.0.1"
os.environ.pop("DISPLAY", None)
os.environ["IGN_PARTITION"] = f"go2_snapshot_{os.getpid()}"
os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
cad = "--cad" in sys.argv
scene = generate(cad=cad)
world = scene.find("world")
plugin(world, "sensors", "Sensors", render_engine="ogre2")
world.append(ET.fromstring("""<model name="overview"><static>true</static>
  <pose>1.04 -1.57 0.93 0 0.235 2.096</pose>
  <link name="body"><sensor name="camera" type="camera">
    <camera><horizontal_fov>0.86</horizontal_fov>
      <image><width>1200</width><height>1000</height><format>R8G8B8</format></image>
      <clip><near>0.05</near><far>20</far></clip></camera>
    <always_on>1</always_on><update_rate>2</update_rate>
    <topic>arm_overview</topic>
  </sensor></link></model>"""))
with TemporaryDirectory() as d:
    path = Path(d) / "camera.sdf"
    ET.ElementTree(scene).write(path, encoding="utf-8")
    sim = sp.Popen(["ign", "gazebo", "--headless-rendering", "-s", "-r", "-v", "2", str(path)], start_new_session=True)
    try:
        msg = sp.check_output(["ign", "topic", "-e", "-t", "/arm_overview", "-n", "1"],
                              timeout=40)
        pixels = ast.literal_eval("b" + re.search(rb'^data: (".*")$', msg, re.M)[1].decode("ascii"))
        Image.frombytes("RGB", (1200, 1000), pixels).save("preview_cad.png" if cad else "preview.png")
    finally:
        if sim.poll() is None:
            os.killpg(sim.pid, signal.SIGINT)
            try:
                sim.wait(timeout=5)
            except sp.TimeoutExpired:
                os.killpg(sim.pid, signal.SIGKILL)
                sim.wait(timeout=5)
