"""Generate a local, offline Gazebo Fortress scene from the combined URDF."""
from pathlib import Path
import argparse
import os
import subprocess
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
SDK = Path(os.environ.get("GO2_SDK", HERE.parents[1] / "maq-volume/src/go2_robot_sdk"))
E = ET.SubElement


def plugin(node, library, name, **settings):
    p = E(node, "plugin", filename=f"ignition-gazebo-{library}-system",
          name="gz::sim::systems::" + name)
    for key, value in settings.items():
        E(p, key).text = str(value)


def generate(free=False, cad=False):
    sdk = SDK if SDK.exists() else HERE.parent / "go2_robot_sdk"
    path = HERE / ("go2_arm_cad.urdf" if cad else "go2_arm.urdf")
    parsed = ET.fromstring(subprocess.check_output(["ign", "sdf", "-p", str(path)]))
    model = parsed.find("model")
    for uri in model.iter("uri"):
        package, filename = uri.text.removeprefix("model://").split("/", 1)
        mesh = {"go2_arm": HERE, "go2_robot_sdk": sdk}[package] / filename
        if not mesh.is_file():
            raise FileNotFoundError(mesh)
        uri.text = "file://" + str(mesh.resolve())

    root = ET.fromstring("""<sdf version="1.9"><world name="workbench">
      <physics name="step" type="ignored"><max_step_size>0.001</max_step_size>
        <real_time_factor>1</real_time_factor></physics>
      <scene><ambient>0.58 0.58 0.62 1</ambient><background>0.77 0.82 0.89 1</background></scene>
      <light name="sun" type="directional"><cast_shadows>true</cast_shadows>
        <pose>0 0 6 0 0 0</pose><direction>-0.4 0.3 -1</direction>
        <diffuse>0.85 0.85 0.82 1</diffuse><specular>0.2 0.2 0.2 1</specular>
      </light>
      <model name="floor"><static>true</static><link name="floor">
        <pose>0 0 -0.025 0 0 0</pose>
        <collision name="surface"><geometry><box><size>12 12 0.05</size></box></geometry></collision>
        <visual name="floor_visual"><geometry><box><size>12 12 0.05</size></box></geometry>
        <material><ambient>0.5 0.54 0.6 1</ambient><diffuse>0.58 0.62 0.7 1</diffuse></material></visual>
      </link></model>
    </world></sdf>""")
    world = root.find("world")
    for lib, system in [("physics", "Physics"), ("user-commands", "UserCommands"),
                        ("scene-broadcaster", "SceneBroadcaster")]:
        plugin(world, lib, system)
    world.append(model)
    E(model, "pose").text = "0 0 0.339 0 0 0"
    if not free:
        anchor = E(model, "joint", name="bench", type="fixed")
        E(anchor, "parent").text = "world"
        E(anchor, "child").text = "base_link"
    plugin(model, "joint-state-publisher", "JointStatePublisher", topic="/go2_arm/states")
    for j in model.findall("joint"):
        if j.get("type") != "revolute":
            continue
        name = j.get("name")
        # Fortress starts the joints at zero. Bias the demo's leg frames so
        # the feet start above the floor and the knees inside their limits.
        offset = .74 if "thigh" in name else -1.48 if "calf" in name else 0
        if offset:
            pose = j.find("pose")
            xyz_rpy = pose.text.split()
            xyz_rpy[4] = str(float(xyz_rpy[4]) + offset)
            pose.text = " ".join(xyz_rpy)
            for key in ("lower", "upper"):
                bound = j.find("axis/limit/" + key)
                bound.text = str(float(bound.text) - offset)
        # Ideal velocity servos for the demo. Sudden velocity steps can
        # saturate the URDF effort limits and fling a loaded joint.
        # DART requires a finite bound to enforce position limits in this mode.
        j.find("axis/limit/effort").text = "1000000"
        plugin(model, "joint-position-controller", "JointPositionController",
               joint_name=name, topic="/go2_arm/" + name, initial_position=0,
               use_velocity_commands="true", cmd_max=.65, cmd_min=-.65)
    ET.indent(root)
    return root


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--free", action="store_true")
    parser.add_argument("--cad", action="store_true")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    ET.ElementTree(generate(args.free, args.cad)).write(args.output, encoding="utf-8", xml_declaration=True)
