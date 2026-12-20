"""Rebuild the Go2 + arm URDF from the two supplied exports and the SDK robot."""
import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from zipfile import ZipFile

import numpy as np

HERE = Path(__file__).resolve().parent
SDK = HERE.parents[1] / "maq-volume/src/go2_robot_sdk"
STL = np.dtype([("normal", "<f4", 3), ("points", "<f4", (3, 3)), ("attr", "<u2")])
ZERO = (0, 0, 0)
E = ET.SubElement


def fmt(numbers):
    return " ".join(f"{x:.9g}" for x in numbers)


def origin(parent, pos, rpy=ZERO):
    E(parent, "origin", xyz=fmt(pos), rpy=fmt(rpy))


def geometry(parent, kind, **attrs):
    E(E(parent, "geometry"), kind, **attrs)


def collision(link, pos, size, rpy=ZERO):
    tag = E(link, "collision")
    origin(tag, pos, rpy)
    if len(size) == 3:
        geometry(tag, "box", size=fmt(size))
    else:
        geometry(tag, "cylinder", radius=str(size[0]), length=str(size[1]))


def segment(link, start, end, width, depth):
    a, b = np.array(start), np.array(end)
    dx, _, dz = b - a
    collision(link, (a + b) / 2, (math.hypot(dx, dz), width, depth), (0, -math.atan2(dz, dx), 0))


def unit(v):
    return v / np.linalg.norm(v)


def xyz(element):
    return np.fromstring(element.get("xyz"), sep=" ")


def basis(x, y):
    """Right-handed frame with x projected onto the plane normal to y."""
    y = unit(y)
    z = unit(np.cross(x, y))
    return np.stack([np.cross(y, z), y, z])


def covariance(inertia):
    # Convert a centered inertia tensor to the mass-weighted second moment
    # and back, so a nonuniform change of dimensions preserves physicality.
    return np.eye(3) * np.trace(inertia) / 2 - inertia


def tensor(moment):
    return np.eye(3) * np.trace(moment) - moment


def set_inertia(link, mass, com, moment):
    if mass <= 0 or np.linalg.eigvalsh(moment).min() <= 0:
        raise ValueError("Invalid mass properties: " + link.get("name"))
    inertial = E(link, "inertial")
    origin(inertial, com)
    E(inertial, "mass", value=str(mass))
    I = tensor(moment)
    E(
        inertial,
        "inertia",
        **{
            "i" + x + y: f"{I[i,j]:.12g}"
            for i, x in enumerate("xyz")
            for j, y in enumerate("xyz")
            if i <= j
        },
    )


def properties(link, transform, offset=ZERO):
    src = link.find("inertial")
    if not np.allclose(np.fromstring(src.find("origin").get("rpy"), sep=" "), 0):
        raise ValueError("Expected aligned CAD inertial axes")
    I = np.array(
        [[float(src.find("inertia").get("i" + "".join(sorted((x, y))))) for y in "xyz"] for x in "xyz"]
    )
    com = transform @ xyz(src.find("origin")) + offset
    return (float(src.find("mass").get("value")), com, transform @ covariance(I) @ transform.T)


def solid(points):
    """Signed tetrahedral integration in the local STL frame at unit density."""
    p = points.astype(float)
    v = np.linalg.det(p) / 6
    s = p.sum(axis=1)
    volume = v.sum()
    com = (v @ s) / (4 * volume)
    raw = (s.T @ (v[:, None] * s) + np.einsum("n,nij,nik->jk", v, p, p)) / 20
    return volume, com, raw - volume * np.outer(com, com)


def add_rotors(robot, dog):
    # The SDK and the archive have matching hip/thigh/calf frames. Keep the
    # 12 fixed inertial children without introducing actuated rotor joints.
    for joint_tag in dog.findall("joint"):
        child = joint_tag.find("child").get("link")
        if not child.endswith("_rotor"):
            continue
        if joint_tag.get("type") != "fixed":
            raise ValueError(child)
        parent = joint_tag.find("parent")
        if parent.get("link") == "base":
            parent.set("link", "base_link")
        robot.append(dog.find(f"link[@name='{child}']"))
        robot.append(joint_tag)


def joint(robot, name, parent, child, pos, axis=None, limits=None, effort=30, damping=0.3, pitch=0):
    j = E(robot, "joint", name=name, type="revolute" if axis else "fixed")
    E(j, "parent", link=parent)
    E(j, "child", link=child)
    origin(j, pos, (0, pitch, 0))
    if axis:
        E(j, "axis", xyz=fmt(axis))
        E(j, "limit", lower=str(limits[0]), upper=str(limits[1]), effort=str(effort), velocity="1.8")
        E(j, "dynamics", damping=str(damping), friction="0.001")


def save_xml(tree, path):
    ET.indent(tree)
    ET.ElementTree(tree).write(path, encoding="utf-8", xml_declaration=True)


def resize_span(faces, old, new):
    """Change the middle span in metres, keeping 55 mm around each pin rigid."""
    length = np.linalg.norm(old)
    direction = old / length
    points = faces["points"].astype(float)
    weight = np.clip((points @ direction - 0.055) / (length - 0.110), 0, 1)
    points += weight[..., None] * (new - old)
    faces["points"] = points
    normals = np.cross(points[:, 1] - points[:, 0], points[:, 2] - points[:, 0])
    norm = np.linalg.norm(normals, axis=1, keepdims=True)
    faces["normal"] = normals / np.maximum(norm, 1e-18)


def build(stls, archive, go2, output, cad):
    robot = ET.parse(go2).getroot()
    robot.set("name", "go2_arm")
    for node in list(robot):
        if node.get("name") in ("map", "odom", "map_joint", "odom_joint"):
            robot.remove(node)
    for link in robot.findall("link"):
        if (
            link.find("inertial/mass") is not None
            and float(link.find("inertial/mass").get("value")) == 0
        ):
            link.remove(link.find("inertial"))
    add_rotors(robot, ET.fromstring(archive.read("maqs/go2_description(1).urdf")))
    arm = ET.fromstring(archive.read("maqs/Brazo/urdf/Brazo.urdf"))
    links = {l.get("name"): l for l in arm.findall("link")}
    joints = {j.get("name"): j for j in arm.findall("joint")}
    pins = {k: xyz(j.find("origin")) for k, j in joints.items()}
    shaft = unit(xyz(joints["Brazo1"].find("axis")))
    up = np.array([0.0, 1.0, 0.0])
    base_R = basis(np.cross(shaft, up), shaft)
    hand_axis = unit(xyz(joints["Dedos"].find("axis")))
    # Dedos points back toward the wrist. This is local +Z when the hand hangs down.
    connector_R = basis(np.cross(-shaft, hand_axis), -shaft)
    (output / "meshes").mkdir(parents=True, exist_ok=True)
    blue, silver, amber = "0.13 0.38 0.65 1", "0.55 0.59 0.64 1", "0.9 0.46 0.08 1"
    variant = "_cad" if cad else ""

    def visual(link, key, filename, transform, offset, color, span=None):
        if key in links:
            raw = archive.read("maqs/Brazo/meshes/" + key + ".STL")
        else:
            (path,) = [s for s in stls.namelist() if s.endswith(key + ".STL")]
            raw = stls.read(path)
        faces = np.frombuffer(raw, dtype=STL, offset=84).copy()
        assert len(faces) == int.from_bytes(raw[80:84], "little")
        faces["points"] = faces["points"] @ transform.T + offset
        normals = faces["normal"] @ np.linalg.inv(transform)
        faces["normal"] = normals / np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-18)
        if span is not None:
            resize_span(faces, *span)
        assert np.isfinite(faces["points"]).all() and np.abs(faces["points"]).max() < 0.65
        (output / "meshes" / (filename + ".stl")).write_bytes(bytes(80) + raw[80:84] + faces.tobytes())
        tag = E(link, "visual")
        geometry(tag, "mesh", filename=f"package://go2_arm/meshes/{filename}.stl")
        E(E(tag, "material", name="mat_" + filename), "color", rgba=color)
        return faces["points"]

    # Seat the turntable at the shared face and retain its full fork height.
    # Only the lower housing changes height for the Z1 reference variant.
    fork = base_R @ (pins["Brazo1"] - pins["BaseSuperior"])
    yaw_center = base_R @ pins["BaseSuperior"]
    height = (base_R @ pins["Brazo1"])[2] if cad else 0.1035
    seat = 0.06104
    rise = height - (yaw_center[2] - seat) - fork[2]
    mount_scale = np.diag([1.0, 1.0, rise / seat])
    mount = E(robot, "link", name="arm_mount")
    mount_R = mount_scale @ base_R
    mount_offset = np.array([-yaw_center[0], -yaw_center[1], 0])
    visual(mount, "base_link", "mount" + variant, mount_R, mount_offset, silver)
    set_inertia(mount, *properties(links["base_link"], mount_R, mount_offset))
    # The shell at the mount reaches +75 mm, the SDK body collision stops at +57 mm.
    collision(mount, (0, 0, (rise - 0.018) / 2), (0.051, rise + 0.018))
    joint(robot, "arm_mount_fixed", "base_link", "arm_mount", (0.055, 0, 0.075))
    turret = E(robot, "link", name="arm_turret")
    turret_offset = np.array([0, 0, yaw_center[2] - seat])
    visual(turret, "baseSuperior_link", "turret", base_R, turret_offset, blue)
    set_inertia(turret, *properties(links["baseSuperior_link"], base_R, turret_offset))
    collision(turret, (0, 0, 0.01), (0.032, 0.020))
    for side in [-1, 1]:
        collision(turret, (0, side * 0.03466, 0.052), (0.062, 0.003, 0.075))
    joint(robot, "arm_yaw", "arm_mount", "arm_turret", (0, 0, rise), (0, 0, 1), (-2.6, 2.6))
    joint(
        robot, "arm_shoulder", "arm_turret", "arm_upper", (0, 0, height - rise), (0, 1, 0), (-0.9, 1.15)
    )

    # The original detailed STLs are in mm. Match each link by its two
    # pivots and shaft direction. The gripper plate hole used in the first
    # build was offset from the circular end of the forearm by about 16 mm.
    body_R = np.array([[0, 1, 0], [0.940942283, 0, 0.33856701], [0.33856701, 0, -0.940942283]]) * 0.001
    shoulder = np.array([0.053601, 0.564084, -1.366407])
    elbow = np.array([0.244925, 0.564084, -0.946523])
    tip_span = np.array([0.140470, 0, -0.251823])
    lift = 0 if cad else 0.45
    spans = []
    for name, src, start, end, raw_span, home, target, key, mesh, motor, center, width in [
        (
            "arm_upper",
            "Brazo1_link",
            "Brazo1",
            "Brazo2",
            elbow - shoulder,
            elbow - shoulder,
            0.350,
            "Brazo_version_tubos-1",
            "upper",
            "Motor IM6014-1",
            shoulder,
            0.077,
        ),
        (
            "arm_forearm",
            "Brazo2_link",
            "Brazo2",
            "Gripper",
            tip_span,
            [0.156385, 0, -0.253847],
            0.2253,
            "BRAZO_nuevo_arriba-1",
            "forearm",
            "Motor IM6014-2",
            elbow,
            0.069,
        ),
    ]:
        link = E(robot, "link", name=name)
        old = pins[end] - pins[start]
        old -= shaft * (old @ shaft)
        length = np.linalg.norm(old)
        delta = unit(home) * (length if cad else target)
        spans.append(delta)
        side = np.array([0.0, 1.0, 0.0])
        to_sim = basis(delta, side).T
        from_cad = to_sim @ basis(old, -shaft)
        # Keep the export mass and transform its COM and centered moments
        # with an axial scale approximation for the shortened versions.
        scale = np.eye(3) + (np.linalg.norm(delta) / length - 1) * np.outer(unit(delta), unit(delta))
        lateral = side * (side @ from_cad @ (pins[start] - pins["BaseSuperior"]))
        set_inertia(link, *properties(links[src], scale @ from_cad, lateral))
        align = to_sim @ basis(raw_span, side)
        offset = -align @ center
        offset[1] -= 0.00065 if name == "arm_upper" else 0.00060
        visual(link, key, mesh + variant, align @ body_R, offset, blue, span=(align @ raw_span, delta))
        # Each archive inertia includes its proximal motor. Associate the
        # detailed motor visual with the same link, with no extra mass.
        visual(
            link,
            motor,
            "motor_shoulder" if name == "arm_upper" else "motor_elbow",
            align @ body_R,
            offset,
            amber,
        )
        segment(link, ZERO, delta, width, 0.066 if name == "arm_upper" else 0.058)
        collision(link, ZERO, (0.033, 0.062), (math.pi / 2, 0, 0))

    joint(
        robot, "arm_elbow", "arm_upper", "arm_forearm", spans[0], (0, 1, 0), (-1.8, 0.65), pitch=-lift
    )
    joint(
        robot,
        "arm_wrist",
        "arm_forearm",
        "arm_bracket",
        spans[1],
        (0, 1, 0),
        (-1.55, 1.55),
        12,
        pitch=lift,
    )
    bracket = E(robot, "link", name="arm_bracket")
    # The connector planes are 62 mm apart, centered 0.20 mm off the pin datum.
    offset = np.array([0.0, -0.00020226, 0.0])
    bracket_points = visual(bracket, "Gripper_link", "connector", connector_R, offset, silver)
    set_inertia(bracket, *properties(links["Gripper_link"], connector_R, offset))
    face = float(bracket_points[:, :, 2].min())
    assert abs(face + 0.03984) < 0.0001
    for side in [-1, 1]:
        collision(bracket, (0, side * 0.0325, -0.005), (0.06, 0.003, 0.064))
    collision(bracket, (0, 0, face + 0.0015), (0.032, 0.003))
    palm_pos = connector_R @ (pins["Dedos"] - pins["Gripper"]) + offset
    palm_pos[2] = face
    joint(robot, "palm_fixed", "arm_bracket", "gripper_base", palm_pos)
    hand = E(robot, "link", name="gripper_base")
    grip_R = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]]) * 0.001
    palm = grip_R @ np.array([541.661, 492.508, 1409.145])
    palm_pts = visual(hand, "Base_v2-1", "palm", grip_R, -palm, silver)
    worm_pts = visual(hand, "Tornillo_infinito-2", "worm", grip_R, -palm, amber)
    collision(hand, (0, 0, -0.027), (0.032, 0.054))
    # The exported hand tensor would leave the palm with a negative principal
    # moment after subtracting the fingers. Preserve its mass and use solid
    # integration on the separate meshes with a common effective density.
    hand_m = float(links["dedos_link"].find("inertial/mass").get("value"))
    hand_parts = [(hand, *solid(np.concatenate([palm_pts, worm_pts])))]
    for n, angle in enumerate((150, -90, 30), 1):
        theta = math.radians(angle)
        c, s = math.cos(theta), math.sin(theta)
        pivot = np.array([0.020 * c, 0.020 * s, -0.060])
        finger = E(robot, "link", name=f"finger_{n}")
        joint(
            robot,
            f"finger_{n}_joint",
            "gripper_base",
            f"finger_{n}",
            pivot,
            (-s, c, 0),
            (-0.22, 0.135),
            1.5,
            0.008,
        )
        pts = visual(finger, f"dedo-{n}", f"finger_{n}", grip_R, -palm - pivot, blue)
        collision(finger, (0.018 * c, 0.018 * s, -0.037), (0.022, 0.006, 0.073), (0, 0, theta))
        collision(finger, (0.011 * c, 0.011 * s, -0.082), (0.014, 0.006, 0.029), (0, 0.47, theta))
        hand_parts.append((finger, *solid(pts)))

    density = hand_m / sum(part[1] for part in hand_parts)
    for link, volume, com, moment in hand_parts:
        set_inertia(link, volume*density, com, moment*density)
    save_xml(robot, output / ("go2_arm" + variant + ".urdf"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("zip", type=Path, help="Detailed arm and finger STL ZIP")
    parser.add_argument("maqs", type=Path, help="maqs.zip with the SolidWorks URDFs")
    parser.add_argument("--go2", type=Path, default=SDK / "urdf/go2.urdf")
    parser.add_argument("--output", type=Path, default=HERE)
    args = parser.parse_args()
    with ZipFile(args.zip) as stls, ZipFile(args.maqs) as archive:
        for cad in (False, True):
            build(stls, archive, args.go2, args.output, cad)
