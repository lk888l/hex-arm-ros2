"""Rigidly mounted GR80, with the passive jaw at its measured SDK position."""
import hashlib
import math
import xml.etree.ElementTree as ET
from copy import deepcopy
from pathlib import Path

import PyKDL as kdl


# This product revision defines the mimic ratios, TCP and mesh sweep used below.
URDF_SHA256 = "a3a774712061240be163e266cadb97f53988e1d1d5dfbf4ca5e60ccd2c9cc0a2"
JAW_FEEDBACK_TOLERANCE = 0.005  # hex-arm ToolEncoder::project_gripper, in radians


def product(path=None):
    if path is None:
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory("hex_gr80_description")) / "urdf/gr80.urdf"
    data = Path(path).read_bytes()
    if hashlib.sha256(data).hexdigest() != URDF_SHA256:
        raise ValueError("GR80 URDF differs from the model used for the collision envelope")
    return ET.fromstring(data)


def jaw_position(raw, installation, robot):
    q = installation["jaw_offset_rad"] + installation["jaw_rad_per_rev"] * raw
    limits = robot.find("joint[@name='jaw_joint1']/limit")
    lo, hi = (float(limits.attrib[k]) for k in ("lower", "upper"))
    tolerance = max(JAW_FEEDBACK_TOLERANCE, abs(installation["jaw_rad_per_rev"]) / 2**24)
    if not math.isfinite(q) or not lo - tolerance <= q <= hi + tolerance:
        raise ValueError(f"GR80 jaw reading {q} is outside its calibrated travel")
    return min(hi, max(lo, q))


def _origin(element):
    if element is None:
        return kdl.Frame()
    xyz = map(float, element.get("xyz", "0 0 0").split())
    rpy = map(float, element.get("rpy", "0 0 0").split())
    return kdl.Frame(kdl.Rotation.RPY(*rpy), kdl.Vector(*xyz))


def _frames(robot, q):
    frames = {"base_link": kdl.Frame()}
    for joint in robot.findall("joint"):
        frame = _origin(joint.find("origin"))
        if joint.get("type") == "revolute":
            mimic = joint.find("mimic")
            angle = q if mimic is None else q * float(mimic.get("multiplier", 1)) + float(mimic.get("offset", 0))
            axis = kdl.Vector(*map(float, joint.find("axis").attrib["xyz"].split()))
            frame = frame * kdl.Frame(kdl.Rotation.Rot(axis, angle))
        frames[joint.find("child").get("link")] = frames[joint.find("parent").get("link")] * frame
    return frames


def payload(robot, q):
    frames = _frames(robot, q)
    mass, moment = 0.0, kdl.Vector()
    for link in robot.findall("link"):
        inertial = link.find("inertial")
        if inertial is not None:
            kg = float(inertial.find("mass").attrib["value"])
            moment += kg * (frames[link.attrib["name"]] * _origin(inertial.find("origin")).p)
            mass += kg
    return mass, list(moment / mass)


def _write_origin(element, frame):
    origin = element.find("origin")
    if origin is None:
        origin = ET.SubElement(element, "origin")
    origin.set("xyz", " ".join(map(str, frame.p)))
    origin.set("rpy", " ".join(map(str, frame.M.GetRPY())))


def mount(arm_xml, prefix, gui):
    robot = product()
    frames = _frames(robot, gui["jaw_position_rad"])
    arm = ET.fromstring(arm_xml)
    flange = prefix + "link_6"
    body = ET.SubElement(arm, "link", name=prefix + "gr80_base")
    attachment = ET.SubElement(arm, "joint", name=prefix + "gr80_mount", type="fixed")
    ET.SubElement(attachment, "parent", link=flange)
    ET.SubElement(attachment, "child", link=body.attrib["name"])
    for link in robot.findall("link"):
        for source in link.findall("visual"):
            visual = deepcopy(source)
            _write_origin(visual, frames[link.attrib["name"]] * _origin(visual.find("origin")))
            body.append(visual)
    # Outward-rounded extrema of the product collision mesh vertices over the
    # full mimic-joint travel, expressed in the flange frame (metres).
    for xyz, size in (("0 -0.0025 0.0465", "0.060 0.079 0.093"),
                      ("-0.003 0 0.1405", "0.026 0.160 0.145")):
        collision = ET.SubElement(body, "collision")
        ET.SubElement(collision, "origin", xyz=xyz)
        ET.SubElement(ET.SubElement(collision, "geometry"), "box", size=size)
    tcp = prefix + "gr80_tcp"
    ET.SubElement(arm, "link", name=tcp)
    joint = ET.SubElement(arm, "joint", name=prefix + "gr80_tcp_joint", type="fixed")
    ET.SubElement(joint, "parent", link=body.attrib["name"])
    ET.SubElement(joint, "child", link=tcp)
    _write_origin(joint, frames["tcp"])
    return ET.tostring(arm, encoding="unicode")
