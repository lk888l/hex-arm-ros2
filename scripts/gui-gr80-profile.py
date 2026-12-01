#!/usr/bin/env python3
"""Capture the selected hachimeow-gui installation using SDO uploads only."""
import argparse
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import socket
import sys
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/hex_arm_bringup"))
from hex_arm_bringup import gr80


def script(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "scripts" / (name + ".py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


reader = script("read-meow-state")
binding = script("bind-can-profile")
ARM_MODEL = ROOT / "src/xpkg_urdf_firefly_y6/urdf/xpkg_urdf_firefly_y6.urdf"
TOOL_MODEL = ROOT / "src/hex_gr80_description/urdf/gr80.urdf"
NODES = (1, 2, 3, 4, 5, 6, 15)


def number(value):
    return type(value) in (float, int) and math.isfinite(value)


def settings(source):
    # hachimeow-gui src/rawArm.ts, defaultRawArmPreferences() for Firefly v2.
    default_installation = dict(direction=[-1, -1, 1, 1, 1, 1], offset=[0.] * 6,
                                factor=[None] * 6, max_torque_permille=[None] * 6,
                                jaw_rad_per_rev=2.4, jaw_offset_rad=0.)
    if source is None:
        source = {"installation": default_installation}
    if not isinstance(source, dict) or not isinstance(source.get("installation"), dict):
        raise ValueError("GUI settings must include an installation object")
    install = source["installation"]
    for key, valid in (
        ("direction", lambda x: type(x) is int and x in (-1, 1)),
        ("offset", number),
        ("factor", lambda x: x is None or number(x) and x > 0),
        ("max_torque_permille", lambda x: x is None or type(x) is int and 0 <= x <= 1000),
    ):
        values = install.get(key)
        if not isinstance(values, list) or len(values) != 6 or not all(map(valid, values)):
            raise ValueError(f"invalid GUI installation.{key}")
    if (not number(install["jaw_rad_per_rev"]) or install["jaw_rad_per_rev"] == 0
            or not number(install["jaw_offset_rad"])):
        raise ValueError("invalid GUI GR80 encoder calibration")
    gains = source.get("gains")
    if gains is None:  # raw_arm_session returns null until a gain set is selected.
        gains = dict(kp=[80.] * 6, kd=[15.] * 6)
    if not isinstance(gains, dict):
        raise ValueError("invalid GUI gains")
    gravity = source.get("gravity_scale", [1.] * 6)
    for values in (gains.get("kp"), gains.get("kd"), gravity):
        if not isinstance(values, list) or len(values) != 6 or not all(number(v) and v >= 0 for v in values):
            raise ValueError("invalid GUI joint gains or gravity scales")
    limits = source.get("limits")
    if limits is None:
        limits = dict(velocity=.5, acceleration=1.)
    if not isinstance(limits, dict) or not all(
            number(limits.get(k)) and limits[k] > 0 for k in ("velocity", "acceleration")):
        raise ValueError("invalid GUI motion limits")
    if "tool_xml" in source:
        if not source["tool_xml"] or ET.canonicalize(source["tool_xml"], strip_text=True) != ET.canonicalize(
                from_file=TOOL_MODEL, strip_text=True):
            raise ValueError("GUI session must use the configured GR80 product")
    if "arm_xml" in source and ET.canonicalize(source["arm_xml"], strip_text=True) != ET.canonicalize(
            from_file=ARM_MODEL, strip_text=True):
        raise ValueError("GUI session arm differs from the Firefly v2 model")
    return install, gains, gravity, limits


def inventory(interface):
    records, caps = [], []
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        reader.select_sdo_replies(bus, NODES)
        bus.bind((interface,))
        for node in NODES:
            record = reader.observe(bus, node, 3)
            if (not record["disabled"] or any(record["error_codes"]) or record["heartbeat_consumer"]
                    or record["final_heartbeat_consumer"] or record["span_rad"] > .001):
                raise ValueError(f"node {node} must be disabled, stationary, fault-free and released by the GUI")
            records.append(record)
            if node != 15:
                caps.append(reader.read_value(bus, node, 0x4572, 0, "<H"))
    return records, caps


def capture(interface, adapter, records, caps, preferences=None):
    install, gains, gravity, rates = settings(None) if preferences is None else preferences
    template = yaml.safe_load((ROOT / "config/hardware/firefly_y6.meow_mit.example.yaml").read_text())
    profile = binding.bind_profile(template, interface, adapter)
    arm, tool = ET.parse(ARM_MODEL).getroot(), gr80.product(TOOL_MODEL)
    if [r["node"] for r in records] != list(NODES) or len(caps) != 6:
        raise ValueError("expected six arm drives and GR80 at node 15")
    identities = [r["identity"] for r in records]
    if any(not all(type(i[k]) is int and i[k] > 0 for k in reader.IDENTITY_KEYS) for i in identities):
        raise ValueError("incomplete CANopen device identity")
    if len({i["serial_number"] for i in identities}) != len(identities):
        raise ValueError("duplicate motor serial numbers on the selected interface")
    if any(type(v) is not int or not 0 < v <= 1000 for v in caps):
        raise ValueError(f"unsupported or zero device torque ceiling: {caps}")
    if any(v is not None and v != actual for v, actual in zip(install["max_torque_permille"], caps)):
        raise ValueError(f"GUI torque ceilings differ from the programmed device values {caps}")
    q = gr80.jaw_position(records[-1]["position_rev"], install, tool)
    mass, com = gr80.payload(tool, q)
    profile.update(validated=True, calibrated=False, robot_prefix="hexmeow/ubuntu/firefly_y6_meow",
                   urdf_path=str(ARM_MODEL),
                   gui_gr80=dict(factor=install["factor"], jaw_rad_per_rev=install["jaw_rad_per_rev"],
                                 jaw_offset_rad=install["jaw_offset_rad"], jaw_position_rad=q),
                   tip_payload=dict(mount_link="link_6", auxiliary_node_id=15,
                                    identity=dict(identities[-1], model="GR80"), mass_kg=mass,
                                    center_of_mass_xyz_m=com, source_urdf_sha256=gr80.URDF_SHA256,
                                    inertial_calibrated=True))
    profile["bus"].update(shared_mit_drive_limit_permille=caps, auxiliary_node_ids=[15])
    # The SDK preloads the gravity hold at the measured pose before selecting MIT.
    profile["controller"].pop("gravity_startup_slew_rate_nm_s", None)
    for i, j in enumerate(profile["joints"]):
        limits = arm.find(f"joint[@name='{j['name']}']/limit").attrib
        j.update(identity=dict(identities[i], model=f"Meow node {j['node_id']}"),
                 direction=install["direction"][i], zero_offset_rad=install["offset"][i],
                 default_kp=gains["kp"][i], default_kd=gains["kd"][i],
                 gravity_compensation_scale=gravity[i],
                 # ROS deployment's overall and independent PD budgets. The
                 # measured 0x4572 ceiling remains the actual device limit.
                 torque_permille=1000, kp_kd_torque_permille=1000,
                 meow_torque_budget=dict(feedforward_reserve_ratio=0., pd_allocation="remaining"))
        j["limits"].update(position_lower_rad=float(limits["lower"]), position_upper_rad=float(limits["upper"]),
                           measured_position_margin_rad=.003,
                           velocity_rad_s=min(float(limits["velocity"]), rates["velocity"], 2.2340214425527414),
                           acceleration_rad_s2=min(rates["acceleration"], 1.2566370614359172))
    return profile


def installation_digest(profile):
    # The jaw can be repositioned between launches. Its mass distribution is a
    # deterministic function of the reviewed encoder calibration and product.
    snapshot = {**profile, "gui_gr80": dict(profile["gui_gr80"]), "tip_payload": dict(profile["tip_payload"])}
    del snapshot["gui_gr80"]["jaw_position_rad"], snapshot["tip_payload"]["center_of_mass_xyz_m"]
    snapshot["urdf_path"] = hashlib.sha256(ARM_MODEL.read_bytes()).hexdigest()
    return hashlib.sha256(json.dumps(snapshot, sort_keys=True, allow_nan=False).encode()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()
    interface = os.environ["HEX_ARM_CAN_IFACE"]
    adapter = binding.adapter_binding(interface)
    if (adapter["serial"].lower() != os.environ["HEX_ARM_CAN_SERIAL"].lower()
            or adapter["channel"] != int(os.environ["HEX_ARM_CAN_CHANNEL"])):
        raise ValueError("CAN adapter binding changed after selecting the interface")
    raw = os.environ.get("HEX_ARM_GUI_SETTINGS")
    source = json.loads(raw) if raw is not None else None
    if raw is not None and source is None:
        raise ValueError("HEX_ARM_GUI_SETTINGS must contain the GUI installation object")
    preferences = settings(source)
    records, caps = inventory(interface)
    profile = capture(interface, adapter, records, caps, preferences)
    digest = installation_digest(profile)
    exhausted = [j["name"] for j, cap in zip(profile["joints"], caps)
                 if cap >= min(j["torque_permille"], j["kp_kd_torque_permille"])]
    summary = dict(interface=interface, adapter=adapter, motors=[r["identity"] for r in records],
                   drive_limit_permille=caps, source="GUI settings" if raw else "GUI defaults",
                   direction=[j["direction"] for j in profile["joints"]],
                   zero_offset_rad=[j["zero_offset_rad"] for j in profile["joints"]],
                   measured_position_rad=[j["direction"] * math.tau * r["position_rev"] + j["zero_offset_rad"]
                                          for j, r in zip(profile["joints"], records)],
                   gui_gr80=profile["gui_gr80"], payload=profile["tip_payload"], installation_sha256=digest,
                   joints_without_shared_mit_headroom=exhausted)
    print(json.dumps(summary, ensure_ascii=False), flush=True)
    if args.execute:
        if exhausted:
            raise ValueError(f"programmed drive ceiling leaves no shared MIT torque headroom on {', '.join(exhausted)}")
        if os.environ.get("HEX_ARM_GUI_QUALIFIED_SHA256") != digest:
            raise ValueError("execution requires HEX_ARM_GUI_QUALIFIED_SHA256 matching this installation's reviewed shared MIT settings")
        profile["calibrated"] = profile["bus"]["shared_mit_qualified"] = True
    if args.output:
        with args.output.open("x", encoding="utf-8") as stream:
            yaml.safe_dump(profile, stream, sort_keys=False)


if __name__ == "__main__":
    try:
        main()
    except (KeyError, OSError, TypeError, ValueError, ET.ParseError, RuntimeError) as error:
        sys.exit(f"error: GUI GR80 capture: {error}")
