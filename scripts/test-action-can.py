#!/usr/bin/env python3
"""Run a Jazzy FollowJointTrajectory goal through the real plugin and SDK on in-memory CAN."""
import argparse
import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from hex_arm_bringup.model import write_controller_config
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from trajectory_msgs.msg import JointTrajectoryPoint
import xacro
import yaml


ROOT = Path(__file__).resolve().parents[1]
CONTROLLER = ROOT / "src/hex_arm_controller"
JOINTS = [f"joint_{i}" for i in range(1, 7)]
AMPLITUDE = 0.12  # rad
LEG_TIME = 2.0    # s


def executable(package, name):
    return str(Path(get_package_prefix(package)) / "lib" / package / name)


def send_goal():
    rclpy.init()
    node = rclpy.create_node("action_can_probe")
    try:
        client = ActionClient(node, FollowJointTrajectory,
                              "/firefly_arm_controller/follow_joint_trajectory")
        if not client.wait_for_server(timeout_sec=15.0):
            raise RuntimeError("trajectory action server did not appear")
        start = node.get_clock().now() + Duration(seconds=0.5)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        goal.trajectory.header.stamp = start.to_msg()
        for t, q in [(0.0, 0.0), (LEG_TIME, AMPLITUDE), (2 * LEG_TIME, 0.0)]:
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=[q, 0., 0., 0., 0., 0.], velocities=[0.] * 6,
                time_from_start=Duration(seconds=t).to_msg()))
        pending = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, pending, timeout_sec=5)
        assert pending.done() and pending.result().accepted, "action goal not accepted"
        result = pending.result().get_result_async()
        rclpy.spin_until_future_complete(node, result, timeout_sec=12)
        assert result.done(), "action did not finish"
        assert result.result().status == GoalStatus.STATUS_SUCCEEDED, result.result().result

        # Cancel during the stationary first segment. The subsequent movement
        # was already accepted by JTC and must never reach the CAN lanes.
        cancelled = FollowJointTrajectory.Goal()
        cancelled.trajectory.joint_names = JOINTS
        for t, q in [(0.0, 0.0), (1.0, 0.0), (2.0, -AMPLITUDE)]:
            cancelled.trajectory.points.append(JointTrajectoryPoint(
                positions=[q, 0., 0., 0., 0., 0.], velocities=[0.] * 6,
                time_from_start=Duration(seconds=t).to_msg()))
        pending = client.send_goal_async(cancelled)
        rclpy.spin_until_future_complete(node, pending, timeout_sec=5)
        assert pending.done() and pending.result().accepted
        handle = pending.result()
        time.sleep(0.2)
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cancel, timeout_sec=5)
        assert cancel.done() and cancel.result().goals_canceling
        finished = handle.get_result_async()
        rclpy.spin_until_future_complete(node, finished, timeout_sec=5)
        assert finished.done() and finished.result().status == GoalStatus.STATUS_CANCELED
        time.sleep(2.0)
        return start.nanoseconds * 1e-9
    finally:
        node.destroy_node()
        rclpy.shutdown()


def verify_trace(samples, start):
    segment = [s for s in samples if 0 <= s["time_s"] - start <= 2 * LEG_TIME]
    assert segment and segment[0]["time_s"] - start < 0.05, "missing start of trajectory"
    assert segment[-1]["time_s"] - start > 2 * LEG_TIME - 0.05, "missing end of trajectory"
    # A single 100 Hz controller period, transport/servo scheduling and wire quantization.
    max_delay = 0.05
    q_step = math.tau / 65535
    dq_step = 20 * math.tau / 4095
    max_speed = 1.5 * AMPLITUDE / LEG_TIME
    max_acceleration = 6 * AMPLITUDE / LEG_TIME**2
    previous = segment[0]["time_s"]
    for s in segment:
        stamp = s["time_s"]
        assert stamp - previous < max_delay, ("gap in shared RPDOs", previous, stamp)
        previous = stamp
        t = stamp - start
        forward = t < LEG_TIME
        u = (t if forward else 2 * LEG_TIME - t) / LEG_TIME
        q = AMPLITUDE * u**2 * (3 - 2 * u)
        dq = (1 if forward else -1) * AMPLITUDE * 6 * u * (1 - u) / LEG_TIME
        # Joint 1 has negative electrical direction in this installation fixture.
        actual_q = -math.tau * s["q_rev"][0]
        actual_dq = -math.tau * s["dq_rev_s"][0]
        assert abs(actual_q - q) <= max_speed * max_delay + 2 * q_step, (t, actual_q, q)
        assert abs(actual_dq - dq) <= max_acceleration * max_delay + dq_step, (t, actual_dq, dq)
        assert all(abs(v * math.tau) <= 2 * q_step for v in s["q_rev"][1:])
        assert all(abs(v * math.tau) <= dq_step for v in s["dq_rev_s"][1:])
    after = [s for s in samples if s["time_s"] >= start + 2 * LEG_TIME + 0.1]
    assert after and after[-1]["time_s"] - after[0]["time_s"] >= 2.0
    assert all(abs(s["q_rev"][0] * math.tau) <= 2 * q_step for s in after), "cancelled motion reached CAN"
    print(f"Verified {len(segment)} shared MIT frames over {2 * LEG_TIME:g} s")


def stop(child):
    if child.poll() is None:
        child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=12)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()
            raise


def memory_profile(gui_gr80):
    if gui_gr80:
        spec = importlib.util.spec_from_file_location("gui_capture", ROOT / "scripts/gui-gr80-profile.py")
        gui = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(gui)
        adapter = dict(driver="gs_usb", vendor_id=0x1209, product_id=0x2323,
                       serial="0" * 32, channel=0)
        records = [dict(node=n, position_rev=0., identity=dict(vendor_id=0x00686578,
                        product_code=0x6C64BCAA, revision=1, serial_number=n)) for n in gui.NODES]
        profile = gui.capture("can_mock", adapter, records, [300] * 6)
        profile["calibrated"] = profile["bus"]["shared_mit_qualified"] = True
        return profile
    profile = yaml.safe_load((CONTROLLER / "test/firefly_y6.mock.yaml").read_text())
    profile["bus"].update(heartbeat_node_id=10, shared_mit_qualified=True,
                          shared_mit_drive_limit_permille=[100] * 6)
    profile["controller"]["loop_hz"] = 500
    for i, joint in enumerate(profile["joints"]):
        joint.update(direction=-1 if i == 0 else 1, gravity_compensation_scale=0,
                     torque_permille=650, kp_kd_torque_permille=500)
        joint["identity"].update(vendor_id=0x00686578, product_code=0x6C64BCAA,
                                 model="HachiMeow 4342")
    return profile


def run(fixture, tmp, gui_gr80):
    profile = memory_profile(gui_gr80)
    config = tmp / "memory.yaml"
    config.write_text(yaml.safe_dump(profile))
    with socket.socket() as reserve:
        reserve.bind(("127.0.0.1", 0))
        endpoint = f"tcp/127.0.0.1:{reserve.getsockname()[1]}"
    trace = tmp / "frames.json"
    urdf = ROOT / "src/xpkg_urdf_firefly_y6/urdf/xpkg_urdf_firefly_y6.urdf"
    description = Path(get_package_share_directory("hex_arm_description")) / "urdf/firefly_y6.urdf.xacro"
    xml = xacro.process_file(str(description), mappings={
        "backend": "real", "zenoh_connect": endpoint, "robot_prefix": profile["robot_prefix"],
    }).toxml()
    if gui_gr80:
        from hex_arm_bringup.gr80 import mount
        xml = mount(xml, "", profile["gui_gr80"])
    params = tmp / "description.yaml"
    params.write_text(yaml.safe_dump({"/robot_state_publisher": {"ros__parameters": {"robot_description": xml}}}))
    bringup = Path(get_package_share_directory("hex_arm_bringup")) / "config"
    controllers = write_controller_config(bringup / "controllers.yaml", directory=tmp,
                                          overrides_path=bringup / "controllers_real.yaml")
    log = tmp / "launch.log"
    with log.open("w") as output:
        def launch(*cmd):
            return subprocess.Popen(cmd, stdout=output, stderr=subprocess.STDOUT)
        driver = launch(str(fixture), "--profile", config, "--urdf", urdf,
                        "--listen", endpoint, "--trace", trace)
        children = []
        try:
            deadline = time.monotonic() + 20
            while "Memory CAN driver ready" not in log.read_text():
                if driver.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError("memory CAN driver failed to initialize")
                time.sleep(0.05)
            children.append(launch(executable("robot_state_publisher", "robot_state_publisher"),
                                   "--ros-args", "--params-file", params))
            manager_args = ["--ros-args", "--params-file", controllers]
            if gui_gr80:
                manager_args.extend(["-p", "hardware_components_initial_state.inactive:=[FireflyY6System]"])
            children.append(launch(executable("controller_manager", "ros2_control_node"),
                                   *manager_args))
            if gui_gr80:
                report = tmp / "startup.json"
                subprocess.run([executable("hex_arm_bringup", "commission-startup-ros.py"),
                                "--profile", config, "--allow-motion", "--activate-controllers",
                                "--hardware-startup-timeout-sec", "30", "--output", report],
                               check=True, timeout=75, stdout=output, stderr=subprocess.STDOUT)
                startup = json.loads(report.read_text())
                assert startup["passed"] and startup["startup_mode"] == "measured_hold"
            else:
                subprocess.run([executable("controller_manager", "spawner"), "firefly_arm_controller",
                                "--param-file", controllers], check=True, timeout=40, stdout=output,
                               stderr=subprocess.STDOUT)
            start = send_goal()
        finally:
            try:
                for child in reversed(children):
                    stop(child)
            finally:
                stop(driver)
    assert driver.returncode == 0, "memory driver failed to shut down"
    verify_trace(json.loads(trace.read_text()), start)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixture", type=Path, help="use an already built test peer")
    parser.add_argument("--gui-gr80", action="store_true", help="use the GUI installation with a passive GR80")
    args = parser.parse_args()
    os.environ.setdefault("ROS_DOMAIN_ID", str(30 + os.getpid() % 70))
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    with tempfile.TemporaryDirectory(prefix="hex-arm-action-can-") as directory:
        tmp = Path(directory)
        fixture = args.fixture
        if fixture is None:
            build = subprocess.run(["cargo", "build", "--release", "--locked", "--manifest-path",
                                    str(CONTROLLER / "Cargo.toml"), "--example", "action_can_fixture",
                                    "--message-format=json-render-diagnostics"],
                                   check=True, text=True, stdout=subprocess.PIPE)
            fixture = next(Path(obj["executable"]) for line in build.stdout.splitlines()
                           if (obj := json.loads(line)).get("target", {}).get("name") == "action_can_fixture"
                           and obj.get("executable"))
        try:
            run(fixture.resolve(), tmp, args.gui_gr80)
        except BaseException:
            if (tmp / "launch.log").exists():
                print((tmp / "launch.log").read_text())
            raise
