"""Exercise the GUI capture and model with in-memory CAN readings."""
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml
from ament_index_python.packages import get_package_prefix

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("gui_capture", ROOT / "scripts/gui-gr80-profile.py")
gui = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gui)


def fixture():
    adapter = dict(driver="gs_usb", vendor_id=0x1209, product_id=0x2323, serial="ab" * 16, channel=2)
    records = [dict(node=n, position_rev=0., identity=dict(vendor_id=0x686578, product_code=0x6c64bcaa,
                   revision=1, serial_number=100 + n)) for n in gui.NODES]
    return adapter, records, [300] * 6


def test_capture_uses_live_identities_limits_and_gui_coordinates():
    adapter, records, caps = fixture()
    install, *_ = gui.settings(None)
    install["offset"][2], install["factor"][1] = .12, 1.17
    p = gui.capture("can2", adapter, records, caps, gui.settings({"installation": install}))
    assert not p["calibrated"] and not p["bus"]["shared_mit_qualified"]
    assert p["joints"][2]["zero_offset_rad"] == .12 and p["gui_gr80"]["factor"][1] == 1.17
    assert p["bus"]["shared_mit_drive_limit_permille"] == caps
    assert p["tip_payload"]["identity"]["serial_number"] == 115
    assert p["tip_payload"]["mass_kg"] == pytest.approx(.64)
    assert p["tip_payload"]["center_of_mass_xyz_m"] == pytest.approx([.00354765625, .0000171875, .04569513749])
    digest = gui.installation_digest(p)
    records[-1]["position_rev"] = -.1
    opened = gui.capture("can2", adapter, records, caps, gui.settings({"installation": install}))
    assert opened["gui_gr80"]["jaw_position_rad"] == pytest.approx(-.24)
    # Both jaw COMs are on their pivot axes in this product revision.
    assert opened["tip_payload"]["center_of_mass_xyz_m"] == pytest.approx(p["tip_payload"]["center_of_mass_xyz_m"])
    assert gui.installation_digest(opened) == digest
    for key in ("serial_number", "revision"):
        p["joints"][0]["identity"][key] += 1
        assert gui.installation_digest(p) != digest
        p["joints"][0]["identity"][key] -= 1
    install["max_torque_permille"][2] = 400
    with pytest.raises(ValueError, match="programmed"):
        gui.capture("can2", adapter, records, caps, gui.settings({"installation": install}))


def test_execution_requires_matching_commissioned_installation(tmp_path, monkeypatch, capsys):
    adapter, readings, caps = fixture()
    monkeypatch.setenv("HEX_ARM_CAN_IFACE", "can2")
    monkeypatch.setenv("HEX_ARM_CAN_SERIAL", adapter["serial"])
    monkeypatch.setenv("HEX_ARM_CAN_CHANNEL", "2")
    monkeypatch.delenv("HEX_ARM_GUI_SETTINGS", raising=False)
    monkeypatch.delenv("HEX_ARM_GUI_QUALIFIED_SHA256", raising=False)
    monkeypatch.setattr(gui.binding, "adapter_binding", lambda iface: adapter)
    monkeypatch.setattr(gui, "inventory", lambda iface: (readings, caps))
    monkeypatch.setattr(sys, "argv", ["gui-gr80-profile"])
    gui.main()
    digest = json.loads(capsys.readouterr().out)["installation_sha256"]
    output = tmp_path / "snapshot.yaml"
    monkeypatch.setattr(sys, "argv", ["gui-gr80-profile", "--output", str(output), "--execute"])
    with pytest.raises(ValueError, match="QUALIFIED"):
        gui.main()
    assert not output.exists()
    monkeypatch.setenv("HEX_ARM_GUI_QUALIFIED_SHA256", digest)
    gui.main()
    profile = yaml.safe_load(output.read_text())
    assert profile["calibrated"] and profile["bus"]["shared_mit_qualified"]
    caps[1] += 1
    with pytest.raises(ValueError, match="QUALIFIED"):
        gui.main()
    caps[1] = 1000
    with pytest.raises(ValueError, match="headroom on joint_2"):
        gui.main()


def test_generated_profiles_pass_the_installed_drivers_offline_validation(tmp_path):
    adapter, records, caps = fixture()
    profile = gui.capture("can2", adapter, records, caps)
    driver = Path(get_package_prefix("hex_arm_controller")) / "lib/hex_arm_controller/hex_arm_controller"
    for execution in (False, True):
        profile["calibrated"] = profile["bus"]["shared_mit_qualified"] = execution
        path = tmp_path / "installation.yaml"
        path.write_text(yaml.safe_dump(profile))
        result = subprocess.run([str(driver), "--validate-profile-only", "--profile", str(path),
                                 "--check-pose-rad", "0.2", "-0.6", "0.7", "-0.3", "0.1", "0.2"],
                                text=True, capture_output=True)
        assert result.returncode == 0, result.stderr
        assert "node=15 mount=link_6 mass_kg=0.64" in result.stdout


def test_mounted_gripper_visual_collision_and_tcp_share_flange():
    adapter, readings, caps = fixture()
    p = gui.capture("can2", adapter, readings, caps)
    arm = "<robot name='firefly'><link name='arm_link_6'/></robot>"
    xml = ET.fromstring(gui.gr80.mount(arm, "arm_", p["gui_gr80"]))
    body = xml.find("link[@name='arm_gr80_base']")
    assert len(body.findall("visual")) == 4 and len(body.findall("collision")) == 2
    assert xml.find("joint[@name='arm_gr80_mount']/parent").get("link") == "arm_link_6"
    tcp = xml.find("joint[@name='arm_gr80_tcp_joint']")
    assert tcp.find("child").get("link") == "arm_gr80_tcp"
    assert list(map(float, tcp.find("origin").get("xyz").split())) == [0., 0., .13]
    assert all(j.get("type") == "fixed" for j in xml.findall("joint"))


def test_gr80_endpoint_uses_sdk_feedback_allowance():
    install, *_ = gui.settings(None)
    model = gui.gr80.product(gui.TOOL_MODEL)
    assert gui.gr80.jaw_position(-.2709 / 2.4, install, model) == -.266
    with pytest.raises(ValueError, match="calibrated travel"):
        gui.gr80.jaw_position(-.2711 / 2.4, install, model)
