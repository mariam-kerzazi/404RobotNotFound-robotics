"""Tests for joints and poses, against the fake ESP32. No hardware."""

import pytest

from robot.arm_control import Arm, joint_index
from robot.arm_poses import load_poses, save_pose
from robot.serial_link import SerialLink
from tests.fake_esp32 import FakeEsp32

POSES = {"rest": [90, 90, 90, 90, 90], "reach": [90, 40, 130, 90, 60]}


def make_arm(fake):
    link = SerialLink("fake", serial_factory=lambda: fake, ready_timeout_s=1.0)
    link.open()
    arm = Arm(link)
    arm.poses = dict(POSES)   # don't depend on the real arm_poses.yaml
    return link, arm


def test_joint_names():
    assert joint_index("shoulder") == 1
    assert joint_index("4") == 4
    with pytest.raises(ValueError):
        joint_index("elbow")


def test_poses_file_round_trip(tmp_path):
    path = tmp_path / "poses.yaml"
    assert load_poses(path) == {"rest": [90, 90, 90, 90, 90]}   # default when missing
    save_pose("Reach", [90, 40.4, 130, 90, 60], path)
    assert load_poses(path)["reach"] == [90, 40, 130, 90, 60]
    with pytest.raises(ValueError):
        save_pose("bad name!", [90] * 5, path)


def test_firmware_start_pose_is_park():
    """After a restart the ESP32 snaps the arm to ARM_START: it must be the pose every run ends in."""
    import re
    from pathlib import Path
    from robot.arm_poses import load_poses
    from robot.service.arm_track import ARM_START, SAFE_PARK
    config_h = Path(__file__).resolve().parents[2] / "esp32" / "robot_body" / "config.h"
    numbers = re.search(r"ARM_START\[5\]\s*=\s*\{([^}]*)\}", config_h.read_text(encoding="utf-8")).group(1)
    start = [int(n) for n in numbers.split(",")]
    assert start == list(load_poses()["park"]) == list(ARM_START) == list(SAFE_PARK)
