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
