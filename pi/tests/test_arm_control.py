"""Tests for poses and the sanitize routine, against the fake ESP32. No hardware."""
import threading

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


def test_sanitize_needs_a_reach_pose():
    fake = FakeEsp32()
    link, arm = make_arm(fake)
    del arm.poses["reach"]
    assert arm.sanitize(seconds=0.1, on_step=lambda s: None) == "no_pose"
    link.close()


def test_sanitize_reaches_lights_and_returns_to_rest():
    fake = FakeEsp32()
    link, arm = make_arm(fake)
    assert arm.sanitize(seconds=0.3, on_step=lambda s: None) == "done"
    assert fake.arm == POSES["rest"]
    assert fake.arm_light_level == 0                    # light off at the end
    assert "ARMLIGHT 255" in fake.received              # it was on during the sweep
    assert fake.sent("SERVO 3")                         # the wrist swept
    link.close()


def test_person_stops_sanitize_and_light_stays_off():
    fake = FakeEsp32()
    link, arm = make_arm(fake)
    threading.Timer(0.3, fake.see_person).start()       # someone walks up mid-sanitize
    assert arm.sanitize(seconds=3, on_step=lambda s: None) == "person"
    assert fake.arm_light_level == 0
    assert fake.received.count("ARMLIGHT 255") == 1     # never turned back on
    link.close()


def test_sanitize_refused_while_locked():
    fake = FakeEsp32(lock_reason="warmup")
    link, arm = make_arm(fake)
    import time
    time.sleep(0.2)
    assert arm.sanitize(seconds=0.3, on_step=lambda s: None) == "refused"
    assert "ARMLIGHT 255" not in fake.received
    link.close()
