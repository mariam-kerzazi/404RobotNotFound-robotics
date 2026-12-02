"""Tests for the explore maths and a dry run against the fake ESP32. No hardware."""
import pytest

from robot.explore import (ExploreMap, ExploreSettings, Explorer, Pose, choose_direction,
                           clean_distance, scan_points, wrap)
from robot.serial_link import SerialLink
from tests.fake_esp32 import FakeEsp32


def ring(distances):
    step = 360 / len(distances)
    return [(i * step, d) for i, d in enumerate(distances)]


def test_clean_distance():
    assert clean_distance(-1, 300) == 300     # no echo = open
    assert clean_distance(None, 300) == 0     # unknown = blocked
    assert clean_distance(0, 300) == 0
    assert clean_distance(500, 300) == 300


def test_picks_the_widest_open_direction():
    # 12 directions; 90..150 deg (indexes 3-5) is a wide open area, 0 deg is a narrow gap.
    d = [200, 40, 40, 250, 260, 250, 40, 40, 40, 40, 40, 40]
    assert choose_direction(ring(d), min_clear_cm=60) == 120


def test_prefers_straight_ahead_on_a_tie():
    assert choose_direction(ring([300] * 12), min_clear_cm=60) == 0


def test_boxed_in():
    assert choose_direction(ring([35] * 12), min_clear_cm=60) is None
    assert choose_direction([], 60) is None


def test_pose_and_points():
    assert wrap(270) == -90 and wrap(-190) == 170
    p = Pose().turned(90).moved(100)            # turn left, drive 1 m
    assert p.x == pytest.approx(0) and p.y == pytest.approx(100)
    pts = scan_points(Pose(), [(0, 50), (90, 300), (180, -1)], max_range_cm=300)
    assert pts == [pytest.approx((50, 0))]       # 300 (max) and -1 hit nothing


def test_map_files(tmp_path):
    m = ExploreMap()
    m.add_scan(Pose(), ring([100] * 12), 300)
    m.poses.append(Pose(40, 0, 0))
    m.save_json(tmp_path / "map.json")
    assert '"scans"' in (tmp_path / "map.json").read_text()
    try:
        import cv2  # noqa: F401
    except ImportError:
        pytest.skip("OpenCV not installed")
    assert m.save_png(tmp_path / "map.png")


def test_settings_from_config():
    s = ExploreSettings.from_config({"explore": {"scan_steps": 8, "turn_deg_per_s": "120", "nonsense": 1}})
    assert s.scan_steps == 8 and s.turn_deg_per_s == 120.0


def test_dry_run_against_fake_esp32():
    fake = FakeEsp32(distance_cm=150)
    link = SerialLink("fake", serial_factory=lambda: fake, ready_timeout_s=1.0)
    link.open()
    fast = ExploreSettings(scan_steps=4, turn_deg_per_s=3600, drive_cm_per_s=400, step_cm=40, settle_s=0)
    ex = Explorer(link, fast, say=lambda s: None)
    assert ex.run(rounds=1) == "done"
    assert fake.sent("MOVE") and fake.received[-1] == "STOP"
    assert len(ex.map.scans) == 1 and len(ex.map.poses) == 2
    link.close()


def test_person_lock_stops_exploring():
    fake = FakeEsp32(distance_cm=150, lock_reason="person")
    link = SerialLink("fake", serial_factory=lambda: fake, ready_timeout_s=1.0)
    link.open()
    import time
    time.sleep(0.2)
    ex = Explorer(link, ExploreSettings(scan_steps=4, settle_s=0), say=lambda s: None)
    assert ex.run(rounds=1) == "stopped"
    assert not fake.sent("MOVE")
    link.close()
