"""Tests for the explore maths and a dry run against the fake ESP32. No hardware."""
import pytest

from robot.explore import (ExploreMap, ExploreSettings, Explorer, Pose, choose_direction,
                           clean_distance, room_along, scan_points, wrap)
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


def test_prefers_new_ground_over_going_back():
    # Round 2 of the real floor run: ahead (0) worst neighbour 71 cm, back (180) worst 76 cm.
    d = [171, 78, 57, 55, 55, 92, 76, 81, 50, 7, 108, 71]
    assert choose_direction(ring(d), 60) == 180                        # without memory: goes back
    assert choose_direction(ring(d), 60, came_from=180) == 0           # with it: new ground


def test_goes_back_from_a_dead_end():
    d = [30, 30, 30, 30, 30, 120, 150, 120, 30, 30, 30, 30]           # only way out is back (180)
    assert choose_direction(ring(d), 60, came_from=180) == 180


def test_boxed_in():
    assert choose_direction(ring([35] * 12), min_clear_cm=60) is None
    assert choose_direction([], 60) is None


HALF_PATH = 22 / 2 + 10      # the robot's half width + side margin


def test_corridor_is_not_boxed_in():
    # Real scan 2026-12-09: 2.3 m ahead, the bed 52 cm away at 30 deg left (26 cm to the
    # side of the path: the robot fits), a wall 25-28 cm on the right.
    d = [229, 52, 53, 99, 57, 45, 43, 50, 28, 25, 52, 67]
    assert choose_direction(ring(d), 60) is None                          # old rule: "boxed in"
    assert choose_direction(ring(d), 60, half_path_cm=HALF_PATH) == 0     # fits: straight ahead


def test_path_blocked_by_something_just_beside_it():
    # Something 40 cm away at 30 deg is only 20 cm to the side: the robot's body would hit it
    # after ~35 cm, less than the 60 cm needed.
    d = [200, 40, 300, 300, 300, 300, 300, 300, 300, 300, 300, 300]
    assert room_along(ring(d), 0, HALF_PATH) == pytest.approx(40 * 0.866, abs=0.5)
    assert choose_direction(ring(d), 60, half_path_cm=HALF_PATH) != 0


def test_path_rule_still_boxed_in_and_dead_end():
    assert choose_direction(ring([35] * 12), 60, half_path_cm=HALF_PATH) is None
    d = [30, 30, 30, 30, 30, 120, 150, 120, 30, 30, 30, 30]
    assert choose_direction(ring(d), 60, came_from=180, half_path_cm=HALF_PATH) == 180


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


# --- IMU turns ---------------------------------------------------------------

class TurnTable:
    """A pretend robot + IMU: while MOVE says turn, every IMU reading has turned a bit more.
    After STOP it coasts `coast` degrees further."""

    def __init__(self, deg_per_read=4.0, coast=3.0, start_yaw=0.0, stuck=False, imu_dies_after=None):
        self.yaw_now = start_yaw
        self.wz = 0.0
        self.deg_per_read = deg_per_read
        self.coast = coast
        self.stuck = stuck
        self.reads = 0
        self.imu_dies_after = imu_dies_after
        self.stops = 0

    # link side
    def move(self, vx, vy, wz):
        self.wz = wz

    def stop(self):
        if self.wz:
            self.yaw_now = wrap(self.yaw_now + self.coast * (1 if self.wz > 0 else -1))
        self.wz = 0.0
        self.stops += 1
        return True

    def is_locked(self):
        return False

    def lock_reason(self):
        return None

    def distance(self):
        self._dist_n = getattr(self, "_dist_n", 0) + 1
        return 150, 0.01 + (self._dist_n % 10) / 100   # a fresh reading each time

    # IMU side
    def yaw(self):
        from robot.imu import IMUError
        self.reads += 1
        if self.imu_dies_after is not None and self.reads > self.imu_dies_after:
            raise IMUError("IMU stopped answering (Remote I/O error): check the 4 wires")
        if self.wz and not self.stuck:
            self.yaw_now = wrap(self.yaw_now + self.deg_per_read * (1 if self.wz > 0 else -1))
        return self.yaw_now


def imu_explorer(table, **settings):
    s = ExploreSettings(settle_s=0, turn_deg_per_s=60, **settings)
    return Explorer(table, s, say=lambda m: None, imu=table)


def test_imu_turn_left_records_real_angle():
    t = TurnTable()
    ex = imu_explorer(t)
    ex.turn(90)
    # turns until 85 (90 - stop_early 5), then coasts 3 more: the pose gets what really happened
    assert 85 <= ex.pose.heading <= 92
    assert ex.pose.heading == pytest.approx(t.yaw_now)
    assert t.wz == 0 and t.stops >= 1


def test_imu_turn_right_across_180():
    t = TurnTable(start_yaw=-170.0)        # turning right from -170 crosses -180/+180
    ex = imu_explorer(t)
    ex.turn(-60)
    assert -62 <= ex.pose.heading <= -54     # it turned about 60 right, not 300
    assert wrap(t.yaw_now - (-170.0)) == pytest.approx(ex.pose.heading)


def test_imu_scan_ends_facing_start(monkeypatch):
    monkeypatch.setattr("robot.explore.time.sleep", lambda s: None)   # no real waiting needed
    t = TurnTable(deg_per_read=4.0, coast=6.0)   # overshoots every step
    ex = imu_explorer(t, scan_steps=12)
    scan = ex.scan()
    assert len(scan) == 12
    assert abs(wrap(t.yaw_now)) <= 10              # errors don't add up over 12 steps
    angles = [a for a, _ in scan]
    assert angles == sorted(angles) and angles[0] == 0


def test_imu_stuck_wheels_stop_the_turn():
    t = TurnTable(stuck=True)
    ex = Explorer(t, ExploreSettings(settle_s=0, turn_deg_per_s=600), say=lambda m: None, imu=t)
    with pytest.raises(Exception, match="took too long"):
        ex.turn(30)
    assert t.wz == 0


def test_imu_dying_mid_turn_stops_the_wheels():
    t = TurnTable(imu_dies_after=3)
    ex = imu_explorer(t)
    assert ex.run(rounds=1) == "stopped"
    assert t.wz == 0
