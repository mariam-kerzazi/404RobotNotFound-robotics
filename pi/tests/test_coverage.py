"""Tests for robot/coverage.py (the back-and-forth cleaning drive), run in the 2D simulator."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot.coverage import Coverage, CoverageSettings
from scripts.sim_coverage import run
from sim.robot import SimClock, SimRobot
from sim.score import coverage_percent
from sim.world import Item, Room


def quiet(*_):
    pass


@pytest.fixture(scope="module")
def open_run():
    return run("open", say=quiet)


def test_open_room_is_mostly_covered_without_bumping(open_run):
    result, bot, cov = open_run
    assert result == "done"
    assert bot.bumps == 0
    # 77 % with rows ending 15 cm from the wall; 25 cm (room to turn) leaves a strip: ~69 %
    assert coverage_percent(bot.room, bot.path) >= 65


def test_light_bar_is_on_while_cleaning_and_off_at_the_end(open_run):
    _, bot, _ = open_run
    assert bot.lit_moving_s > 60
    assert bot.dark_moving_s == 0
    assert bot.light_level == 0


def test_both_items_are_noted_once_each(open_run):
    _, _, cov = open_run
    assert cov.items_seen == 2


def test_corridor_finishes_without_bumping():
    result, bot, _ = run("corridor", say=quiet)
    assert result == "done"
    assert bot.bumps == 0
    assert bot.light_level == 0


def test_a_lock_mid_run_stops_it_and_turns_the_light_off():
    def lock_after_a_minute(bot):
        bot.clock.on_tick(lambda dt: setattr(bot, "locked_reason", "PIR")
                          if bot.clock.t > 60 else None)
    result, bot, _ = run("open", say=quiet, before_run=lock_after_a_minute)
    assert result == "stopped"
    assert bot.light_level == 0
    assert bot.dark_moving_s == 0


def test_light_level_zero_leaves_the_light_off():
    config = {"coverage": {"light_level": 0, "max_rows": 2}}
    from robot.config import load_config
    full = load_config()
    full = {**full, "coverage": config["coverage"]}
    _, bot, cov = run("open", config=full, say=quiet)
    assert cov.rows_done == 2
    assert bot.lit_moving_s == 0


def test_settings_come_from_the_coverage_section():
    s = CoverageSettings.from_config({"coverage": {"lane_cm": 18, "max_rows": "5"},
                                      "lights": {"on_level": 120}})
    assert s.lane_cm == 18.0
    assert s.max_rows == 5
    assert s.light_level == 120


def test_fake_camera_sees_items_in_the_path_only():
    room = Room()
    room.add_box(-200, -200, 200, 200)
    bot = SimRobot(room, SimClock())
    room.items.append(Item(50, 40))          # well off to the left: the robot would pass it
    assert not bot.item_ahead()
    room.items.append(Item(45, 5))           # straight ahead, 25 cm past the front
    assert bot.item_ahead()
    room.items[:] = [Item(120, 0)]           # in the path but still far
    assert not bot.item_ahead()


# ---------------------------------------------------------------- the real camera's "in the path"

from robot.approach import ApproachSettings, wanted_offset  # noqa: E402
from robot.coverage import in_path, item_sideways_cm  # noqa: E402

CAM = ApproachSettings(camera_right_cm=2.7, camera_yaw_deg=-0.9, half_fov_deg=26)


@pytest.mark.parametrize("cm", [19, 40, 97])
def test_dead_ahead_item_is_on_the_centre_line(cm):
    side = item_sideways_cm(wanted_offset(cm, CAM), cm, 26, 2.7, -0.9)
    assert side == pytest.approx(0, abs=0.01)


def test_item_ahead_and_close_is_in_the_path():
    assert in_path(wanted_offset(30, CAM), 30, CAM)


def test_left_is_positive_right_is_negative():
    assert item_sideways_cm(-0.5, 40, 26, 2.7, -0.9) > 0
    assert item_sideways_cm(+0.5, 40, 26, 2.7, -0.9) < 0


def test_item_at_the_right_edge_of_the_picture_is_beside_the_path():
    # At 40 cm the whole picture is only about +-20 cm wide: only its very edge is clear
    # of the robot (the camera sits right of centre, so the right edge is further out).
    assert item_sideways_cm(+0.95, 40, 26, 2.7, -0.9) < -19
    assert not in_path(+0.95, 40, CAM)


def test_item_too_far_ahead_is_not_in_the_path_yet():
    assert not in_path(wanted_offset(60, CAM), 60, CAM)


# ------------------------------ wall distance vs. a close bottle -------------------------

class _Link:
    """Ultrasonic always reads `cm` (fresh); records moves."""
    def __init__(self, cm):
        self.cm = cm
    def distance(self):
        return self.cm, 0.05
    def move(self, *a):
        pass
    def stop(self):
        pass


class _Ex:
    def __init__(self, cm):
        from robot.explore import Pose
        self.link = _Link(cm)
        self.pose = Pose(0, 0, 0)
        self.s = type("S", (), {"drive_cm_per_s": 20.0, "drive_speed": 0.4})()
        self.map = type("M", (), {"poses": []})()
    def _check(self):
        pass


def test_rows_end_further_from_the_wall_by_default():
    assert CoverageSettings().wall_cm == 25.0


def test_something_close_ahead_is_a_wall_when_no_bottle_is_seen():
    cov = Coverage(_Ex(20), CoverageSettings(), say=quiet, on_row_step=lambda: None)
    assert cov.drive_until_wall(100)[1] == "wall"


def test_a_close_bottle_is_driven_to_not_turned_from():
    cov = Coverage(_Ex(20), CoverageSettings(), say=quiet, on_row_step=lambda: "bottle")
    assert cov.drive_until_wall(100)[1] == "bottle"


def test_a_close_bag_is_still_a_wall():
    cov = Coverage(_Ex(20), CoverageSettings(), say=quiet, on_row_step=lambda: "obstacle")
    assert cov.drive_until_wall(100)[1] == "wall"
