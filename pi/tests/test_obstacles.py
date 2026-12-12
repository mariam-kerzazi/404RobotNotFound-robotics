"""Big soft obstacles (a bag) that the ultrasonic can't hear: the camera stops the robot.
Unit tests for robot/vision.py obstacle_in_path, then whole cleaning runs in the simulator."""
import copy
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import robot.coverage as coverage
import robot.explore as explore
from robot.config import load_config
from robot.vision import (ITEM_CLASSES, Item, ObstacleSettings, is_cup_or_bottle,
                          obstacle_classes, obstacle_in_path)
from scripts.mission import run_sim
from sim.robot import SimClock, SimIMU, SimRobot, SimSettings
from sim.world import Item as RoomItem
from sim.world import SoftObstacle, open_room

BASE = load_config()
S = ObstacleSettings()


def bag(x0, x1, bottom, label="backpack", score=0.8):
    return Item(label, score, (x0, 0.3, x1, bottom))


# ---------------------------------------------------------------- the decision

def test_close_bag_in_the_middle_is_an_obstacle():
    assert obstacle_in_path([bag(0.35, 0.65, 0.95)], S) is not None


def test_far_bag_is_not_yet():
    assert obstacle_in_path([bag(0.45, 0.55, 0.6)], S) is None


def test_very_wide_box_counts_as_close_even_if_its_bottom_is_cut_off_high():
    assert obstacle_in_path([bag(0.1, 0.9, 0.7)], S) is not None


def test_close_bag_at_the_picture_edge_is_beside_the_path():
    assert obstacle_in_path([bag(0.85, 1.0, 0.95)], S) is None


def test_bottles_cups_and_unsure_boxes_are_never_obstacles():
    assert obstacle_in_path([bag(0.3, 0.7, 0.95, label="bottle")], S) is None
    assert obstacle_in_path([bag(0.3, 0.7, 0.95, label="cup")], S) is None
    assert obstacle_in_path([bag(0.3, 0.7, 0.95, score=0.2)], S) is None
    assert is_cup_or_bottle(bag(0, 1, 1, label="cup"))
    assert not is_cup_or_bottle(bag(0, 1, 1))


def test_settings_come_from_the_vision_section():
    s = ObstacleSettings.from_config(BASE)
    assert "backpack" in s.labels and "bottle" not in s.labels
    assert 0 < s.bottom <= 1 and 0 < s.middle <= 1
    assert ObstacleSettings.from_config({}).labels == S.labels      # default in code


def test_obstacle_names_map_to_coco_numbers_and_typos_are_skipped():
    classes = obstacle_classes(["backpack", "suitcase", "bakpack"])
    assert classes == {24: "backpack", 28: "suitcase"}
    assert not set(classes) & set(ITEM_CLASSES)                      # cups/bottles unchanged


# ---------------------------------------------------------------- the fake robot

def test_ultrasonic_does_not_hear_a_bag_but_the_camera_sees_it():
    room = open_room(items=[])
    room.obstacles.append(SoftObstacle(130, 0))
    bot = SimRobot(room, SimClock())
    bot.clock.sleep(0.2)
    cm, _ = bot.distance()
    assert cm > 300                                  # the far wall, not the bag
    seen = bot.camera_items()
    assert [i.label for i in seen] == ["backpack"]
    assert obstacle_in_path(seen, S) is None         # 1 m off: not close yet
    bot.pose.x = 75                                  # ~25 cm from the bag
    assert obstacle_in_path(bot.camera_items(), S) is not None


# ---------------------------------------------------------------- whole runs

def bag_room(x, y):
    room = open_room(items=[])
    room.obstacles.append(SoftObstacle(x, y))
    return room


def clean(room, use_camera: bool):
    """A cleaning run in the simulator (like scripts/sim_coverage.py) with or without the
    camera's obstacle check. Returns (result, fake robot, coverage)."""
    config = copy.deepcopy(BASE)
    es = explore.ExploreSettings.from_config(config)
    cs = coverage.CoverageSettings.from_config(config)
    obstacles = ObstacleSettings.from_config(config)
    clock = SimClock()
    bot = SimRobot(room, clock, SimSettings(cm_per_s_at_full=es.drive_cm_per_s / es.drive_speed,
                                            deg_per_s_at_full=es.turn_deg_per_s / es.turn_speed))

    def see_obstacle():
        return use_camera and obstacle_in_path(bot.camera_items(), obstacles) is not None

    def on_row_step():
        if see_obstacle():
            return "obstacle"
        return "item" if bot.item_ahead() else None

    old = explore.time, coverage.time
    explore.time = coverage.time = clock
    try:
        ex = explore.Explorer(bot, es, say=lambda *_: None, imu=SimIMU(bot))
        cov = coverage.Coverage(ex, cs, say=lambda *_: None, on_row_step=on_row_step,
                                see_obstacle=see_obstacle)
        result = cov.run()
    finally:
        explore.time, coverage.time = old
    return result, bot, cov


# (0, -80): on the way to the first wall, like the floor test. (150, 20): in the rows.
PLACES = [(0, -80), (150, 20)]


@pytest.mark.parametrize("x,y", PLACES)
def test_without_the_camera_check_the_robot_drives_into_the_bag(x, y):
    _, bot, _ = clean(bag_room(x, y), use_camera=False)
    assert bot.bumps > 0


@pytest.mark.parametrize("x,y", PLACES)
def test_with_the_camera_check_it_stops_in_front_and_still_finishes(x, y):
    result, bot, cov = clean(bag_room(x, y), use_camera=True)
    assert bot.bumps == 0
    assert result == "done"
    assert cov.obstacle_stops > 0
    assert cov.items_seen == 0                      # a bag is not an item to sanitize


def test_mission_treats_a_bag_as_a_wall_and_still_sanitizes_the_bottle():
    room = open_room(items=[RoomItem(250, 60)])
    room.obstacles.append(SoftObstacle(150, -40))
    events = []
    result, runner, bot = run_sim(copy.deepcopy(BASE), room=room, say=lambda *_: None,
                                  on_event=lambda k, d: events.append((k, d)))
    assert result == "done"
    assert bot.bumps == 0
    assert runner.items_sanitized == 1
    assert ("obstacle", {"label": "backpack"}) in events
    assert all(k.label == "bottle" for k in runner.known)


def test_the_robots_own_parked_arm_is_not_an_obstacle():
    # 2026-12-12: the AI saw the parked arm as a "chair" at the bottom of the picture.
    from robot.config import load_config
    from robot.vision import Item, ObstacleSettings, obstacle_in_path
    s = ObstacleSettings.from_config(load_config())
    arm = Item("chair", 0.95, (0.34, 0.87, 0.71, 1.0))
    chair = Item("chair", 0.95, (0.34, 0.20, 0.71, 0.90))
    assert obstacle_in_path([arm], s) is None
    assert obstacle_in_path([arm, chair], s) is chair        # a real one behind it still counts
