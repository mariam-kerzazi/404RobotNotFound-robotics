"""Tests for the 2D simulator (pi/sim): the room geometry, the fake robot, and a real explorer run."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from sim.robot import SimClock, SimIMU, SimRobot, SimSettings
from sim.world import Item, Room, home_corridor


def box_room(size=200):
    room = Room()
    room.add_box(-size, -size, size, size)
    return room


def test_ray_hits_the_wall_ahead():
    room = box_room(100)
    assert room.ray(0, 0, 0) == pytest.approx(100)
    assert room.ray(0, 0, 90) == pytest.approx(100)
    assert room.ray(50, 0, 180) == pytest.approx(150)


def test_ray_hits_an_item_before_the_wall():
    room = box_room(100)
    room.items.append(Item(50, 0, radius=5))
    assert room.ray(0, 0, 0) == pytest.approx(45)
    assert room.ray(0, 0, 0, hit_items=False) == pytest.approx(100)


def test_driving_forward_moves_the_robot_by_the_set_speed():
    clock = SimClock()
    bot = SimRobot(box_room(), clock, SimSettings(cm_per_s_at_full=20, coast_s=0))
    bot.move_for(0.5, 0, 0, 2.0)          # half speed = 10 cm/s, for 2 s
    clock.sleep(0.5)                     # STOP sent: nothing more happens
    assert bot.pose.x == pytest.approx(20, abs=0.5)
    assert bot.pose.y == pytest.approx(0, abs=0.01)


def test_move_without_repeat_stops_after_the_lease():
    clock = SimClock()
    bot = SimRobot(box_room(), clock, SimSettings(cm_per_s_at_full=20, lease_s=0.3))
    bot.move(1, 0, 0)
    clock.sleep(2.0)                     # like the ESP32 watchdog: only 0.3 s of driving
    assert bot.pose.x == pytest.approx(6, abs=0.5)


def test_turning_left_is_counter_clockwise_and_the_imu_sees_it():
    clock = SimClock()
    bot = SimRobot(box_room(), clock, SimSettings(deg_per_s_at_full=100, coast_s=0))
    imu = SimIMU(bot)
    bot.move_for(0, 0, 0.5, 1.0)
    assert imu.yaw() == pytest.approx(50, abs=1)


def test_robot_cannot_drive_through_a_wall_and_counts_the_bump():
    clock = SimClock()
    room = box_room(50)
    bot = SimRobot(room, clock, SimSettings(cm_per_s_at_full=30))
    bot.move_for(1, 0, 0, 5.0)
    assert bot.pose.x < 50 - 15 + 0.01    # its front (15 cm ahead of the centre) stays inside
    assert bot.bumps == 1


def test_ultrasonic_reads_from_the_front_of_the_robot():
    clock = SimClock()
    bot = SimRobot(box_room(100), clock)
    clock.sleep(0.15)
    cm, age = bot.distance()
    assert cm == pytest.approx(85, abs=1)    # wall 100 cm from the centre, sensor 15 cm ahead
    assert age < 0.2


def test_no_echo_reads_minus_one():
    clock = SimClock()
    bot = SimRobot(box_room(1000), clock)
    clock.sleep(0.15)
    assert bot.distance()[0] == -1


def test_real_explorer_runs_in_the_home_corridor_without_bumping():
    from scripts.sim_explore import run
    from robot.config import load_config
    result, bot, ex = run("corridor", rounds=3, config=load_config(), say=lambda *_: None)
    assert result == "done"
    assert bot.bumps == 0
    assert bot.pose.x > 80                     # it went down the corridor
    assert abs(bot.pose.x - ex.pose.x) < 10    # and knows roughly where it is (IMU turns)
