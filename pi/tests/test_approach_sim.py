"""The approach on the simulated robot: does it end lined up with the bottle?

One bottle is put somewhere in front of the robot, and only the approach runs (camera:
SimRobot.camera_items, turns: the IMU explorer, time: SimClock). Then the bottle is measured
from the robot's TRUE position, which the code under test never sees:
  - miss: how far the bottle's middle is beside the robot's centre line (the arm needs it
    in front of the middle; floor run 2026-12-10 ended 3-4 cm to one side)
  - gap: from the robot's front to the bottle (target_cm in config.yaml, 7 cm)
"""
import math

import pytest

from robot import approach, explore
from robot.approach import Approach, ApproachSettings
from robot.config import load_config
from robot.explore import Explorer, ExploreSettings
from sim import world
from sim.robot import SimClock, SimIMU, SimRobot, SimSettings

MAX_MISS_CM = 3.0
GAP_TOLERANCE_CM = 3.0     # the sim's ultrasonic reads 10x a second and the robot coasts: ~2 cm late


def run_approach(x, y, **sim_changes):
    """Bottle at (x, y) (robot's middle at 0, 0, facing +x; y = left). Returns
    (result, miss cm left+, gap cm, bumps, what it said)."""
    config = load_config()
    a = config.setdefault("approach", {})
    a.update(camera_right_cm=0.0, camera_yaw_deg=0.0)    # the fake camera looks straight ahead
    es = ExploreSettings.from_config(config)
    s = ApproachSettings.from_config(config)
    sim = SimSettings(cm_per_s_at_full=es.drive_cm_per_s / es.drive_speed,
                      deg_per_s_at_full=es.turn_deg_per_s / es.turn_speed, **sim_changes)
    clock = SimClock()
    bottle = world.Item(x, y)
    bot = SimRobot(world.open_room(items=[bottle]), clock, sim)
    said = []
    old = approach.time, explore.time
    approach.time = explore.time = clock                 # run on simulated time
    try:
        ex = Explorer(bot, es, say=lambda *_: None, imu=SimIMU(bot))

        def look():
            items = bot.camera_items(half_fov_deg=s.half_fov_deg, width_k=s.width_k, width_c=s.width_c)
            return items[0] if items else None

        result = Approach(ex, look, s, say=said.append).run()
    finally:
        approach.time, explore.time = old
    p = bot.pose
    h = math.radians(p.heading)
    dx, dy = bottle.x - p.x, bottle.y - p.y
    ahead = dx * math.cos(h) + dy * math.sin(h)
    miss = -dx * math.sin(h) + dy * math.cos(h)
    gap = ahead - sim.length_cm / 2 - bottle.radius
    return result, miss, gap, bot.bumps, said


# (x, y): straight ahead, a little and a lot to either side, near and far
STARTS = [(80, 0), (80, 10), (80, -10), (60, 15), (60, -15), (100, 30), (120, 25),
          (120, -25), (150, -40), (130, 3), (45, 5), (45, -8)]

IMPERFECT = dict(turn_scale=0.9, drift_deg_per_m=2, sonar_noise_cm=1)


def check(x, y, **sim_changes):
    result, miss, gap, bumps, said = run_approach(x, y, **sim_changes)
    story = "\n".join(said)
    target = float(load_config().get("approach", {}).get("target_cm", 7))
    assert result == "arrived", story
    assert abs(miss) <= MAX_MISS_CM, f"{miss:+.1f} cm to the side\n{story}"
    assert abs(gap - target) <= GAP_TOLERANCE_CM, f"gap {gap:.1f} cm\n{story}"
    assert bumps == 0, story


@pytest.mark.parametrize("x, y", STARTS)
def test_ends_lined_up_with_the_bottle(x, y):
    check(x, y)


@pytest.mark.parametrize("x, y", STARTS)
def test_ends_lined_up_on_an_imperfect_robot(x, y):
    # Turns 10 % short, pulls 2 deg per metre to the left, ultrasonic +-1 cm.
    check(x, y, **IMPERFECT)


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_imperfect_robot_other_noise(seed):
    for x, y in [(80, 10), (120, -25), (60, 15)]:
        check(x, y, seed=seed, **IMPERFECT)

