"""Tests for robot/sanitize.py (the path around the bottle with the arm LED on), on the fake robot."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import robot.sanitize as sanitize
from robot.arm_control import Arm
from robot.arm_poses import load_poses
from robot.config import load_config
from robot.sanitize import BASE, SHOULDER, TRACE, UPPER, WRIST, SanitizeSettings, Sanitizer, joint_steps
from sim import world
from sim.robot import SimClock, SimRobot

# The poses taught on 2026-12-10 (pi/arm_poses.yaml), fixed here so the tests don't change
# when someone re-teaches them.
POSES = {
    "rest": [90, 90, 90, 90, 90],
    "park": [170, 50, 20, 90, 90],
    "top_centre": [90, 100, 90, 90, 90],
    "high_left": [110, 100, 90, 90, 90],
    "low_left": [120, 100, 30, 90, 90],
    "high_right": [70, 100, 90, 90, 90],
    "low_right": [60, 100, 30, 90, 90],
}


# The low poses as the run really visits them: claw rolled out by wrist_roll_deg (30).
LOW_LEFT_ROLLED = [120, 100, 30, 60, 90]
LOW_RIGHT_ROLLED = [60, 100, 30, 120, 90]
# Coming up: straight up from the low pose, shoulder 10 further back than the high pose (100).
LIFT_LEFT, LIFT_LEFT_C = [120, 90, 90, 60, 90], [120, 90, 90, 90, 90]
LIFT_RIGHT, LIFT_RIGHT_C = [60, 90, 90, 120, 90], [60, 90, 90, 90, 90]
VISITED = {**POSES, "low_left": LOW_LEFT_ROLLED, "low_right": LOW_RIGHT_ROLLED,
           "lift_left": LIFT_LEFT, "lift_left_c": LIFT_LEFT_C,
           "lift_right": LIFT_RIGHT, "lift_right_c": LIFT_RIGHT_C,
           # as high as top_centre, shoulder straight up: where the turns are done
           "back_centre": [90, 90, 90, 90, 90],
           "back_high_left": [110, 90, 90, 90, 90], "back_low_left": [120, 90, 90, 90, 90],
           "back_high_right": [70, 90, 90, 90, 90], "back_low_right": [60, 90, 90, 90, 90]}


def make(poses=None, settings=None, should_stop=None, lock_at_s=None):
    clock = SimClock()
    bot = SimRobot(world.open_room(), clock)
    bot.arm = list((poses or POSES)["park"])
    bot.light(255)                       # cleaning: light bar on
    if lock_at_s is not None:
        clock.on_tick(lambda dt: setattr(bot, "locked_reason", "person") if clock.t >= lock_at_s else None)
    arm = Arm(bot)
    s = settings or SanitizeSettings(dwell_s=0.5)
    sanitizer = Sanitizer(arm, bot, s, poses=dict(poses or POSES), say=lambda *_: None,
                          should_stop=should_stop)
    return sanitizer, bot, clock


@pytest.fixture
def sim_time(monkeypatch):
    def use(clock):
        monkeypatch.setattr(sanitize, "time", clock)
    return use


def run(sim_time, **kw):
    sanitizer, bot, clock = make(**kw)
    sim_time(clock)
    return sanitizer.run(), bot


# ---------------------------------------------------------------- the move order

def test_going_up_and_sideways_lifts_first_then_turns():
    # low_left -> high_left: forearm up first, then the base
    assert joint_steps(POSES["low_left"], POSES["high_left"]) == [[(UPPER, 90)], [(BASE, 110)]]


def test_going_down_and_sideways_turns_first_then_lowers():
    # high_right -> low_right: base first, then the forearm down
    assert joint_steps(POSES["high_right"], POSES["low_right"]) == [[(BASE, 60)], [(UPPER, 30)]]


def test_into_park_shoulder_back_before_forearm_down():
    assert joint_steps([170, 90, 90, 90, 90], POSES["park"]) == [[(SHOULDER, 50)], [(UPPER, 20)]]


def test_nothing_to_do_when_already_there():
    assert joint_steps(POSES["park"], POSES["park"]) == []


def test_claw_rolls_out_after_the_forearm_is_down():
    steps = joint_steps(POSES["high_right"], LOW_RIGHT_ROLLED)
    assert steps == [[(BASE, 60)], [(UPPER, 30)], [(WRIST, 120)]]


def test_claw_rolls_back_only_after_lifting():
    # 2026-12-10: rolling back while coming up swung the jaws into the bottle
    steps = joint_steps(LOW_LEFT_ROLLED, POSES["high_left"])
    assert steps == [[(UPPER, 90)], [(BASE, 110)], [(WRIST, 90)]]


def test_coming_up_goes_higher_then_centres_then_turns(sim_time):
    _, bot = run(sim_time)
    seen = visited(bot)
    for low, lift, lift_c in ((LOW_LEFT_ROLLED, LIFT_LEFT, LIFT_LEFT_C),
                              (LOW_RIGHT_ROLLED, LIFT_RIGHT, LIFT_RIGHT_C)):
        i = seen.index(low)
        assert seen[i + 1] == [low[0], low[1], 90, low[3], 90]     # forearm up, still rolled
        assert seen[i + 2] == lift                                  # shoulder back: higher
        assert seen[i + 3] == lift_c                                # then centre the claw
        assert seen[i + 4] == [90, 90, 90, 90, 90]                  # then turn to the middle
        assert seen[i + 5] == POSES["top_centre"]                   # then out over the cap


def test_turns_to_and_from_the_middle_with_the_shoulder_straight_up(sim_time):
    # 2026-12-12: turning from the left side to the middle with the claw out over the bottle
    # knocked it over. So turn with the shoulder at 90: not reaching out, and (user, 2026-12-13) not leaning back either.
    _, bot = run(sim_time)
    seen = visited(bot)
    turns = [(a, b) for a, b in zip(seen, seen[1:]) if a[BASE] != b[BASE] and 90 in (a[BASE], b[BASE])]
    assert len(turns) >= 5
    assert all(a[SHOULDER] == 90 and b[SHOULDER] == 90 for a, b in turns)


def test_wrist_alone_when_the_forearm_does_not_move():
    assert joint_steps([90, 100, 90, 60, 90], POSES["top_centre"]) == [[(WRIST, 90)]]


# ---------------------------------------------------------------- a whole run

def visited(bot):
    return [list(a) for _, a, _, _ in bot.arm_log]


def test_full_run_follows_the_users_order_and_ends_in_park(sim_time):
    result, bot = run(sim_time)
    assert result == "done"
    seen = visited(bot)
    # every pose of the path, in order (each found after the previous one)
    i = 0
    for name in TRACE:
        i = seen.index(VISITED[name], i)
    assert seen[-1] == POSES["park"]


def test_starts_and_ends_centred_over_the_cap(sim_time):
    _, bot = run(sim_time)
    lit = [list(a) for _, a, led, _ in bot.arm_log if led > 0]
    seen = visited(bot)
    first_lit = next(i for i, (_, _, led, _) in enumerate(bot.arm_log) if led > 0)
    assert seen[first_lit - 1] == POSES["top_centre"]     # LED came on at top_centre
    assert lit[-1] == POSES["top_centre"]                 # ...and went off there


def test_left_side_then_right_side(sim_time):
    _, bot = run(sim_time)
    seen = visited(bot)
    assert seen.index(LOW_LEFT_ROLLED) < seen.index(LOW_RIGHT_ROLLED)


def test_one_joint_at_a_time(sim_time):
    _, bot = run(sim_time)
    before = POSES["park"]
    for after in visited(bot):
        changed = {j for j, (a, b) in enumerate(zip(before, after)) if a != b}
        assert len(changed) == 1, f"{before} -> {after}"
        before = after


def test_base_only_turns_with_the_forearm_up(sim_time):
    _, bot = run(sim_time)
    before = POSES["park"]
    for after in visited(bot):
        if after[BASE] != before[BASE]:
            assert after[UPPER] >= 90, f"base turned with the forearm down: {after}"
        before = after


def test_arm_led_off_outside_the_cleaning(sim_time):
    _, bot = run(sim_time)
    lit = [list(a) for _, a, led, _ in bot.arm_log if led > 0]
    assert LOW_LEFT_ROLLED in lit and LOW_RIGHT_ROLLED in lit
    assert POSES["park"] not in lit
    assert bot.arm_light_level == 0


def test_light_bar_off_while_sanitizing_and_back_on_after(sim_time):
    _, bot = run(sim_time)
    assert all(bar == 0 for _, _, _, bar in bot.arm_log)
    assert bot.light_level == 255


def test_light_bar_stays_off_when_asked(sim_time):
    _, bot = run(sim_time, settings=SanitizeSettings(dwell_s=0, light_bar_after=0))
    assert bot.light_level == 0


def test_two_passes_clean_each_side_twice(sim_time):
    result, bot = run(sim_time, settings=SanitizeSettings(dwell_s=0, passes=2))
    assert result == "done"
    seen = visited(bot)
    assert seen.count(LOW_LEFT_ROLLED) == 2 and seen.count(LOW_RIGHT_ROLLED) == 2


# ---------------------------------------------------------------- stopping

def test_person_lock_stops_the_arm_and_leaves_the_lights_off(sim_time):
    result, bot = run(sim_time, lock_at_s=10.0)
    assert result == "person"
    assert all(t < 10.0 + 3 for t, _, _, _ in bot.arm_log)   # no new moves after the lock
    assert bot.arm_light_level == 0
    assert bot.light_level == 0                       # never turned back on


def test_stop_flag_stops_between_moves(sim_time):
    calls = {"n": 0}

    def stop_after_three():
        calls["n"] += 1
        return calls["n"] > 3
    result, bot = run(sim_time, should_stop=stop_after_three)
    assert result == "stopped"
    assert len(bot.arm_log) == 3
    assert bot.arm_light_level == 0


def test_missing_pose_moves_nothing(sim_time):
    poses = dict(POSES)
    del poses["top_centre"]
    result, bot = run(sim_time, poses=poses)
    assert result == "no_pose"
    assert bot.arm_log == []
    assert bot.light_level == 255                     # untouched


def test_a_pose_that_opens_the_claw_is_refused(sim_time):
    poses = dict(POSES)
    poses["top_centre"] = [90, 100, 90, 90, 140]
    result, bot = run(sim_time, poses=poses)
    assert result == "no_pose"
    assert bot.arm_log == []


def test_settings_come_from_the_sanitize_section():
    s = SanitizeSettings.from_config({"sanitize": {"dwell_s": "2", "passes": 2},
                                      "lights": {"on_level": 120}})
    assert s.dwell_s == 2.0 and s.passes == 2
    assert s.light_bar_after == 120


def test_retract_goes_up_before_the_slow_swing_home(sim_time):
    # 2026-12-10: the swing back over the bottle with the shoulder upright brushed it.
    _, bot = run(sim_time)
    log = bot.arm_log
    before = POSES["park"]
    for i, (t, after, _, _) in enumerate(log):
        if i > 2 and before[BASE] == 90 and after[BASE] == POSES["park"][BASE]:
            assert before == [90, sanitize.TRAVEL_SHOULDER, sanitize.TRAVEL_UPPER, 90, 90]   # up and in first
            assert log[i + 1][0] - t >= 80 / 20.0 - 0.01      # 80 degrees at 20 deg/s
            break
        before = list(after)
    else:
        pytest.fail("no swing from the centre back to the park side")


def test_claw_is_centred_for_the_swings(sim_time):
    _, bot = run(sim_time)
    before = POSES["park"]
    for after in visited(bot):
        if abs(after[BASE] - before[BASE]) > 30:          # the big swings
            assert after[WRIST] == 90
        before = after


def test_no_roll_when_set_to_zero(sim_time):
    _, bot = run(sim_time, settings=SanitizeSettings(dwell_s=0, wrist_roll_deg=0))
    assert all(a[WRIST] == 90 for a in visited(bot))


def test_forearm_goes_down_and_up_slowly(sim_time):
    # user, 2026-12-13: the quick 85 degree drop at the sides strained the servo
    _, bot = run(sim_time)
    log = bot.arm_log
    for (t, before, _, _), (t2, after, _, _), (t3, _, _, _) in zip(log, log[1:], log[2:]):
        if before[UPPER] != after[UPPER]:
            assert t3 - t2 >= abs(after[UPPER] - before[UPPER]) / 20.0 - 0.01


def test_the_real_poses_give_a_light_u(sim_time):
    # The U's base angles, with the limits that worked on the robot on 2026-12-13 (claw off): shoulder
    # straight up, forearm never above 90, one joint at a time.
    # Changing arm_poses.yaml or the sanitize settings on purpose? Test it on the robot, then update this.
    _, bot = run(sim_time, poses=load_poses(), settings=SanitizeSettings.from_config(load_config()))
    assert visited(bot) == [
        [170, 70, 90, 90, 90], [170, 90, 90, 90, 90], [90, 90, 90, 90, 90],
        [110, 90, 90, 90, 90], [120, 90, 90, 90, 90], [120, 90, 30, 90, 90], [120, 90, 30, 25, 90],
        [120, 90, 90, 25, 90], [120, 90, 90, 90, 90], [90, 90, 90, 90, 90],
        [70, 90, 90, 90, 90], [60, 90, 90, 90, 90], [60, 90, 30, 90, 90], [60, 90, 30, 155, 90],
        [60, 90, 90, 155, 90], [60, 90, 90, 90, 90], [90, 90, 90, 90, 90],
        [170, 90, 90, 90, 90], [170, 70, 90, 90, 90], [170, 70, 20, 90, 90]]
