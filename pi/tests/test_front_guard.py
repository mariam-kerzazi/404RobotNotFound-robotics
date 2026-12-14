"""The front camera's person stop (robot/front_guard.py). No hardware."""
import copy
import time

import pytest

from robot.config import load_config
from robot.explore import Stop
from robot.front_guard import FrontGuard, GuardedLink, PersonStopSettings
from scripts.mission import run_sim
from tests.test_service import CommandError, ScriptedRunner, make_mission_robot, wait_for

CLOSE = (0.3, 0.0, 0.6, 0.7)      # feet low in the picture
FAR = (0.4, 0.0, 0.5, 0.2)        # feet near the top: across the room
ARM = (0.4, 0.87, 0.7, 1.0)       # the robot's own parked arm


class Clock:
    t = 100.0

    def __call__(self):
        return self.t


def make_guard(**settings):
    clock, stops = Clock(), []
    s = PersonStopSettings(enabled=True, arm_top=0.82, **settings)
    guard = FrontGuard(s, on_stop=stops.append, clock=clock)
    guard.see([])
    return guard, clock, stops


def test_config_turns_it_on():
    s = PersonStopSettings.from_config(load_config())
    assert s.enabled and s.clear_s == 30 and s.arm_top == 0.82
    assert PersonStopSettings.from_config({}).enabled is False


def test_a_close_person_stops_everything_once():
    guard, _, stops = make_guard()
    guard.see([CLOSE])
    assert guard.reason() == ""            # one picture could be a mistake
    guard.see([FAR, CLOSE])
    assert guard.reason() == "person"
    guard.see([CLOSE])
    assert stops == ["person"]


@pytest.mark.parametrize("box", [FAR, ARM])
def test_far_people_and_its_own_arm_do_not_stop_it(box):
    guard, _, stops = make_guard()
    for _ in range(5):
        guard.see([box])
    assert guard.reason() == "" and stops == []


def test_goes_on_only_after_30_s_with_nobody_close():
    guard, clock, stops = make_guard()
    guard.see([CLOSE]), guard.see([CLOSE])
    for _ in range(29):
        clock.t += 1
        guard.see([])
    assert guard.reason() == "person"
    guard.see([CLOSE])                     # back again: the 30 s start over
    for _ in range(29):
        clock.t += 1
        guard.see([])
    assert guard.reason() == "person"
    clock.t += 1
    guard.see([])
    assert guard.reason() == "" and stops == ["person"]


def test_no_new_pictures_stops_it_too():
    guard, clock, stops = make_guard()
    clock.t += 2.1
    assert guard.reason() == "camera" and stops == ["camera"]
    guard.see([])
    assert guard.reason() == ""


def test_link_drives_and_lights_nothing_while_blocked():
    class Link:
        def __init__(self):
            self.sent = []

        def __getattr__(self, name):
            return lambda *a: self.sent.append((name, *a))

        def is_locked(self):
            return False

    guard, _, _ = make_guard()
    base = Link()
    link = GuardedLink(base, guard)
    link.move(0.5, 0, 0), link.light(255)
    assert base.sent == [("move", 0.5, 0, 0), ("light", 255)] and not link.is_locked()
    guard.see([CLOSE]), guard.see([CLOSE])
    base.sent.clear()
    link.move(0.5, 0, 0), link.light(255), link.arm_light(255)
    assert base.sent == [("stop",), ("light", 0), ("arm_light", 0)]
    assert link.is_locked() and link.lock_reason() == "person"


def test_a_refused_arm_move_is_still_noticed():
    class Link:
        last_error = "old"
    guard, _, _ = make_guard()
    link = GuardedLink(Link(), guard)
    link.last_error = None
    link._link.last_error = "locked person"        # the ESP32's answer, set by the reader thread
    assert link.last_error == "locked person"


# ---------------------------------------------------------------- a whole mission in the simulator

def sim_mission(boxes_at):
    """boxes_at(seconds since the start, bot) -> the people in the picture then."""
    events, log = [], []

    def before(bot, runner):
        def off(reason):                   # what robotd's _front_stop does
            bot.stop(), bot.light(0), bot.arm_light(0)
        guard = FrontGuard(PersonStopSettings(enabled=True), on_stop=off, clock=bot.clock.monotonic)
        runner.ex.link = runner.link = runner.arm.link = GuardedLink(bot, guard)   # as robotd does
        start, last = bot.clock.monotonic(), [None]

        def tick(dt):
            now = bot.clock.monotonic()
            if last[0] is None or now - last[0] >= 0.07:       # about 15 pictures a second
                last[0] = now
                guard.see(boxes_at(now - start, bot))
                log.append((now - start, guard._person, bot.light_level, bot.arm_light_level,
                            bot.pose))
        guard.see([])                      # a mission only starts with a working camera
        bot.clock.on_tick(tick)
    result, runner, bot = run_sim(copy.deepcopy(load_config()), say=lambda *_: None,
                                  on_event=lambda k, d: events.append((k, d)), before_run=before)
    return result, runner, bot, events, log


def test_mission_pauses_for_someone_in_front_then_finishes():
    result, runner, bot, events, log = sim_mission(lambda t, bot: [CLOSE] if 30 < t < 40 else [])
    kinds = [k for k, _ in events]
    assert ("paused", "person") in events and "resumed" in kinds
    assert result == "done" and runner.items_sanitized == 2 and bot.bumps == 0
    blocked = [x for x in log if x[1]]
    assert 39 < blocked[-1][0] - blocked[0][0] < 41.5            # 10 s there + 30 s clear
    assert all(strip == 0 and led == 0 for _, _, strip, led, _ in blocked)
    still = [x[4] for x in blocked if x[0] - blocked[0][0] > 1]
    assert all(p == still[0] for p in still)                     # the wheels really stand still


def test_someone_in_front_during_sanitize_ends_it_with_the_light_off():
    seen = []

    def boxes(t, bot):
        if bot.arm_light_level > 0:
            seen.append(t)
        return [CLOSE] if seen else []
    result, runner, bot, events, _ = sim_mission(boxes)
    assert seen and result == "person" and runner.items_sanitized == 0
    assert bot.arm_light_level == 0 and bot.light_level == 0


# ---------------------------------------------------------------- the robot program (fake ESP32)

class DrivingRunner(ScriptedRunner):
    """Light on and wheels turning until something stops it."""
    def run(self):
        self.ex.link.light(200)
        ScriptedRunner.started.set()
        try:
            while not self.should_stop():
                self.ex._check()
                self.ex.link.move(0.5, 0, 0)
                time.sleep(0.02)
        except Stop:
            return "person"
        return "stopped"


def vision(robot, *boxes):
    robot._on_vision({"people": [{"box": list(b)} for b in boxes]})


def test_robot_program_stops_for_someone_in_front():
    robot, esp = make_mission_robot()
    robot._runner_class = DrivingRunner
    robot.guard.s = PersonStopSettings(enabled=True, clear_s=0.3, stale_s=60)
    try:
        vision(robot)
        robot.mission_start()
        assert ScriptedRunner.started.wait(3)
        assert wait_for(lambda: esp.light_level == 200 and esp.sent("MOVE"))
        vision(robot, CLOSE), vision(robot, CLOSE)
        assert esp.sent("ARMSTOP") and esp.sent("STOP")          # sent at once, not at the next step
        assert wait_for(lambda: esp.light_level == 0)
        assert wait_for(lambda: robot.hub.snapshot()["mission"]["state"] == "ended")
        moves = len(esp.sent("MOVE"))
        with pytest.raises(CommandError) as e:                   # no new start while they're there
            vision(robot, CLOSE)
            robot.mission_start()
        assert "person" in e.value.message and len(esp.sent("MOVE")) == moves
        assert not robot.arm.link.is_locked()                    # the PIR lock itself wasn't touched
        vision(robot, CLOSE), vision(robot, CLOSE)
        assert wait_for(lambda: any(x["kind"] == "person_seen" and x["detail"] == "front camera"
                                    for x in robot.history.events()))
    finally:
        robot.close()


def test_arm_does_not_start_moving_while_blocked():
    from robot.service.real_mission import TrackedArm
    robot, esp = make_mission_robot()
    robot.guard.s = PersonStopSettings(enabled=True, stale_s=60)
    try:
        vision(robot, CLOSE), vision(robot, CLOSE)
        arm = TrackedArm(robot.arm, GuardedLink(robot.link, robot.guard), robot.arm.poses)
        assert arm.go([90, 90, 90, 90, 90]) is False
        assert not esp.sent("ARM ")
    finally:
        robot.close()
