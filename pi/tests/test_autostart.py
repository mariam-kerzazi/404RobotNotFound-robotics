"""Tests for robot/service/autostart.py: the mission starts by itself after a real boot only."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot.service.autostart import AutoStart, AutoStartSettings
from robot.service.server import CommandError


class Clock:
    def __init__(self):
        self.t = 0.0
    def now(self):
        return self.t
    def sleep(self, s):
        self.t += s


class Robot:
    """mission_start() is refused with each reason in `refusals`, then works."""
    def __init__(self, refusals=()):
        self.refusals = list(refusals)
        self.calls = 0
    def mission_start(self):
        self.calls += 1
        if self.refusals:
            raise CommandError(409, self.refusals.pop(0))
        return {"mission": "20261211-150000"}


def auto(robot, uptime, clock, **kw):
    s = AutoStartSettings(enabled=True, **kw)
    return AutoStart(robot, s, uptime=lambda: uptime, sleep=clock.sleep, clock=clock.now)


def test_off_unless_turned_on():
    r = Robot()
    assert AutoStart(r, AutoStartSettings(), uptime=lambda: 10).run() == "off"
    assert r.calls == 0


def test_starts_after_the_delay_on_a_fresh_boot():
    r, c = Robot(), Clock()
    assert auto(r, uptime=20, clock=c, delay_s=60).run() == "started 20261211-150000"
    assert r.calls == 1
    assert 39 <= c.t <= 41          # 60 s after boot, the Pi was already up 20 s


def test_restarting_the_program_later_does_not_start_it_moving():
    r = Robot()
    assert auto(r, uptime=3600, clock=Clock()).run() == "not a fresh boot"
    assert r.calls == 0


def test_unknown_uptime_does_not_start_it():
    r = Robot()
    assert auto(r, uptime=None, clock=Clock()).run() == "not a fresh boot"
    assert r.calls == 0


def test_waits_while_someone_moves_near_it():
    r, c = Robot(["robot is locked (person)"] * 3), Clock()
    assert auto(r, uptime=60, clock=c, retry_s=5).run().startswith("started")
    assert r.calls == 4
    assert c.t >= 15


def test_gives_up_when_blocked_for_too_long():
    r, c = Robot(["no IMU heading: the mission's turns need it"] * 1000), Clock()
    result = auto(r, uptime=60, clock=c, retry_s=5, give_up_s=60).run()
    assert result == "gave up: no IMU heading: the mission's turns need it"
    assert c.t <= 70


def test_shutting_down_cancels_it():
    r, c = Robot(), Clock()
    a = auto(r, uptime=0, clock=c, delay_s=60)
    a.stop()
    assert a.run() == "cancelled"
    assert r.calls == 0


def test_settings_from_config():
    s = AutoStartSettings.from_config({"monitor": {"auto_start": {"enabled": True, "delay_s": "45"}}})
    assert s.enabled is True and s.delay_s == 45.0
    assert AutoStartSettings.from_config({}).enabled is False


class StoppableRobot(Robot):
    """Like Robot, with the stop_requests count RealRobot/FakeRobot keep."""
    def __init__(self, refusals=()):
        super().__init__(refusals)
        self.stop_requests = 0
    def stop(self):
        self.stop_requests += 1


def test_stop_during_the_countdown_cancels_it():
    r, c = StoppableRobot(), Clock()
    real_sleep = c.sleep
    def sleep(s):                       # someone presses STOP 20 s into the 60 s countdown
        real_sleep(s)
        if 20 <= c.t < 20.6:
            r.stop()
    a = AutoStart(r, AutoStartSettings(enabled=True, delay_s=60), uptime=lambda: 0,
                  sleep=sleep, clock=c.now)
    assert a.run() == "cancelled (STOP pressed)"
    assert r.calls == 0


def test_stop_while_it_waits_for_the_pir_lock_cancels_it():
    r, c = StoppableRobot(["robot is locked (person)"] * 100), Clock()
    real_sleep = c.sleep
    def sleep(s):
        real_sleep(s)
        if 80 <= c.t < 80.6:
            r.stop()
    a = AutoStart(r, AutoStartSettings(enabled=True, delay_s=60, retry_s=5), uptime=lambda: 0,
                  sleep=sleep, clock=c.now)
    assert a.run() == "cancelled (STOP pressed)"
    assert r.calls < 10


def test_a_stop_before_it_began_does_not_count():
    r, c = StoppableRobot(), Clock()
    r.stop()                            # pressed before robotd's auto start even looked
    assert auto(r, uptime=0, clock=c).run().startswith("started")


def test_with_the_fake_robot_stop_cancels_it(tmp_path):
    from robot.service.fake import FakeRobot
    robot = FakeRobot("robot1", tmp_path, person_every_s=None, still=True)
    c = Clock()
    real_sleep = c.sleep
    def sleep(s):
        real_sleep(s)
        if 10 <= c.t < 10.6:
            try:
                robot.stop()            # counts the press; the unstarted fake then says "not connected"
            except CommandError:
                pass
    a = AutoStart(robot, AutoStartSettings(enabled=True, delay_s=60), uptime=lambda: 0,
                  sleep=sleep, clock=c.now)
    assert a.run() == "cancelled (STOP pressed)"


def test_only_once_per_boot(tmp_path):
    marker = tmp_path / "auto_start_boot.txt"
    first = Robot()
    a = AutoStart(first, AutoStartSettings(enabled=True, delay_s=0), uptime=lambda: 30,
                  sleep=Clock().sleep, clock=Clock().now, marker=marker, boot_id=lambda: "boot-A")
    assert a.run().startswith("started")
    again = Robot()                     # robotd restarted (crash, deploy) in the same boot
    b = AutoStart(again, AutoStartSettings(enabled=True, delay_s=0), uptime=lambda: 90,
                  sleep=Clock().sleep, clock=Clock().now, marker=marker, boot_id=lambda: "boot-A")
    assert b.run() == "already ran this boot"
    assert again.calls == 0
    nxt = Robot()                       # the next power-on is a new boot
    n = AutoStart(nxt, AutoStartSettings(enabled=True, delay_s=0), uptime=lambda: 30,
                  sleep=Clock().sleep, clock=Clock().now, marker=marker, boot_id=lambda: "boot-B")
    assert n.run().startswith("started")
