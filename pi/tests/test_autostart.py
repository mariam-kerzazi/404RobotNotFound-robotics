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
