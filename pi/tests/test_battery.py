"""Tests for the battery % by energy counting. No Pi needed: fake clock, boot and watts."""
import pytest

from robot.battery import BatteryGauge, parse_pmic_watts
from robot.power import PowerMonitor, PowerStatus

PMIC = """\
     3V7_WL_SW_A current(0)=0.10000000A
     3V3_SYS_A current(1)=0.50000000A
   VDD_CORE_A current(7)=2.00000000A
     3V7_WL_SW_V volt(8)=3.70000000V
     3V3_SYS_V volt(9)=3.30000000V
   VDD_CORE_V volt(15)=0.80000000V
     EXT5V_V volt(24)=5.10000000V
"""


def test_parse_adds_volts_times_amps_per_rail():
    # 0.1*3.7 + 0.5*3.3 + 2.0*0.8 = 0.37 + 1.65 + 1.6
    assert parse_pmic_watts(PMIC) == pytest.approx(3.62)


def test_parse_nothing_gives_none():
    assert parse_pmic_watts("") is None
    assert parse_pmic_watts("EXT5V_V volt(24)=5.1V") is None


class Fake:
    def __init__(self):
        self.t = 1000.0
        self.boot = "boot-1"
        self.uptime = 100.0


def make(tmp_path, cap=None):
    f = Fake()
    g = BatteryGauge(tmp_path / "battery.json", capacity_wh=cap, clock=lambda: f.t,
                     boot_id=lambda: f.boot, uptime_s=lambda: f.uptime)
    return f, g


def run_for(f, g, seconds, watts=3.6, step=25, level="ok"):
    for _ in range(int(seconds / step)):
        f.t += step
        r = g.update(watts, level)
    return r


def test_no_full_mark_means_unknown(tmp_path):
    f, g = make(tmp_path, cap=10)
    r = run_for(f, g, 60)
    assert r.percent is None and r.wh_used is None


def test_counts_energy_after_full(tmp_path):
    f, g = make(tmp_path)
    g.mark_full()
    r = run_for(f, g, 3600, watts=3.6)        # 3.6 W for an hour
    assert r.wh_used == pytest.approx(3.6, rel=0.01)
    assert r.percent is None                  # no capacity learned yet


def test_percent_with_capacity_from_config(tmp_path):
    f, g = make(tmp_path, cap=10.0)
    g.mark_full()
    r = run_for(f, g, 3600, watts=4.0)        # 4 Wh of 10
    assert r.percent == pytest.approx(60, abs=1)
    assert r.minutes_left == pytest.approx(90, rel=0.05)   # 6 Wh at 4 W


def test_died_learns_capacity_and_median(tmp_path):
    f, g = make(tmp_path)
    for wh_hours in (2.0, 3.0, 2.5):          # three runs at 4 W
        g.mark_full()
        run_for(f, g, wh_hours * 3600, watts=4.0)
        assert g.mark_died() == pytest.approx(wh_hours * 4, rel=0.01)
    assert g.capacity_wh() == pytest.approx(10.0, rel=0.01)   # middle of 8, 12, 10
    g.mark_full()
    r = run_for(f, g, 3600, watts=4.0)
    assert r.percent == pytest.approx(60, abs=1)
    assert r.runs == 3


def test_tiny_run_is_not_a_measurement(tmp_path):
    f, g = make(tmp_path)
    g.mark_full()
    run_for(f, g, 60)
    assert g.mark_died() is None
    assert g.capacity_wh() is None


def test_restart_after_low_power_counts_as_death(tmp_path):
    f, g = make(tmp_path)
    g.mark_full()
    run_for(f, g, 3600, watts=4.0)
    run_for(f, g, 50, watts=4.0, level="critical")
    f.t += 600                                # off for 10 min
    f.boot = "boot-2"
    r = g.update(4.0, "ok")
    assert r.runs == 1 and r.wh_used is None  # measured, now waiting for "full"
    assert g.capacity_wh() == pytest.approx(4.0, rel=0.02)


def test_restart_while_ok_keeps_counting_this_boot(tmp_path):
    f, g = make(tmp_path)
    g.mark_full()
    run_for(f, g, 600, watts=3.6)
    f.t += 3600                               # off a long time (pack switched off)
    f.boot, f.uptime = "boot-2", 100.0        # this boot started 100 s ago
    r = g.update(3.6, "ok")
    assert r.runs == 0
    assert r.wh_used == pytest.approx(0.6 + 3.6 * 100 / 3600, rel=0.05)


def test_gap_with_nothing_counting_is_estimated(tmp_path):
    f, g = make(tmp_path, cap=10.0)
    g.mark_full()
    run_for(f, g, 600, watts=4.0)
    f.t += 3600                               # same boot, no program running for an hour
    r = g.update(4.0, "ok")
    assert r.wh_used == pytest.approx(4.0 + 0.667, rel=0.05)
    assert "estimated" in r.note


def test_two_programs_never_double_count(tmp_path):
    f, g1 = make(tmp_path)
    g2 = BatteryGauge(tmp_path / "battery.json", clock=lambda: f.t,
                      boot_id=lambda: f.boot, uptime_s=lambda: f.uptime)
    g1.mark_full()
    for _ in range(720):                      # an hour, both updating every 5 s
        f.t += 2.5
        g1.update(4.0)
        f.t += 2.5
        g2.update(4.0)
    assert g1.report().wh_used == pytest.approx(4.0, rel=0.01)


def test_power_monitor_feeds_the_gauge(tmp_path):
    f, g = make(tmp_path, cap=10.0)
    g.mark_full()
    m = PowerMonitor(reader=lambda w, c: PowerStatus(5.1, 0, "ok"), gauge=g, watts_reader=lambda: 4.0)
    for _ in range(720):
        f.t += 5
        m.check()
    assert m.battery.percent == pytest.approx(60, abs=1)
    assert m.battery.as_dict()["battery_pct"] == pytest.approx(60, abs=1)


def test_power_monitor_without_pi_does_not_touch_the_file(tmp_path):
    f, g = make(tmp_path)
    m = PowerMonitor(reader=lambda w, c: PowerStatus(None, None, "unknown"), gauge=g, watts_reader=lambda: None)
    m.check()
    assert not (tmp_path / "battery.json").exists()
