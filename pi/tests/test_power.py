"""Tests for the power warning logic. No Pi needed."""
from robot.power import (PowerMonitor, PowerStatus, classify, parse_throttled, parse_volts)


def test_parse_real_vcgencmd_output():
    assert parse_throttled("throttled=0x50005\n") == 0x50005
    assert parse_throttled("throttled=0x0") == 0
    assert parse_volts("     EXT5V_V volt(24)=4.86688000V\n") == 4.86688
    assert parse_throttled("") is None and parse_volts("") is None


def test_describe_rounds_down():
    assert classify(4.898, 0x0).describe() == "4.89 V LOW (below 4.90 V)"


def test_levels():
    assert classify(5.20, 0x0).level == "ok"
    assert classify(4.86, 0x0).level == "low"                     # laptop USB
    assert classify(5.10, 0x50000).level == "low"                 # dipped earlier since boot
    assert classify(4.66, 0x50005).level == "critical"            # flat GoPiGo3 pack
    assert classify(4.70, 0x0).level == "critical"                # below critical_volts
    assert classify(None, None).level == "unknown"                # laptop, no vcgencmd


def test_monitor_reports_only_changes_and_writes_csv(tmp_path):
    readings = iter([classify(5.2, 0), classify(5.2, 0), classify(4.66, 0x50005), classify(5.2, 0x50000)])
    changes = []
    csv_file = tmp_path / "power.csv"
    m = PowerMonitor(csv_path=csv_file, log_every_s=0, on_change=changes.append,
                     reader=lambda w, c: next(readings))
    for _ in range(4):
        m.check()
    assert [s.level for s in changes] == ["ok", "critical", "low"]
    lines = csv_file.read_text().splitlines()
    assert lines[0] == "time,volts,throttled,level"
    assert len(lines) == 5 and lines[3].endswith(",4.660,0x50005,critical")


def test_unknown_is_quiet(tmp_path):
    changes = []
    m = PowerMonitor(csv_path=tmp_path / "p.csv", on_change=changes.append,
                     reader=lambda w, c: PowerStatus(None, None, "unknown"))
    m.check()
    assert changes == [] and not (tmp_path / "p.csv").exists()
