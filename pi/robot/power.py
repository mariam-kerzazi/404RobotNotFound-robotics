"""Watch the Pi's own power supply and warn before it gets too low.

The Pi 5 measures its 5 V input (EXT5V) and keeps "under-voltage" flags
(`vcgencmd get_throttled`). Too little voltage makes the Pi slow itself down,
and if it drops further the Pi shuts off, which can damage the SD card.

    monitor = PowerMonitor.from_config(config, on_change=print)
    monitor.start()                  # checks every few seconds in the background
    monitor.status().level           # "ok", "low" or "critical"

Levels:
- ok        no under-voltage right now and the voltage is above warn_volts
- low       below warn_volts, or the Pi has flagged under-voltage since it booted
            (battery getting weak, or running from laptop USB)
- critical  under-voltage RIGHT NOW, or below critical_volts: stop moving, lights
            off, and shut down soon

It also writes a line to logs/power.csv every minute, so a full battery run
tells you how long the battery really lasts.

vcgencmd only exists on the Pi; on a laptop the monitor reports "unknown".
"""
import csv
import logging
import math
import re
import subprocess
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Callable, Optional

log = logging.getLogger(__name__)

# get_throttled bits (Raspberry Pi documentation)
UNDERVOLT_NOW = 0x1
THROTTLED_NOW = 0x4
UNDERVOLT_SINCE_BOOT = 0x10000
THROTTLED_SINCE_BOOT = 0x40000

# Every get_throttled bit as a word, for the monitor page (it never decodes bits itself).
THROTTLED_WORDS = (
    (0x1, "undervoltage_now"),
    (0x2, "freq_capped_now"),
    (0x4, "throttled_now"),
    (0x8, "soft_temp_limit_now"),
    (0x10000, "undervoltage_since_boot"),
    (0x20000, "freq_capped_since_boot"),
    (0x40000, "throttled_since_boot"),
    (0x80000, "soft_temp_limit_since_boot"),
)


def throttled_words(flags: Optional[int]) -> Optional[list]:
    """0x50005 -> ["undervoltage_now", "throttled_now", ...]; None if unknown."""
    if flags is None:
        return None
    return [word for bit, word in THROTTLED_WORDS if flags & bit]


@dataclass(frozen=True)
class PowerStatus:
    volts: Optional[float]        # EXT5V input, None if it can't be read
    flags: Optional[int]          # get_throttled value, None if it can't be read
    level: str                    # "ok", "low", "critical" or "unknown"
    reason: str = ""

    @property
    def undervolt_now(self) -> bool:
        return bool(self.flags is not None and self.flags & UNDERVOLT_NOW)

    def describe(self) -> str:
        # Round DOWN so 4.898 shows as 4.89, never "4.90 V (below 4.90 V)".
        v = f"{math.floor(self.volts * 100) / 100:.2f} V" if self.volts is not None else "? V"
        return f"{v} {self.level.upper()}" + (f" ({self.reason})" if self.reason else "")


def parse_throttled(text: str) -> Optional[int]:
    """'throttled=0x50005' -> 0x50005"""
    m = re.search(r"throttled=(0x[0-9a-fA-F]+)", text)
    return int(m.group(1), 16) if m else None


def parse_volts(text: str) -> Optional[float]:
    """'EXT5V_V volt(24)=4.86688000V' -> 4.86688"""
    m = re.search(r"=\s*([0-9.]+)\s*V", text)
    return float(m.group(1)) if m else None


def classify(volts: Optional[float], flags: Optional[int],
             warn_volts: float = 4.90, critical_volts: float = 4.75) -> PowerStatus:
    if volts is None and flags is None:
        return PowerStatus(None, None, "unknown", "can't read the Pi's power sensors (not on a Pi?)")
    if flags is not None and flags & UNDERVOLT_NOW:
        return PowerStatus(volts, flags, "critical", "under-voltage right now")
    if volts is not None and volts < critical_volts:
        return PowerStatus(volts, flags, "critical", f"below {critical_volts:.2f} V")
    if volts is not None and volts < warn_volts:
        return PowerStatus(volts, flags, "low", f"below {warn_volts:.2f} V")
    if flags is not None and flags & UNDERVOLT_SINCE_BOOT:
        return PowerStatus(volts, flags, "low", "under-voltage happened since boot")
    return PowerStatus(volts, flags, "ok")


def _vcgencmd(*args: str) -> str:
    try:
        return subprocess.run(["vcgencmd", *args], capture_output=True, text=True, timeout=2).stdout
    except (OSError, subprocess.SubprocessError):
        return ""


def read_power(warn_volts: float = 4.90, critical_volts: float = 4.75) -> PowerStatus:
    return classify(parse_volts(_vcgencmd("pmic_read_adc", "EXT5V_V")),
                    parse_throttled(_vcgencmd("get_throttled")),
                    warn_volts, critical_volts)


class PowerMonitor:
    """Checks power in a background thread and calls on_change(status) when the level changes."""

    def __init__(self, warn_volts: float = 4.90, critical_volts: float = 4.75,
                 check_every_s: float = 5.0, log_every_s: float = 60.0,
                 csv_path: Optional[Path] = None,
                 on_change: Optional[Callable[[PowerStatus], None]] = None,
                 reader: Callable[[float, float], PowerStatus] = read_power,
                 gauge=None, watts_reader: Optional[Callable[[], Optional[float]]] = None):
        self.warn_volts = warn_volts
        self.critical_volts = critical_volts
        self.check_every_s = check_every_s
        self.log_every_s = log_every_s
        self.csv_path = csv_path
        self.on_change = on_change
        self._reader = reader            # tests plug in a fake
        self._status = PowerStatus(None, None, "unknown")
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._last_csv = 0.0
        # Battery % by counting energy (robot/battery.py). None = not counting.
        self.gauge = gauge
        self._watts_reader = watts_reader
        self.battery = None              # last BatteryReport

    @classmethod
    def from_config(cls, config: dict, **kwargs) -> "PowerMonitor":
        from robot.config import PI_DIR
        from robot.battery import BatteryGauge, read_pmic_watts
        p = config.get("power", {})
        kwargs.setdefault("gauge", BatteryGauge.from_config(config))
        kwargs.setdefault("watts_reader", read_pmic_watts)
        return cls(
            warn_volts=p.get("warn_volts", 4.90),
            critical_volts=p.get("critical_volts", 4.75),
            check_every_s=p.get("check_every_s", 5.0),
            log_every_s=p.get("log_every_s", 60.0),
            csv_path=PI_DIR / p.get("csv_file", "logs/power.csv"),
            **kwargs,
        )

    def status(self) -> PowerStatus:
        return self._status

    def check(self) -> PowerStatus:
        """Read the sensors once; report a change of level; write the CSV when it's time."""
        new = self._reader(self.warn_volts, self.critical_volts)
        old = self._status
        self._status = new
        if new.level != old.level:
            if new.level == "critical":
                log.error("POWER CRITICAL: %s", new.describe())
            elif new.level == "low":
                log.warning("Power low: %s", new.describe())
            elif new.level == "ok" and old.level in ("low", "critical"):
                log.info("Power OK again: %s", new.describe())
            if self.on_change and new.level != "unknown":
                self.on_change(new)
        self._write_csv(new)
        self._count_battery(new)
        return new

    def _count_battery(self, status: PowerStatus) -> None:
        if self.gauge is None or self._watts_reader is None:
            return
        watts = self._watts_reader()
        if watts is None:                # not on a Pi 5: nothing to count
            return
        try:
            self.battery = self.gauge.update(watts, status.level)
        except Exception as e:           # the battery % must never stop the robot
            log.debug("Battery count failed: %s", e)

    def _write_csv(self, s: PowerStatus) -> None:
        if self.csv_path is None or s.level == "unknown":
            return
        now = time.monotonic()
        if self._last_csv and now - self._last_csv < self.log_every_s:
            return
        self._last_csv = now
        try:
            self.csv_path.parent.mkdir(parents=True, exist_ok=True)
            new_file = not self.csv_path.exists()
            with open(self.csv_path, "a", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                if new_file:
                    w.writerow(["time", "volts", "throttled", "level"])
                w.writerow([datetime.now().isoformat(timespec="seconds"),
                            f"{s.volts:.3f}" if s.volts is not None else "",
                            hex(s.flags) if s.flags is not None else "", s.level])
        except OSError as e:
            log.debug("Can't write %s: %s", self.csv_path, e)

    def start(self) -> None:
        self.check()
        self._thread = threading.Thread(target=self._loop, name="power-monitor", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def _loop(self) -> None:
        while not self._stop.wait(self.check_every_s):
            try:
                self.check()
            except Exception as e:  # the monitor must never crash the robot program
                log.debug("Power check failed: %s", e)
