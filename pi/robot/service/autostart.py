"""Start the cleaning mission by itself after the robot is switched on.

Turn the robot on, step away, and about a minute later it starts cleaning (and sanitizing the
cups/bottles it finds). Safety:
  - Only right after the Pi BOOTS (uptime under boot_window_s). Restarting the robot program
    (deploying new code, `systemctl --user restart robot`) does NOT start it moving.
  - The PIR lock stays on: while someone moves near it, mission_start is refused ("locked
    (person)") and this just waits and tries again. It starts once things are quiet.
  - Anything else in the way (ESP32 not connected yet, no IMU, camera not ready, power
    critical) is also waited out, up to give_up_s; then it gives up and logs why.
  - STOP in the panel (any STOP press) cancels it while it's still waiting to start.
  - At most once per boot: it notes the boot in a small file, so if the robot program restarts
    later in the same boot (a crash, a deploy), it never starts the robot again.

Settings: config.yaml monitor.auto_start.
"""
import logging
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional

from robot.service.server import CommandError

log = logging.getLogger(__name__)


@dataclass
class AutoStartSettings:
    enabled: bool = False          # off unless config.yaml turns it on
    delay_s: float = 60.0          # wait this long after boot (PIR warm-up, time to step away)
    boot_window_s: float = 300.0   # only when the Pi has been up less than this: a real power-on
    retry_s: float = 5.0           # mission refused (someone moving, ESP32 not ready...): try again after this
    give_up_s: float = 600.0       # stop trying this long after the first try

    @classmethod
    def from_config(cls, config: dict) -> "AutoStartSettings":
        c = dict(config.get("monitor", {}).get("auto_start", {}) or {})
        return cls(**{k: type(getattr(cls(), k))(v) for k, v in c.items() if hasattr(cls(), k)})


def read_boot_id() -> Optional[str]:
    """A different id each time the Pi boots (Linux), or None (laptop)."""
    try:
        with open("/proc/sys/kernel/random/boot_id") as f:
            return f.read().strip() or None
    except OSError:
        return None


def read_uptime_s() -> Optional[float]:
    """Seconds since the Pi booted (Linux), or None where that can't be read (laptop)."""
    try:
        with open("/proc/uptime") as f:
            return float(f.read().split()[0])
    except (OSError, ValueError, IndexError):
        return None


class AutoStart:
    def __init__(self, robot, settings: AutoStartSettings,
                 uptime: Callable[[], Optional[float]] = read_uptime_s,
                 sleep: Callable[[float], None] = time.sleep,
                 clock: Callable[[], float] = time.monotonic,
                 marker: Optional[Path] = None,
                 boot_id: Callable[[], Optional[str]] = read_boot_id):
        self.robot = robot             # anything with mission_start() (RealRobot, FakeRobot)
        self.s = settings
        self.uptime = uptime
        self.sleep = sleep
        self.clock = clock
        self.marker = marker           # file noting the boot it already ran for (None: don't keep one)
        self.boot_id = boot_id
        self._stops_at_start = 0
        self.stopped = threading.Event()
        self.result: Optional[str] = None   # "started <id>", "not a fresh boot", "gave up: ..."
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        """Run in the background (robotd keeps serving the panel meanwhile)."""
        if not self.s.enabled:
            return
        self._thread = threading.Thread(target=self.run, name="auto-start", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self.stopped.set()

    def run(self) -> Optional[str]:
        if not self.s.enabled:
            self.result = "off"
            return self.result
        up = self.uptime()
        if up is None or up > self.s.boot_window_s:
            self.result = "not a fresh boot"
            log.info("Auto start: the Pi has been up %s: not a fresh boot, so no mission by itself",
                     "an unknown time" if up is None else f"{up:.0f} s")
            return self.result
        if self._already_ran_this_boot():
            self.result = "already ran this boot"
            log.info("Auto start: already ran (or was cancelled) since this boot: not again")
            return self.result
        self._stops_at_start = self._stop_count()
        wait = max(0.0, self.s.delay_s - up)
        log.info("Auto start: cleaning mission starts in about %.0f s (STOP in the panel cancels)", wait)
        if self._wait(wait):
            return self._cancelled()
        deadline = self.clock() + self.s.give_up_s
        last_reason = None
        while True:
            if self._stop_pressed():
                return self._cancelled("STOP pressed")
            try:
                started = self.robot.mission_start()
                self.result = f"started {started.get('mission', '')}".strip()
                log.info("Auto start: mission %s started", started.get("mission", "?"))
                return self.result
            except CommandError as e:
                reason = str(e)
                if reason != last_reason:     # say each new reason once, not every 5 s
                    log.info("Auto start: waiting: %s", reason)
                    last_reason = reason
            if self.clock() >= deadline:
                self.result = f"gave up: {last_reason}"
                log.warning("Auto start: gave up after %.0f s: %s", self.s.give_up_s, last_reason)
                return self.result
            if self._wait(self.s.retry_s):
                return self._cancelled()

    def _wait(self, seconds: float) -> bool:
        """Sleep, but return True at once if robotd is shutting down or STOP was pressed."""
        end = self.clock() + seconds
        while self.clock() < end:
            if self.stopped.is_set() or self._stop_pressed():
                return True
            self.sleep(min(0.5, end - self.clock()))
        return self.stopped.is_set() or self._stop_pressed()

    def _stop_count(self) -> int:
        return int(getattr(self.robot, "stop_requests", 0) or 0)

    def _stop_pressed(self) -> bool:
        """True once STOP was pressed in the panel since the countdown began."""
        return self._stop_count() != self._stops_at_start

    def _already_ran_this_boot(self) -> bool:
        """Note this boot in the marker file; True if it was already noted (robotd restarted)."""
        if self.marker is None:
            return False
        boot = self.boot_id()
        if boot is None:
            return True                # can't tell boots apart: safer not to start it again
        try:
            if self.marker.exists() and self.marker.read_text().strip() == boot:
                return True
            self.marker.parent.mkdir(parents=True, exist_ok=True)
            self.marker.write_text(boot + "\n")
        except OSError as e:
            log.warning("Auto start: can't use %s (%s): not starting", self.marker, e)
            return True
        return False

    def _cancelled(self, why: str = "") -> str:
        if not why and self._stop_pressed():
            why = "STOP pressed"
        self.result = "cancelled" + (f" ({why})" if why else "")
        log.info("Auto start: %s", self.result)
        return self.result
