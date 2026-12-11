"""Start the cleaning mission by itself after the robot is switched on.

Turn the robot on, step away, and about a minute later it starts cleaning (and sanitizing the
cups/bottles it finds). Safety:
  - Only right after the Pi BOOTS (uptime under boot_window_s). Restarting the robot program
    (deploying new code, `systemctl --user restart robot`) does NOT start it moving.
  - The PIR lock stays on: while someone moves near it, mission_start is refused ("locked
    (person)") and this just waits and tries again. It starts once things are quiet.
  - Anything else in the way (ESP32 not connected yet, no IMU, camera not ready, power
    critical) is also waited out, up to give_up_s; then it gives up and logs why.
  - Once per boot. STOP / End mission in the panel work as usual.

Settings: config.yaml monitor.auto_start.
"""
import logging
import threading
import time
from dataclasses import dataclass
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
                 clock: Callable[[], float] = time.monotonic):
        self.robot = robot             # anything with mission_start() (RealRobot, FakeRobot)
        self.s = settings
        self.uptime = uptime
        self.sleep = sleep
        self.clock = clock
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
        wait = max(0.0, self.s.delay_s - up)
        log.info("Auto start: cleaning mission starts in about %.0f s (STOP in the panel cancels)", wait)
        if self._wait(wait):
            return self._cancelled()
        deadline = self.clock() + self.s.give_up_s
        last_reason = None
        while True:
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
        """Sleep, but return True at once if stop() was called (robotd shutting down)."""
        end = self.clock() + seconds
        while self.clock() < end:
            if self.stopped.is_set():
                return True
            self.sleep(min(0.5, end - self.clock()))
        return self.stopped.is_set()

    def _cancelled(self) -> str:
        self.result = "cancelled"
        log.info("Auto start: cancelled")
        return self.result
