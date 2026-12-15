"""Stop for a person in FRONT of the robot, seen by the webcam.

The PIR lock on the ESP32 is the main person stop, but the PIR looks BACKWARDS. This covers
the front: every AI picture goes through see(), and when a person is close the Pi itself
stops the wheels, turns both lights off and freezes the arm. While it's blocked:
  - GuardedLink answers is_locked() = True, so the mission treats it exactly like a PIR
    lock: it pauses and goes on later (during sanitize it ends, with the arm frozen).
  - GuardedLink sends no drive command and switches no light on.
It clears after clear_s with nobody close in front, the same wait as the PIR.
No new picture for stale_s = the robot is blind in front: that blocks too ("camera").

This is an EXTRA. It needs the Pi, the webcam and the AI, and only sees what the webcam sees.
The PIR lock works without any of them and is never changed here.

Settings: config.yaml vision.person_stop.
"""
import logging
import threading
import time
from contextlib import nullcontext
from dataclasses import dataclass
from typing import Callable, Optional, Sequence

log = logging.getLogger(__name__)


@dataclass
class PersonStopSettings:
    enabled: bool = False      # off unless config.yaml turns it on
    bottom: float = 0.3        # close: the person's box reaches this far down the picture (0 top, 1 bottom)
    frames: int = 2            # this many pictures in a row, so one wrong picture doesn't stop the robot
    clear_s: float = 30.0      # nobody close for this long = go on (the PIR waits 30 s too)
    stale_s: float = 2.0       # no new picture for this long = stop: the robot can't see
    arm_top: float = 1.0       # ignore boxes that START below this: the robot's own arm

    @classmethod
    def from_config(cls, config: dict) -> "PersonStopSettings":
        vision = config.get("vision", {}) or {}
        c = dict(vision.get("person_stop", {}) or {})
        c.setdefault("arm_top", (vision.get("obstacles", {}) or {}).get("arm_top", 1.0))
        return cls(**{k: type(getattr(cls(), k))(v) for k, v in c.items() if hasattr(cls(), k)})


class FrontGuard:
    def __init__(self, settings: PersonStopSettings, on_stop: Callable[[str], None] = lambda reason: None,
                 clock: Callable[[], float] = time.monotonic):
        """on_stop(reason) is called once each time it starts blocking. It must switch
        everything off, quickly, and must not wait for other threads."""
        self.s = settings
        self.on_stop = on_stop
        self.clock = clock
        # Held while deciding AND while a drive/light/arm command goes out, so nothing can be
        # switched on just after the guard switched everything off.
        self.lock = threading.RLock()
        self._in_a_row = 0
        self._person = False
        self._last_person = 0.0
        self._last_picture: Optional[float] = None
        self._reason = ""

    def close_person(self, box: Sequence[float]) -> bool:
        """box = (x0, y0, x1, y1) as fractions. The webcam looks down at the floor, so the lower
        someone's feet are in the picture, the closer they are (feet cut off = very close)."""
        return box[3] >= self.s.bottom and box[1] < self.s.arm_top

    def see(self, boxes: Sequence[Sequence[float]]) -> None:
        """Every AI picture: the boxes of all the people in it (an empty list counts too)."""
        with self.lock:
            now = self._last_picture = self.clock()
            if any(self.close_person(b) for b in boxes):
                self._in_a_row += 1
                if self._person or self._in_a_row >= self.s.frames:
                    self._person, self._last_person = True, now
            else:
                self._in_a_row = 0
            self.reason()

    def reason(self) -> str:
        """Why the robot must stand still: "person", "camera", or "" (go ahead)."""
        if not self.s.enabled:
            return ""
        with self.lock:
            now = self.clock()
            if self._person and now - self._last_person >= self.s.clear_s:
                self._person = False
            if self._person:
                new = "person"
            elif self._last_picture is None or now - self._last_picture >= self.s.stale_s:
                new = "camera"
            else:
                new = ""
            old, self._reason = self._reason, new
            if new and not old:
                log.warning("front camera stop: %s", "person close in front" if new == "person" else "no new pictures")
                self.on_stop(new)
            elif old and not new:
                log.info("front camera stop: clear again")
            return new


class GuardedLink:
    """The ESP32 link as the mission sees it: locked by the PIR or by the front guard."""

    def __init__(self, link, guard: FrontGuard):
        self._link = link
        self.guard = guard

    def is_locked(self) -> bool:
        return bool(self._link.is_locked() or self.guard.reason())

    def lock_reason(self) -> Optional[str]:
        if self._link.is_locked():
            return self._link.lock_reason()
        return self.guard.reason()

    def move(self, vx: float, vy: float, wz: float) -> None:
        with self.guard.lock:
            if self.guard.reason():
                self._link.stop()      # the drive loops check is_locked() next and end the move
            else:
                self._link.move(vx, vy, wz)

    def move_for(self, vx: float, vy: float, wz: float, seconds: float) -> None:
        """Timed turns: in short pieces, so the guard can stop one halfway."""
        end = time.monotonic() + seconds
        try:
            while time.monotonic() < end and not self.guard.reason():
                self.move(vx, vy, wz)
                time.sleep(0.05)
        finally:
            self._link.stop()

    def light(self, level: int) -> None:
        with self.guard.lock:
            self._link.light(0 if self.guard.reason() else level)

    def arm_light(self, level: int) -> None:
        with self.guard.lock:
            self._link.arm_light(0 if self.guard.reason() else level)

    @property
    def last_error(self) -> Optional[str]:
        return self._link.last_error

    @last_error.setter
    def last_error(self, value: Optional[str]) -> None:
        self._link.last_error = value      # on the real link: the arm code clears it, then reads it

    def __getattr__(self, name):
        return getattr(self._link, name)


def sending(link):
    """Hold this while checking is_locked() and then starting an arm move: see FrontGuard.lock."""
    guard = getattr(link, "guard", None)
    return guard.lock if isinstance(guard, FrontGuard) else nullcontext()
