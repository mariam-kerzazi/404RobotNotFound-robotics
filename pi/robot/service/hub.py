"""StateHub: the one place that knows the robot's latest state, for the live feed.

Each part of the robot (serial link, power, vision, mission...) writes its own
section with set(). The hub turns all sections into one "state" message
(spec section 5.1) and sends it to every viewer twice a second.

Rule: a value nobody has updated in time is sent as null, never as an old number.
    hub.set("power", {"volts": 5.08, ...}, max_age_s=12)   # null after 12 s without news

"vision" and "event" messages go out as they happen (publish()), not on the timer.
"""
import copy
import queue
import threading
import time
from typing import Callable, Dict, List, Optional

FEED_VERSION = 1

# Every section and field the state message always has. None = not measured / no data.
TEMPLATE: Dict[str, dict] = {
    "link": {"esp32": None, "ping_ms": None, "esp32_version": None},
    "mission": {"state": "idle", "phase": None, "phases": [], "started_t": None,
                "elapsed_s": None, "paused": False, "pause_reason": None,
                "items_found": 0, "items_approached": 0, "items_sanitized": 0, "interruptions": 0,
                "end_reason": None},
    "safety": {"pir": None, "locked": None, "lock_reason": None,
               "pir_lock_on": None, "pir_off_left_s": None},
    "power": {"volts": None, "level": None, "undervolt_now": None,
              "undervolt_since_boot": None, "cpu_temp_c": None,
              "throttled_flags": None, "throttled_raw": None,
              "low_v": None, "critical_v": None,    # the robot's own warn/critical volts
              # robot/battery.py (energy counted since the pack was marked full); each can be
              # null: no full mark yet, or no full-to-dead run measured yet
              "battery_pct": None, "battery_wh_used": None, "battery_capacity_wh": None,
              "battery_runs": None, "pi_watts": None, "battery_minutes_left": None},
    "sensors": {"distance_cm": None, "heading_deg": None, "imu": None},
    "vision": {"ai_fps": None, "video_fps": None, "people_now": None, "items_now": None,
               "camera_error": None},   # why the camera isn't working (real robot), else null
    "map": None,   # {"seq": n, "pose": {"x_cm", "y_cm", "heading_deg"}} once a mission has run
    "arm": {"angles": None, "moving": None, "move_ms": None, "pose": None, "source": "commanded"},
    "lights": {"strip": None, "arm": None, "max": 255},
}

# Fields that describe the data rather than measure something: kept when a section goes stale.
CONSTANTS = {("arm", "source"), ("lights", "max"), ("mission", "phases"),
             ("power", "low_v"), ("power", "critical_v")}


def stale_section(name: str) -> Optional[dict]:
    """The section with every measured value set to None."""
    template = TEMPLATE[name]
    if template is None:
        return None
    return {k: (copy.deepcopy(v) if (name, k) in CONSTANTS else None) for k, v in template.items()}


class Subscriber:
    """One viewer of the feed. Messages wait in a queue; a slow viewer loses old ones."""

    def __init__(self, maxsize: int = 200):
        self.queue: "queue.Queue[tuple]" = queue.Queue(maxsize=maxsize)

    def put(self, kind: str, data: dict) -> None:
        try:
            self.queue.put_nowait((kind, data))
        except queue.Full:
            try:
                self.queue.get_nowait()   # drop the oldest, keep the newest
                self.queue.put_nowait((kind, data))
            except (queue.Empty, queue.Full):
                pass

    def get(self, timeout: float) -> Optional[tuple]:
        try:
            return self.queue.get(timeout=timeout)
        except queue.Empty:
            return None


class StateHub:
    def __init__(self, robot: str, version: Optional[str] = None,
                 clock: Callable[[], float] = time.time,
                 mono: Callable[[], float] = time.monotonic):
        self.robot = robot
        self.version = version
        self._clock = clock          # wall time, sent to the panel
        self._mono = mono            # for ages: never jumps
        self._start = mono()
        self._lock = threading.Lock()
        self._sections: Dict[str, Optional[dict]] = {k: copy.deepcopy(v) for k, v in TEMPLATE.items()}
        self._updated: Dict[str, float] = {}
        self._max_age: Dict[str, Optional[float]] = {}
        self._seq = 0
        self._last: Optional[dict] = None
        self._subs: List[Subscriber] = []
        self._ticker: Optional[threading.Thread] = None
        self._stop = threading.Event()

    # ------------------------------------------------------------------ writing

    def set(self, section: str, values: Optional[dict], max_age_s: Optional[float] = None) -> None:
        """Update some fields of a section (merged). max_age_s: after this long without
        another set(), the section is sent as all-null. values=None clears the section."""
        if section not in TEMPLATE:
            raise KeyError(f"unknown feed section {section!r}")
        with self._lock:
            if values is None:
                self._sections[section] = copy.deepcopy(TEMPLATE[section])
            else:
                current = self._sections[section]
                if current is None:
                    current = {}
                current.update(values)
                self._sections[section] = current
            self._updated[section] = self._mono()
            self._max_age[section] = max_age_s

    # ------------------------------------------------------------------ reading

    def snapshot(self) -> dict:
        """The next state message (seq goes up by 1)."""
        now = self._mono()
        with self._lock:
            self._seq += 1
            msg = {"v": FEED_VERSION, "robot": self.robot, "seq": self._seq,
                   "t": round(self._clock(), 3), "uptime_s": int(now - self._start),
                   "version": self.version}
            for name in TEMPLATE:
                age_limit = self._max_age.get(name)
                updated = self._updated.get(name)
                if age_limit is not None and updated is not None and now - updated > age_limit:
                    msg[name] = stale_section(name)
                else:
                    msg[name] = copy.deepcopy(self._sections[name])
            self._last = msg
            return msg

    def last(self) -> dict:
        """The last state message sent (or a fresh one if none yet). Doesn't change seq."""
        with self._lock:
            last = self._last
        return copy.deepcopy(last) if last is not None else self.snapshot()

    # ------------------------------------------------------------------ viewers

    def subscribe(self) -> Subscriber:
        sub = Subscriber()
        with self._lock:
            self._subs.append(sub)
        return sub

    def unsubscribe(self, sub: Subscriber) -> None:
        with self._lock:
            if sub in self._subs:
                self._subs.remove(sub)

    def viewers(self) -> int:
        with self._lock:
            return len(self._subs)

    def publish(self, kind: str, data: dict) -> None:
        """Send a message ("state", "vision" or "event") to every viewer now."""
        with self._lock:
            subs = list(self._subs)
        for sub in subs:
            sub.put(kind, data)

    def tick(self) -> dict:
        """Make one state message and send it to every viewer."""
        msg = self.snapshot()
        self.publish("state", msg)
        return msg

    def start(self, period_s: float = 0.5) -> None:
        """Send a state message every period_s, in the background."""
        def loop():
            while not self._stop.wait(period_s):
                self.tick()
        self._ticker = threading.Thread(target=loop, name="feed-ticker", daemon=True)
        self._ticker.start()

    def stop(self) -> None:
        self._stop.set()
