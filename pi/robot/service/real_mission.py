"""Glue between robotd and robot/mission.py (MissionRunner): spec step 5.

RealRobot starts one MissionJob per "Start cleaning". The job runs the MissionRunner in its
own thread and turns its events into the feed's mission section, history events and, at the
end, one mission record. The runner itself (rows, approach, sanitize, return) is the robot
session's code; nothing here decides how the robot moves.

Shared parts need care because robotd's state thread keeps running during a mission:
  - SerialLink is already thread-safe (one write lock, one reader thread).
  - The IMU is not: Serialized wraps it so the state thread's heading reads and the
    mission's turns never talk to it at the same time.
  - The runner sends LIGHT / ARMLIGHT itself: LightsLink notes each level for the feed.
  - Arm moves go through ArmTracker (TrackedArm), so the 3D arm follows the mission.
"""
import logging
import math
import threading
import time
from typing import Callable, Dict, List, Optional

from robot.front_guard import sending

log = logging.getLogger(__name__)

FEED_PHASES = ("explore", "approach", "sanitize")
MAP_STEP_CM = 3.0          # map path: skip points closer than this to the last one kept


class Serialized:
    """Calls every method of `target` under one lock (for parts used by two threads)."""

    def __init__(self, target, lock: Optional[threading.Lock] = None):
        self._target = target
        self._lock = lock or threading.Lock()

    def __getattr__(self, name):
        value = getattr(self._target, name)
        if not callable(value):
            return value

        def locked(*args, **kwargs):
            with self._lock:
                return value(*args, **kwargs)
        return locked

    def __setattr__(self, name, value):
        if name.startswith("_"):
            object.__setattr__(self, name, value)
        else:
            setattr(self._target, name, value)


class LightsLink:
    """The SerialLink, but light() and arm_light() also report the level they set."""

    def __init__(self, link, on_light: Callable[[str, int], None]):
        self._link = link
        self._on_light = on_light

    def light(self, level: int) -> None:
        self._link.light(level)
        self._on_light("strip", int(level))

    def arm_light(self, level: int) -> None:
        self._link.arm_light(level)
        self._on_light("arm", int(level))

    def __getattr__(self, name):
        return getattr(self._link, name)


class TrackedArm:
    """What MissionRunner / Sanitizer need from an arm (go, angles, poses), over ArmTracker
    so the feed (and the 3D arm) follow every move. Same checks as robot.arm_control.Arm."""

    def __init__(self, tracker, link, poses: Dict[str, List[int]]):
        self.tracker = tracker
        self.link = link
        self.poses = poses

    def angles(self) -> List[int]:
        a = self.link.arm_angles()
        return list(a) if a is not None else list(self.poses.get("park", [170, 70, 20, 90, 90]))

    def go(self, angles, ms: int = 0, timeout: Optional[float] = None) -> bool:
        with sending(self.link):           # the front camera stop can't come in between
            if self.link.is_locked():
                log.warning("Arm move not started: locked (%s)", self.link.lock_reason())
                return False
            self.link.last_error = None
            duration = self.tracker.move(angles, ms)
        if not self.link.wait_arm(timeout if timeout is not None else max(15.0, duration / 1000.0 + 5.0)):
            log.warning("Arm move did not finish")
            return False
        if self.link.last_error:
            log.warning("Arm move refused: %s", self.link.last_error)
            return False
        if self.link.is_locked():
            log.warning("Arm stopped: locked (%s)", self.link.lock_reason())
            return False
        return True


def thin_path(poses, step_cm: float = MAP_STEP_CM) -> List[List[float]]:
    """[[x, y, heading], ...] without points closer than step_cm to the last kept (the
    runner adds one every drive loop, ~10 a second); the last point is always kept."""
    out: List[List[float]] = []
    last = None
    for i, p in enumerate(poses):
        if last is None or math.hypot(p.x - last.x, p.y - last.y) >= step_cm or i == len(poses) - 1:
            out.append([round(p.x, 1), round(p.y, 1), round(p.heading, 1)])
            last = p
    return out


class MissionJob:
    """One cleaning mission in its own thread. Created by RealRobot.mission_start()."""

    def __init__(self, robot, mission_id: str, look_items: Callable[[], list],
                 make_runner: Callable[..., object], make_explorer: Callable[..., object]):
        self.robot = robot
        self.id = mission_id
        self._look_items = look_items          # CameraFeed.look_items: robotd's one camera owner
        self._make_runner = make_runner
        self._make_explorer = make_explorer
        self.stop_flag = threading.Event()
        self.started_t = time.time()
        self.explorer = None
        self.runner = None
        self.state = "running"           # running, paused, ended
        self.phase: Optional[str] = None
        self.pause_reason: Optional[str] = None
        self.end_reason: Optional[str] = None
        self.items_found = 0
        self.items_approached = 0
        self.items_sanitized = 0
        self.interruptions = 0
        self.min_volts: Optional[float] = None
        self.phase_s: Dict[str, float] = {}
        self._phase_since = time.monotonic()
        self._thread = threading.Thread(target=self._run, name="mission", daemon=True)

    # ------------------------------------------------------------------ run

    def start(self) -> None:
        self._thread.start()

    def join(self, timeout: Optional[float] = None) -> None:
        self._thread.join(timeout)

    @property
    def active(self) -> bool:
        return self.state in ("running", "paused")

    def _run(self) -> None:
        result = "error"
        try:
            self.explorer = self._make_explorer()
            self.runner = self._make_runner(self.explorer, self._look_items,
                                            should_stop=self.stop_flag.is_set,
                                            on_event=self.on_event)
            result = self.runner.run()
        except Exception as e:
            log.exception("Mission failed")
            self.robot.history.event("mission_error", str(e))
            result = "error"
        finally:
            self.robot.mission_ended(self, result)

    # ------------------------------------------------------------------ runner events

    def _note_phase_time(self) -> None:
        now = time.monotonic()
        if self.phase is not None and self.state == "running":
            self.phase_s[self.phase] = self.phase_s.get(self.phase, 0.0) + (now - self._phase_since)
        self._phase_since = now

    def on_event(self, kind: str, detail) -> None:
        h = self.robot.history
        with self.robot._lock:
            if kind == "phase":
                self._note_phase_time()
                self.phase = detail if detail in FEED_PHASES else "explore"   # "return" shows as explore
                h.event("phase", detail if detail != "return" else "return to the row")
            elif kind in ("item_found", "item_approached", "item_sanitized", "item_given_up"):
                d = detail if isinstance(detail, dict) else {}
                where = f"{d.get('label', 'item')} at x {d.get('x')}, y {d.get('y')} cm"
                if kind == "item_found":
                    self.items_found += 1
                elif kind == "item_approached":
                    self.items_approached += 1
                elif kind == "item_sanitized":
                    self.items_sanitized += 1
                else:
                    where += f" ({d.get('reason', '?')})"
                h.event(kind, where)
            elif kind == "paused":
                self._note_phase_time()
                self.state, self.pause_reason = "paused", str(detail or "locked")
                self.interruptions += 1
                h.event("mission_paused", self.pause_reason)
            elif kind == "resumed":
                self._note_phase_time()
                self.state, self.pause_reason = "running", None
                h.event("mission_resumed", "")
            self.robot.publish_mission()

    # ------------------------------------------------------------------ feed

    def feed(self) -> dict:
        end = self.robot.mission_end_time if self.state == "ended" else time.time()
        return {"state": self.state, "phase": self.phase if self.active else None,
                "started_t": round(self.started_t, 3), "elapsed_s": int((end or time.time()) - self.started_t),
                "paused": self.state == "paused", "pause_reason": self.pause_reason,
                "items_found": self.items_found, "items_approached": self.items_approached,
                "items_sanitized": self.items_sanitized, "interruptions": self.interruptions,
                "end_reason": self.end_reason}

    def finish(self, result: str, end_t: float) -> dict:
        """Mark it ended; returns the mission record for history/missions.jsonl."""
        self._note_phase_time()
        self.state, self.end_reason, self.pause_reason = "ended", result, None
        ex = self.explorer
        return {
            "id": self.id, "robot": self.robot.name, "start": round(self.started_t, 3), "end": round(end_t, 3),
            "duration_s": int(end_t - self.started_t), "end_reason": result,
            "phase_s": {k: round(v, 1) for k, v in self.phase_s.items()},
            "items_found": self.items_found, "items_approached": self.items_approached,
            "items_sanitized": self.items_sanitized, "interruptions": self.interruptions,
            "min_volts": round(self.min_volts, 3) if self.min_volts is not None else None,
            "items": [{"label": k.label, "x": round(k.x), "y": round(k.y), "result": k.result}
                      for k in getattr(self.runner, "known", [])],
            "map": {"path": thin_path(ex.map.poses) if ex else [],
                    "obstacles": [[round(x, 1), round(y, 1)] for x, y in ex.map.points] if ex else []},
        }
