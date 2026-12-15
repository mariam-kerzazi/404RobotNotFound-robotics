"""The mission: clean the room, and sanitize every cup or bottle found on the way.

    explore (cleaning rows, light bar on)
      -> a NEW cup/bottle in the path: remember where the row was left
      -> approach (light bar stays on) -> sanitize (arm LED; light bar off, then on again)
      -> drive back to where the row was left ("return") -> explore again, same row
    Items already sanitized (or given up on) are driven around, not sanitized twice.
    A big obstacle close ahead (a bag the ultrasonic can't hear) ends the row like a wall.

It ends when the room is done, the time or row limit is reached, should_stop() is set
(STOP), or power gets critical. A person lock (the PIR behind: the ESP32 stops everything by
itself; or the webcam in front: robot/front_guard.py, only in robotd)
PAUSES the mission during explore/approach/return; it goes on once the lock clears.
During sanitize a lock ENDS the mission with the arm frozen where it is ("person").

Used by robotd (the robot program) and scripts/mission.py. Everything it needs comes in
through the constructor, so the simulator can run the same code.
"""
from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

from robot.approach import Approach, ApproachSettings, camera_distance, pick_item
from robot.coverage import Coverage, CoverageSettings, in_path, item_sideways_cm
from robot.explore import Stop
from robot.sanitize import Sanitizer, SanitizeSettings
from robot.vision import ObstacleSettings, is_cup_or_bottle, obstacle_in_path

log = logging.getLogger(__name__)

PHASES = ("explore", "approach", "sanitize", "return")


@dataclass
class MissionSettings:
    known_radius_cm: float = 60.0    # an item seen this close to one already handled = the same one
    front_cm: float = 15.0           # robot centre to its front (the camera and ultrasonic are there)
    min_score: float = 0.4           # AI sureness needed to stop a row for an item
    lock_check_s: float = 0.5        # while paused for a person: check this often

    @classmethod
    def from_config(cls, config: dict) -> "MissionSettings":
        m = dict(config.get("mission", {}))
        return cls(**{k: type(getattr(cls(), k))(v) for k, v in m.items() if hasattr(cls(), k)})


@dataclass
class KnownItem:
    x: float
    y: float
    label: str
    result: str            # "sanitized" or why it was given up (lost, stuck, ...)


class MissionRunner:
    def __init__(self, explorer, look_items: Callable[[], list], arm, config: dict,
                 say: Callable[[str], None] = print,
                 should_stop: Optional[Callable[[], bool]] = None,
                 on_event: Optional[Callable[[str, object], None]] = None):
        """
        explorer:    robot.explore.Explorer (turns, distance, pose, map, safety checks)
        look_items:  takes a picture and returns the cups/bottles (and big obstacles, like a
                     backpack) the AI sees (robot.vision.Item list)
        arm:         anything with go(angles, ms) -> bool, angles() and poses (robot.arm_control.Arm,
                     or robotd's adapter over ArmTracker)
        should_stop: returns True when the mission must stop (the STOP button). Checked about
                     10 times a second while driving and between arm moves.
        on_event:    on_event(kind, detail): ("phase", "explore"|"approach"|"sanitize"|"return"),
                     ("item_found", {...}), ("item_approached", {...}), ("item_sanitized", {...}),
                     ("item_given_up", {...}), ("paused", reason), ("resumed", ""), ("ended", result)
        """
        self.ex = explorer
        self.link = explorer.link
        self.look_items = look_items
        self.arm = arm
        self.say = say
        self.should_stop = should_stop or (lambda: False)
        self.on_event = on_event or (lambda kind, detail: None)
        self.ms = MissionSettings.from_config(config)
        self.cs = CoverageSettings.from_config(config)
        self.a = ApproachSettings.from_config(config)
        self.ss = SanitizeSettings.from_config(config)
        self.obstacles = ObstacleSettings.from_config(config)
        self.ss.light_bar_after = self.cs.light_level      # back to cleaning light (0 = stays off)
        self.known: List[KnownItem] = []
        self.pending: Optional[Tuple[object, float, float]] = None   # (item, x, y) that paused the row
        self.phase = ""
        self.cov: Optional[Coverage] = None

    # ------------------------------------------------------------------ helpers

    def _event(self, kind: str, detail: object = "") -> None:
        try:
            self.on_event(kind, detail)
        except Exception as e:          # the panel must never break the mission
            log.warning("on_event %s failed: %s", kind, e)

    def _set_phase(self, phase: str) -> None:
        self.phase = phase
        self._event("phase", phase)

    def _item_xy(self, item, cm: float) -> Tuple[float, float]:
        """Rough map position of an item seen cm ahead of the robot's front."""
        p = self.ex.pose
        forward = cm + self.ms.front_cm
        left = item_sideways_cm(item.offset, cm + self.a.camera_back_cm, self.a.half_fov_deg,
                                self.a.camera_right_cm, self.a.camera_yaw_deg)
        h = math.radians(p.heading)
        return (p.x + forward * math.cos(h) - left * math.sin(h),
                p.y + forward * math.sin(h) + left * math.cos(h))

    def _known(self, x: float, y: float) -> Optional[KnownItem]:
        for k in self.known:
            if math.hypot(k.x - x, k.y - y) < self.ms.known_radius_cm:
                return k
        return None

    @property
    def items_sanitized(self) -> int:
        return sum(1 for k in self.known if k.result == "sanitized")

    # ------------------------------------------------------------------ explore

    def _obstacle(self, items) -> bool:
        """True when a big obstacle is close ahead (the row then ends like at a wall)."""
        big = obstacle_in_path(items, self.obstacles)
        if big is not None:
            self.say(f"{big.label} close ahead ({big.score:.0%} sure): treating it as a wall")
            self._event("obstacle", {"label": big.label})
        return big is not None

    def _see_obstacle(self) -> bool:
        """Moves that don't look for items (lane hops, going around, going back): only obstacles."""
        return self._obstacle(self.look_items())

    def _row_step(self) -> Optional[str]:
        """Called ~10 times a second on a row. "obstacle" ends the row piece like a wall,
        "bottle" pauses the row for a new item, "item" drives around a known one, None goes on."""
        items = self.look_items()
        if self._obstacle(items):           # first: safety before sanitizing
            return "obstacle"
        for item in items:
            if not is_cup_or_bottle(item) or item.score < self.ms.min_score:
                continue
            cm = camera_distance(item, self.a)
            if not in_path(item.offset, cm, self.a):
                continue
            x, y = self._item_xy(item, cm)
            if self._known(x, y):
                return "item"
            self.pending = (item, x, y)
            return "bottle"
        return None

    # ------------------------------------------------------------------ stops and pauses

    def _stop_reason(self) -> Optional[str]:
        """After a "stopped": None = it was a person lock (pause and go on), else why to end."""
        if self.should_stop():
            return "stopped"
        if self.link.is_locked():
            return None
        why = self.ex.safe_to_move()
        return "power" if why and "power" in why.lower() else (why or "stopped")

    def _wait_for_unlock(self) -> Optional[str]:
        """Paused for a person: wait until the lock clears. Returns why to end, or None."""
        reason = self.link.lock_reason() or "person"
        self.say(f"paused: locked ({reason}); goes on when the lock clears")
        self._event("paused", reason)
        try:                        # dark while paused (the light stands in for UV);
            self.link.light(0)      # the row turns its light on again when it goes on
            self.link.arm_light(0)
        except Exception as e:      # a lost cable must not crash the mission here
            log.warning("lights off while paused: %s", e)
        while self.link.is_locked():
            if self.should_stop():
                return "stopped"
            time.sleep(self.ms.lock_check_s)
        self._event("resumed", "")
        self.say("lock cleared: going on")
        return None

    def _after_stop(self) -> Optional[str]:
        end = self._stop_reason()
        if end:
            return end
        return self._wait_for_unlock()

    # ------------------------------------------------------------------ one item

    def _handle_item(self) -> Optional[str]:
        """Approach + sanitize the pending item, then drive back to the row.
        Returns why the mission must end, or None to go on cleaning."""
        item, x, y = self.pending
        self.pending = None
        row_pose = self.ex.pose                  # where the row was left
        label = item.label
        self.say(f"{label} in the path at about x {x:.0f}, y {y:.0f}: going to sanitize it")
        self._event("item_found", {"label": label, "x": round(x), "y": round(y)})

        self._set_phase("approach")
        target = {"last": None}

        def look():
            found, _ = pick_item(self.look_items(), label, last=target["last"],
                                 min_score=self.ms.min_score)
            if found is not None:
                target["last"] = found
            return found

        result = Approach(self.ex, look, self.a, say=self.say).run()
        if result == "stopped":
            end = self._after_stop()
            if end:
                return end
            # Person gone: go back to the row. The item is still there and not marked,
            # so the row will find it again and start a fresh approach.
        elif result != "arrived":
            self.known.append(KnownItem(x, y, label, result))
            self.say(f"approach ended: {result}; leaving this {label} and going on")
            self._event("item_given_up", {"label": label, "x": round(x), "y": round(y), "reason": result})
        else:
            self._event("item_approached", {"label": label, "x": round(x), "y": round(y)})
            # Where it really is: straight ahead, target_cm from the front.
            bottle = self.ex.pose.moved(self.a.target_cm + self.ms.front_cm)
            self._set_phase("sanitize")
            done = Sanitizer(self.arm, self.link, self.ss, say=self.say,
                             should_stop=self.should_stop).run()
            if done != "done":
                # Arm stays where it is, lights off (Sanitizer did that). The mission ends.
                self.say(f"sanitize ended: {done}")
                return done
            self.known.append(KnownItem(bottle.x, bottle.y, label, "sanitized"))
            self._event("item_sanitized", {"label": label, "x": round(bottle.x), "y": round(bottle.y)})

        return self._go_back(row_pose)

    def _go_back(self, pose) -> Optional[str]:
        """Drive straight back to where the row was left (the ultrasonic still guards it)."""
        self._set_phase("return")
        dx, dy = pose.x - self.ex.pose.x, pose.y - self.ex.pose.y
        dist = math.hypot(dx, dy)
        if dist < 5:
            return None
        try:
            self.cov.face(math.degrees(math.atan2(dy, dx)))
            self.cov.drive_until_wall(dist, look=False)
        except Stop:
            self.link.stop()
            return self._after_stop()
        return None

    # ------------------------------------------------------------------ the mission

    def run(self) -> str:
        """Returns why it ended: done, time, max_rows, stopped, power, person, refused, no_pose, ..."""
        # STOP must stop the wheels within ~0.1 s: the drive loops check safe_to_move.
        own_check = self.ex.safe_to_move
        self.ex.safe_to_move = lambda: "stop requested" if self.should_stop() else own_check()
        result = "stopped"
        try:
            if not self.arm.go(self.arm.poses["park"]):
                result = "refused"
                return result
            self.cov = Coverage(self.ex, self.cs, say=self.say, on_row_step=self._row_step,
                                pause_reasons=("bottle",), see_obstacle=self._see_obstacle)
            self._set_phase("explore")
            result = self.cov.run()
            while True:
                if result == "bottle":
                    end = self._handle_item()
                elif result == "stopped":
                    end = self._after_stop()
                else:
                    break
                if end:
                    result = end
                    break
                self._set_phase("explore")
                result = self.cov.resume()
            return result
        finally:
            self.ex.safe_to_move = own_check
            try:
                self.link.stop()
                self.link.light(0)
                self.link.arm_light(0)
            except Exception as e:      # the ESP32 is safe on its own
                log.warning("end of mission: %s", e)
            self.say(f"mission ended: {result}; items sanitized: {self.items_sanitized}")
            self._event("ended", result)
