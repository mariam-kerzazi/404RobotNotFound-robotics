"""Scan-and-explore: the robot's first navigation, using only the ultrasonic sensor.

How it works (turns measured by the IMU if there is one, otherwise TIMED;
distances are always timed, there are no wheel encoders):
1. Scan: turn on the spot in steps (e.g. 12 x 30 degrees), measuring the distance
   at each step. That's a circle of "how far is open" around the robot.
2. Choose: pick the direction with the most room. A gap only counts if its
   neighbours are open too, so the robot doesn't aim at a narrow slot.
3. Move: turn to that direction and drive a short step, stopping early if
   anything gets closer than stop_cm.
4. Repeat. Every scan is added to a rough map using where the robot THINKS it
   is (dead reckoning). The map drifts, because timed driving (and timed turns,
   without the IMU) are never exact; wheel encoders or the lidar would fix that later.

Angles: 0 = the way the robot faced when it started, counter-clockwise positive
(same as MOVE's wz). Distances in cm.

The pure maths (choose_direction, pose updates, map points) has no hardware
code, so the unit tests run on any laptop. Explorer does the driving.
"""
import json
import logging
import math
import statistics
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, List, Optional, Sequence, Tuple

from robot.imu import IMUError

log = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Settings (config.yaml, "explore:" section)
# ---------------------------------------------------------------------------

@dataclass
class ExploreSettings:
    scan_steps: int = 12            # readings per full turn (12 = every 30 degrees)
    turn_speed: float = 0.5         # wz used for turning (fraction of max)
    turn_deg_per_s: float = 90.0    # how fast it turns at turn_speed: CALIBRATE
    drive_speed: float = 0.6        # vx used for driving
    drive_cm_per_s: float = 25.0    # how fast it drives at drive_speed: CALIBRATE
    step_cm: float = 40.0           # how far to drive between scans
    stop_cm: float = 30.0           # stop driving if anything is closer than this
    min_clear_cm: float = 60.0      # a direction needs at least this much room to be chosen
    max_range_cm: float = 300.0     # "no echo" (-1) counts as this far
    settle_s: float = 0.3           # wait after stopping before measuring
    imu_stop_early_deg: float = 5.0  # IMU turns: cut the motors this early, the robot coasts the rest
    back_penalty_cm: float = 50.0   # going back where it just was counts as this much less room
    robot_width_cm: float = 22.0    # full width incl. arm in park (user measured 2026-12-09)
    side_margin_cm: float = 10.0    # extra room wanted on each side of the robot's path

    @classmethod
    def from_config(cls, config: dict) -> "ExploreSettings":
        e = config.get("explore", {})
        return cls(**{k: type(getattr(cls(), k))(v) for k, v in e.items() if hasattr(cls(), k)})


# ---------------------------------------------------------------------------
# Pure maths
# ---------------------------------------------------------------------------

def clean_distance(cm: Optional[int], max_range_cm: float) -> float:
    """-1 (no echo) means nothing within range; None or 0 means 'don't trust it': treat as blocked."""
    if cm is None or cm == 0:
        return 0.0
    if cm < 0:
        return max_range_cm
    return min(float(cm), max_range_cm)


def room_along(scan: Sequence[Tuple[float, float]], i: int, half_path_cm: float) -> float:
    """How far the robot can drive toward scan[i] before its body would reach something.

    A reading at angle a (relative to that direction) and distance d is a point d*sin(a)
    to the side of the path and d*cos(a) along it. It's in the way only if it's closer
    to the path's centre line than half_path_cm (half the robot's width + a safety gap);
    then the room ends where it is along the path. Readings 90 degrees or more away
    are beside or behind: not in the way."""
    angle_i, room = scan[i][0], scan[i][1]
    for j, (angle, d) in enumerate(scan):
        rel = math.radians(wrap(angle - angle_i))
        if j == i or abs(rel) >= math.pi / 2:
            continue
        if d * abs(math.sin(rel)) < half_path_cm:
            room = min(room, d * math.cos(rel))
    return room


def choose_direction(scan: Sequence[Tuple[float, float]], min_clear_cm: float,
                     came_from: Optional[float] = None, back_penalty_cm: float = 50.0,
                     back_width_deg: float = 60.0,
                     half_path_cm: Optional[float] = None) -> Optional[float]:
    """scan = [(angle_deg relative to the robot, cm), ...] evenly spaced around the circle.

    Score each direction by how much room it has. With half_path_cm (half the robot's
    width + a safety gap), that's room_along(): the robot's body fits down a corridor.
    Without it, the old rough rule: the smallest distance among it and its two
    neighbours, so a narrow gap scores low (too strict for corridors: 2026-12-09 it
    called a 1.1 m wide corridor with 2.3 m ahead "boxed in").
    Returns the best relative angle, or None if nothing has min_clear_cm of room.

    came_from: the direction (same angles as scan) back where the robot just was.
    Directions within back_width_deg of it score back_penalty_cm less, so the
    robot prefers new ground, but it still goes back if that's the only way out.
    """
    n = len(scan)
    if n == 0:
        return None
    best_angle, best_score = None, -1.0
    for i, (angle, _) in enumerate(scan):
        if half_path_cm is not None:
            score = room_along(scan, i, half_path_cm)
        else:
            score = min(scan[(i - 1) % n][1], scan[i][1], scan[(i + 1) % n][1])
        if score < min_clear_cm:
            continue                      # not enough room: never chosen, penalty or not
        if came_from is not None and abs(wrap(angle - came_from)) <= back_width_deg:
            score -= back_penalty_cm
        # Prefer straight ahead when scores tie (less turning = less drift).
        tie_break = -abs(((angle + 180) % 360) - 180) / 1000.0
        if score + tie_break > best_score:
            best_angle, best_score = angle, score + tie_break
    return best_angle


def wrap(angle_deg: float) -> float:
    """Any angle -> -180..180."""
    return ((angle_deg + 180.0) % 360.0) - 180.0


@dataclass
class Pose:
    """Where the robot thinks it is: x forward at the start, y to the left, heading CCW from start."""
    x: float = 0.0
    y: float = 0.0
    heading: float = 0.0

    def turned(self, deg: float) -> "Pose":
        return Pose(self.x, self.y, wrap(self.heading + deg))

    def moved(self, cm: float) -> "Pose":
        r = math.radians(self.heading)
        return Pose(self.x + cm * math.cos(r), self.y + cm * math.sin(r), self.heading)


def scan_points(pose: Pose, scan: Sequence[Tuple[float, float]], max_range_cm: float) -> List[Tuple[float, float]]:
    """Obstacle points (x, y) in map coordinates. Readings at max range hit nothing, so they're skipped."""
    points = []
    for rel_angle, cm in scan:
        if cm <= 0 or cm >= max_range_cm:
            continue
        r = math.radians(pose.heading + rel_angle)
        points.append((pose.x + cm * math.cos(r), pose.y + cm * math.sin(r)))
    return points


@dataclass
class ExploreMap:
    """Everything one run saw: poses, scans and obstacle points."""
    poses: List[Pose] = field(default_factory=lambda: [Pose()])
    scans: List[dict] = field(default_factory=list)
    points: List[Tuple[float, float]] = field(default_factory=list)

    def add_scan(self, pose: Pose, scan, max_range_cm: float) -> None:
        self.scans.append({"pose": [round(pose.x, 1), round(pose.y, 1), round(pose.heading, 1)],
                           "readings": [[round(a, 1), round(d, 1)] for a, d in scan]})
        self.points.extend(scan_points(pose, scan, max_range_cm))

    def save_json(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps({"note": "dead reckoning: positions are timed guesses and drift",
                                    "poses": [[round(p.x, 1), round(p.y, 1), round(p.heading, 1)] for p in self.poses],
                                    "scans": self.scans}, indent=1), encoding="utf-8")

    def save_png(self, path: Path, cm_per_px: float = 1.0) -> bool:
        """Draw the map: grey dots = obstacles, blue line = path, red = robot now. Needs OpenCV."""
        try:
            import cv2
            import numpy as np
        except ImportError:
            return False
        xs = [p[0] for p in self.points] + [p.x for p in self.poses]
        ys = [p[1] for p in self.points] + [p.y for p in self.poses]
        margin = 40
        min_x, max_x, min_y, max_y = min(xs) - margin, max(xs) + margin, min(ys) - margin, max(ys) + margin
        w = max(200, int((max_y - min_y) / cm_per_px))
        h = max(200, int((max_x - min_x) / cm_per_px))
        img = np.full((h, w, 3), 255, np.uint8)

        def px(x, y):  # map x (forward) points UP, map y (left) points LEFT
            return int((max_y - y) / cm_per_px), int((max_x - x) / cm_per_px)

        for gx in range(int(min_x // 50 * 50), int(max_x) + 1, 50):      # 50 cm grid
            cv2.line(img, px(gx, min_y), px(gx, max_y), (235, 235, 235), 1)
        for gy in range(int(min_y // 50 * 50), int(max_y) + 1, 50):
            cv2.line(img, px(min_x, gy), px(max_x, gy), (235, 235, 235), 1)
        for x, y in self.points:
            cv2.circle(img, px(x, y), 3, (80, 80, 80), -1)
        for a, b in zip(self.poses, self.poses[1:]):
            cv2.line(img, px(a.x, a.y), px(b.x, b.y), (200, 120, 0), 2)
        now = self.poses[-1]
        tip = now.moved(25)
        cv2.circle(img, px(now.x, now.y), 8, (0, 0, 220), -1)
        cv2.line(img, px(now.x, now.y), px(tip.x, tip.y), (0, 0, 220), 2)
        cv2.putText(img, "50 cm grid - rough (timed) positions", (8, h - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (120, 120, 120), 1)
        path.parent.mkdir(parents=True, exist_ok=True)
        return bool(cv2.imwrite(str(path), img))


# ---------------------------------------------------------------------------
# Driving (needs the robot)
# ---------------------------------------------------------------------------

class Stop(Exception):
    """Something says stop: person (PIR lock), critical power, or the link went down."""


class Explorer:
    def __init__(self, link, settings: ExploreSettings,
                 safe_to_move: Callable[[], Optional[str]] = lambda: None,
                 say: Callable[[str], None] = print, imu=None):
        self.link = link
        self.imu = imu                     # robot.imu.BNO055, or None = timed turns
        self.s = settings
        self.safe_to_move = safe_to_move   # returns a reason to stop, or None
        self.say = say
        self.pose = Pose()
        self.map = ExploreMap()

    def _check(self) -> None:
        if self.link.is_locked():
            raise Stop(f"locked ({self.link.lock_reason()})")
        reason = self.safe_to_move()
        if reason:
            raise Stop(reason)

    def distance(self, samples: int = 5) -> float:
        """Median of a few fresh ultrasonic readings (they come 10 times a second)."""
        readings = []
        last_age = None
        deadline = time.monotonic() + 1.5
        while len(readings) < samples and time.monotonic() < deadline:
            cm, age = self.link.distance()
            if cm is not None and age is not None and age < 0.2 and age != last_age:
                readings.append(clean_distance(cm, self.s.max_range_cm))
                last_age = age
            time.sleep(0.1)
        return statistics.median(readings) if readings else 0.0

    def turn(self, deg: float) -> None:
        """Turn on the spot by about deg (CCW positive): by the IMU if there is one, else timed."""
        deg = wrap(deg)
        if abs(deg) < 1:
            return
        self._check()
        if self.imu is not None:
            turned = self._turn_with_imu(deg)
        else:
            self.link.move_for(0, 0, self._wz(deg), abs(deg) / self.s.turn_deg_per_s)
            turned = deg
        self.pose = self.pose.turned(turned)

    def _wz(self, deg: float) -> float:
        return self.s.turn_speed if deg > 0 else -self.s.turn_speed

    def _turn_with_imu(self, deg: float) -> float:
        """Turn until the IMU says we've turned deg. Returns how far it really turned.

        Adds up small changes between readings, so crossing +-180 doesn't confuse it.
        Stops (raises Stop) if a person/power check fails, the IMU stops answering,
        or the turn takes far longer than it should (wheels stuck?)."""
        want = abs(deg) - min(self.s.imu_stop_early_deg, abs(deg) / 2)  # small turns still turn
        time_limit = 2.0 * abs(deg) / self.s.turn_deg_per_s + 1.0
        start = time.monotonic()
        try:
            last = self.imu.yaw()
            total = 0.0
            while abs(total) < want:
                if time.monotonic() - start > time_limit:
                    raise Stop(f"turn of {deg:+.0f} deg took too long (turned {total:+.0f}): wheels stuck?")
                self._check()
                self.link.move(0, 0, self._wz(deg))
                time.sleep(0.03)
                now = self.imu.yaw()
                total += wrap(now - last)
                last = now
            self.link.stop()
            time.sleep(self.s.settle_s)          # let it coast to a stop, then see where it ended
            total += wrap(self.imu.yaw() - last)
        except IMUError as e:
            self.link.stop()
            raise Stop(str(e)) from e
        finally:
            self.link.stop()
        return total

    def scan(self) -> List[Tuple[float, float]]:
        """Full circle of readings; ends facing the way it started.

        Each step aims at an exact heading (start + i * step), so small errors
        in one turn are fixed by the next instead of adding up."""
        step = 360.0 / self.s.scan_steps
        start = self.pose
        readings = []
        for i in range(self.s.scan_steps):
            time.sleep(self.s.settle_s)
            readings.append((wrap(self.pose.heading - start.heading) % 360.0, self.distance()))
            self.turn(wrap(start.heading + (i + 1) * step - self.pose.heading))
        self.map.add_scan(Pose(self.pose.x, self.pose.y, start.heading), readings, self.s.max_range_cm)
        self.scan_heading = start.heading
        return readings

    def step_forward(self) -> float:
        """Drive about step_cm, stopping early near obstacles. Returns the (estimated) cm driven."""
        start = time.monotonic()
        limit = self.s.step_cm / self.s.drive_cm_per_s
        period = 0.1
        try:
            while time.monotonic() - start < limit:
                self._check()
                cm, age = self.link.distance()
                if cm is not None and 0 < cm < self.s.stop_cm and age is not None and age < 0.3:
                    self.say(f"  obstacle at {cm} cm: stopping")
                    break
                self.link.move(self.s.drive_speed, 0, 0)
                time.sleep(period)
        finally:
            self.link.stop()
        driven = (time.monotonic() - start) * self.s.drive_cm_per_s
        self.pose = self.pose.moved(driven)
        self.map.poses.append(self.pose)
        return driven

    def run(self, rounds: int) -> str:
        """Scan -> choose -> turn -> step, `rounds` times. Returns why it ended."""
        try:
            came_from_heading = None          # map heading pointing back where it just was
            for r in range(1, rounds + 1):
                self.say(f"round {r}/{rounds}: scanning...")
                scan = self.scan()
                open_dirs = sum(1 for _, d in scan if d >= self.s.min_clear_cm)
                came_from = None if came_from_heading is None else wrap(came_from_heading - self.scan_heading)
                choice = choose_direction(scan, self.s.min_clear_cm, came_from=came_from,
                                          back_penalty_cm=self.s.back_penalty_cm,
                                          half_path_cm=self.s.robot_width_cm / 2 + self.s.side_margin_cm)
                if choice is None:
                    self.say("  boxed in: no direction has enough room")
                    return "boxed_in"
                self.say(f"  {open_dirs}/{len(scan)} directions open; going {wrap(choice):+.0f} deg")
                self.turn(wrap(self.scan_heading + choice - self.pose.heading))
                driven = self.step_forward()
                if driven > 5:
                    came_from_heading = wrap(self.pose.heading + 180)
                self.say(f"  drove about {driven:.0f} cm; now at x {self.pose.x:.0f}, y {self.pose.y:.0f} cm")
            return "done"
        except Stop as e:
            self.link.stop()
            self.say(f"STOPPED: {e}")
            return "stopped"
