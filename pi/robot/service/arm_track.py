"""What the arm was told to do, for the feed (design §12: the 3D arm follows the commanded angles).

The servos don't report back. The ESP32 only says ARMDONE <angles> when a move ends, so a
feed built from ARMDONE alone would show each move after it was over. ArmTracker records
each ARM command as it is sent, with the move's duration worked out the ESP32's own way
(esp32/robot_body/arm.cpp), so the panel can play the move while the real arm makes it.

    arm = ArmTracker(link)
    arm.move((170, 50, 20, 90, 90), ms=0)   # sends ARM, remembers the target and duration
    arm.feed()                              # {"angles", "moving", "move_ms", "pose", ...}

Use it for every arm move the robot program makes (missions). Moves made by other
programs (test scripts) never happen while robotd.py holds the port.
"""
import threading
import time
from typing import Callable, List, Optional, Sequence, Tuple

JOINTS = ("base", "shoulder", "upper", "wrist", "claw")

# esp32/robot_body/config.h
ARM_START = (170, 70, 20, 90, 90)      # where the ESP32 thinks the arm is after it starts: park
ARM_MIN_DEG = (10, 60, 10, 10, 10)   # shoulder: below 60 the arm reaches the webcam and ESP32 cables
ARM_MAX_DEG = (170, 170, 170, 170, 170)
ARM_MAX_DEG_PER_S = 60
# With the base turned to the side the shoulder may lean back further. The ESP32 does such a move
# in two parts: base first, then the shoulder (and the shoulder up first on the way out).
BASE, SHOULDER = 0, 1
ARM_BASE_SIDE_DEG = 165
ARM_SHOULDER_SIDE_MIN_DEG = 50
# Fallback only: pi/arm_poses.yaml is the source (re-taught 2026-12-12 for the re-mounted webcam).
# A much older park (170, 90, 20, 90, 90) folds the claw onto the front ultrasonic: never use it.
SAFE_PARK = (170, 70, 20, 90, 90)
NO_DONE_GRACE_MS = 1500    # no ARMDONE this long after a move should have ended = refused
EASE_PEAK = 1.6             # arm.cpp: the eased move peaks at about 1.6x the average speed


def clamp_joint(j: int, deg: float) -> float:
    return min(max(float(deg), ARM_MIN_DEG[j]), ARM_MAX_DEG[j])


def clamp_pose(angles: Sequence[float]) -> Tuple[float, ...]:
    """All 5 joints inside their limits. Only a sideways arm may lean its shoulder below 60."""
    pose = [clamp_joint(j, a) for j, a in enumerate(angles)]
    if pose[BASE] >= ARM_BASE_SIDE_DEG:
        pose[SHOULDER] = min(max(float(angles[SHOULDER]), ARM_SHOULDER_SIDE_MIN_DEG), ARM_MAX_DEG[SHOULDER])
    return tuple(pose)


def move_parts(start: Sequence[float], target: Sequence[float],
               requested_ms: int = 0) -> List[Tuple[Tuple[float, ...], int]]:
    """The one or two parts the ESP32 does a move in: [(where it ends, ms), ...]."""
    target = clamp_pose(target)
    normal_min = float(ARM_MIN_DEG[SHOULDER])
    first = None
    if start[SHOULDER] < normal_min and target[BASE] < ARM_BASE_SIDE_DEG:
        first = list(start)                  # leaving the side: only the shoulder comes up first
    elif target[SHOULDER] < normal_min and start[BASE] < ARM_BASE_SIDE_DEG:
        first = list(target)                 # going to the side: the shoulder waits at 60
    if first is None:
        return [(target, part_ms(start, target, requested_ms))]
    first[SHOULDER] = normal_min
    first = tuple(first)
    return [(first, part_ms(start, first, requested_ms)), (target, part_ms(first, target))]


def move_ms(start: Sequence[float], target: Sequence[float], requested_ms: int = 0) -> int:
    """How long the ESP32 takes for the whole move (arm.cpp armMoveTo)."""
    return sum(ms for _, ms in move_parts(start, target, requested_ms))


def part_ms(start: Sequence[float], target: Sequence[float], requested_ms: int = 0) -> int:
    """How long one part takes (arm.cpp startPart)."""
    biggest = max(abs(t - s) for s, t in zip(start, target))
    min_ms = int(biggest / ARM_MAX_DEG_PER_S * 1000.0 * EASE_PEAK)
    return max(requested_ms, min_ms, 1)


def eased(t: float) -> float:
    """arm.cpp's curve: slow -> fast -> slow, t from 0 to 1."""
    import math
    t = min(max(t, 0.0), 1.0)
    return 0.5 - 0.5 * math.cos(math.pi * t)


class ArmTracker:
    def __init__(self, link, poses: Optional[dict] = None, clock: Callable[[], float] = time.monotonic):
        self.link = link
        self.poses = poses or {}
        self._clock = clock
        self._lock = threading.Lock()
        self._start: Tuple[float, ...] = ARM_START       # where the ESP32 thinks the arm is at boot
        self._target: Optional[Tuple[float, ...]] = None
        self._started = 0.0
        self._ms = 0
        self._parts: List[Tuple[Tuple[float, ...], int]] = []
        self._done_seen: Optional[Tuple[int, ...]] = None
        self._arrived = False

    def _now_angles(self, now: float) -> Tuple[float, ...]:
        """Where the arm is right now, by the ESP32's own curve."""
        if self._target is None:
            return self._start
        elapsed_ms = (now - self._started) * 1000.0
        start = self._start
        for goal, ms in self._parts:
            if elapsed_ms < ms:
                e = eased(elapsed_ms / ms)
                return tuple(s + (g - s) * e for s, g in zip(start, goal))
            elapsed_ms -= ms
            start = goal
        return self._target

    def move(self, angles: Sequence[float], ms: int = 0) -> int:
        """Send ARM and remember it. Returns the move's duration in ms."""
        target = clamp_pose(angles)
        with self._lock:
            now = self._clock()
            start = self._now_angles(now)
            self._parts = move_parts(start, target, ms)
            duration = sum(part for _, part in self._parts)
            self.link.arm_move([int(round(a)) for a in target], ms)
            self._start, self._target, self._started, self._ms = start, target, now, duration
            self._done_seen = self.link.arm_angles()
            self._arrived = False
        return duration

    def feed(self) -> dict:
        done = self.link.arm_angles()           # angles from the last ARMDONE, or None
        with self._lock:
            now = self._clock()
            if self._target is not None:
                target = tuple(int(round(a)) for a in self._target)
                elapsed_ms = (now - self._started) * 1000.0
                new_done = done is not None and done != self._done_seen
                if new_done and tuple(done) != target:
                    # Ended early somewhere else (ARMSTOP, a lock): snap to where it stopped.
                    self._start, self._target = tuple(float(a) for a in done), None
                elif new_done:
                    self._arrived = True               # may come early (fake ESP32): wait out the time
                if self._target is not None and self._arrived and elapsed_ms >= self._ms:
                    self._start, self._target = self._target, None      # arrived
                elif self._target is not None and not self._arrived and elapsed_ms >= self._ms + NO_DONE_GRACE_MS:
                    # No ARMDONE: the ESP32 refused the move (ERR locked). It never moved.
                    self._target = None
                    if done is not None:
                        self._start = tuple(float(a) for a in done)
                if new_done:
                    self._done_seen = done
            if self._target is None:
                if done is None and self._start == ARM_START and not self._started:
                    return {"angles": None, "moving": None, "move_ms": None, "pose": None,
                            "source": "commanded"}
                angles = tuple(int(round(a)) for a in (done if done is not None else self._start))
                moving, ms = False, None
            else:
                angles = tuple(int(round(a)) for a in self._target)
                moving, ms = True, self._ms
        pose = next((name for name, p in self.poses.items() if tuple(p) == angles), None)
        return {"angles": dict(zip(JOINTS, angles)), "moving": moving, "move_ms": ms,
                "pose": pose, "source": "commanded"}


def load_arm_poses() -> dict:
    """Named poses from pi/arm_poses.yaml; 'park' falls back to SAFE_PARK."""
    try:
        from robot.arm_poses import load_poses
        poses = dict(load_poses())
    except Exception:
        poses = {}
    poses.setdefault("park", list(SAFE_PARK))
    return poses
