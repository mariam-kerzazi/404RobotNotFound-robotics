"""The arm, at the level the rest of the Pi code thinks about it: poses and sanitizing.

The ESP32 does the smooth motion and the safety lock. This file adds:
- joint names (base, shoulder, upper, wrist, claw)
- saved poses (arm_poses.yaml) and teaching them
- the sanitize routine: reach -> arm light on with a slow wrist sweep -> light off -> rest

Safety: if the ESP32 locks (the PIR saw someone) at any point, it has already
frozen the arm and turned the lights off by itself. sanitize() notices, stops,
and reports "person"; it never turns the light back on.
"""
import logging
import time
from typing import List, Optional

from robot import protocol
from robot.arm_poses import load_poses, save_pose

log = logging.getLogger(__name__)

JOINTS = protocol.ARM_JOINTS  # ("base", "shoulder", "upper", "wrist", "claw")


def joint_index(name: str) -> int:
    """'shoulder' or '1' -> 1."""
    name = name.strip().lower()
    if name.isdigit() and int(name) < len(JOINTS):
        return int(name)
    if name in JOINTS:
        return JOINTS.index(name)
    raise ValueError(f"unknown joint {name!r}; use {', '.join(JOINTS)} (or 0-4)")


class Arm:
    def __init__(self, link):
        self.link = link
        self.poses = load_poses()

    # ---------------------------------------------------------------- state

    def angles(self) -> List[int]:
        """Where the arm is: after the last finished move, else the rest pose (where it starts)."""
        a = self.link.arm_angles()
        return list(a) if a is not None else list(self.poses.get("rest", [90] * 5))

    # ---------------------------------------------------------------- moves

    def _finish(self, timeout: float) -> bool:
        """Wait for the move; True only if it ended and nothing was refused or locked."""
        done = self.link.wait_arm(timeout)
        if self.link.last_error:
            log.warning("Arm move refused: %s", self.link.last_error)
            return False
        if self.link.is_locked():
            log.warning("Arm stopped: ESP32 locked (%s)", self.link.lock_reason())
            return False
        return done

    def go(self, angles, ms: int = 0, timeout: float = 15.0) -> bool:
        self.link.last_error = None
        self.link.arm_move(angles, ms)
        return self._finish(timeout)

    def joint(self, joint: int, angle: float, ms: int = 0, timeout: float = 15.0) -> bool:
        self.link.last_error = None
        self.link.arm_joint(joint, angle, ms)
        return self._finish(timeout)

    def nudge(self, joint: int, delta: float) -> bool:
        target = max(0, min(180, self.angles()[joint] + delta))
        return self.joint(joint, target)

    def pose(self, name: str, ms: int = 0) -> bool:
        if name not in self.poses:
            raise ValueError(f"no pose called {name!r}; saved: {', '.join(self.poses)}")
        return self.go(self.poses[name], ms)

    def save(self, name: str) -> List[int]:
        angles = self.angles()
        save_pose(name, angles)
        self.poses = load_poses()
        return angles

    # ---------------------------------------------------------------- sanitize

    def sanitize(self, seconds: float = 5.0, level: int = 255, sweep_deg: float = 15,
                 reach_pose: str = "reach", on_step=print) -> str:
        """Reach over the item, light it while slowly sweeping the wrist, then go back to rest.

        Returns "done", "person" (the ESP32 locked: everything already off and frozen),
        "refused" or "no_pose".
        """
        if reach_pose not in self.poses:
            return "no_pose"
        if self.link.is_locked():
            return "person" if self.link.lock_reason() == "person" else "refused"

        on_step(f"reaching ({reach_pose})...")
        if not self.pose(reach_pose, ms=2000):
            return self._abort()

        on_step(f"arm light ON for {seconds:.0f} s, sweeping the wrist...")
        self.link.last_error = None
        self.link.arm_light(level)
        time.sleep(0.2)
        if self.link.last_error or self.link.is_locked():
            return self._abort()

        wrist = JOINTS.index("wrist")
        centre = self.poses[reach_pose][wrist]
        end = time.monotonic() + seconds
        direction = 1
        while time.monotonic() < end:
            target = max(0, min(180, centre + direction * sweep_deg))
            if not self.joint(wrist, target, ms=1500):
                return self._abort()
            direction = -direction

        self.link.arm_light(0)
        on_step("arm light OFF, back to rest...")
        if not self.pose("rest", ms=2000):
            return self._abort()
        return "done"

    def _abort(self) -> str:
        # The ESP32 already turned the lights off if it locked; make sure anyway.
        try:
            self.link.arm_light(0)
        except Exception:  # the link may be gone; the ESP32 is safe on its own
            pass
        if self.link.is_locked() and self.link.lock_reason() == "person":
            return "person"
        return "refused"
