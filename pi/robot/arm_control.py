"""The arm, at the level the rest of the Pi code thinks about it: joints and poses.

The ESP32 does the smooth motion and the safety lock. This file adds:
- joint names (base, shoulder, upper, wrist, claw)
- saved poses (arm_poses.yaml) and teaching them

The sanitize routine (the U around the bottle) is in robot/sanitize.py.
"""
import logging
from typing import List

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
        """Where the arm is: after the last finished move, else park (where it starts)."""
        a = self.link.arm_angles()
        return list(a) if a is not None else list(self.poses.get("park", [170, 70, 20, 90, 90]))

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
