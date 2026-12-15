"""Named arm poses, saved in pi/arm_poses.yaml.

A pose is 5 angles in this order: base, shoulder, upper arm, wrist, claw.
Teach them with the robot console: move the joints with "joint" or "nudge",
then "pose save <name>".
"""
from pathlib import Path
from typing import Dict, List

import yaml

from robot.config import PI_DIR

POSES_FILE = PI_DIR / "arm_poses.yaml"
HEADER = (
    "# Arm poses: [base, shoulder, upper arm, wrist, claw] in degrees.\n"
    "# Taught with the robot console (python main.py): joint / nudge, then: pose save <name>\n"
    "# 'park' must match ARM_START in esp32/robot_body/config.h (where the arm is when it wakes up limp).\n"
)
DEFAULT_POSES = {"rest": [90, 90, 90, 90, 90]}


def load_poses(path: Path = POSES_FILE) -> Dict[str, List[int]]:
    if not path.exists():
        return dict(DEFAULT_POSES)
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    poses = {}
    for name, angles in data.items():
        if isinstance(angles, list) and len(angles) == 5:
            poses[str(name)] = [int(a) for a in angles]
    return poses or dict(DEFAULT_POSES)


def save_pose(name: str, angles, path: Path = POSES_FILE) -> None:
    name = name.strip().lower()
    if not name.replace("_", "").isalnum():
        raise ValueError("pose names can only use letters, numbers and _")
    angles = [int(round(a)) for a in angles]
    if len(angles) != 5 or not all(0 <= a <= 180 for a in angles):
        raise ValueError("a pose needs 5 angles between 0 and 180")
    poses = load_poses(path)
    poses[name] = angles
    lines = [HEADER] + [f"{n}: [{', '.join(str(a) for a in p)}]\n" for n, p in poses.items()]
    path.write_text("".join(lines), encoding="utf-8")
