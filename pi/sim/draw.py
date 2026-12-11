"""Draw a simulated run: the real room, where the robot really went, and where it THOUGHT it went.

black       = walls            blue circles = bottles/cups
green line  = true path        orange line  = the path the robot believes (dead reckoning)
grey dots   = the robot's own map (ultrasonic readings, placed where it thought it was)
red box     = the robot at the end
Up in the picture = forward from the start (+x); left = left (+y). 50 cm grid.
"""
from pathlib import Path
from typing import List, Tuple

from sim.robot import SimRobot


def save_png(path: Path, bot: SimRobot, believed: List[Tuple[float, float]],
             map_points: List[Tuple[float, float]], title: str = "", cm_per_px: float = 0.5) -> bool:
    try:
        import cv2
        import numpy as np
    except ImportError:
        return False
    xs = [p[0] for w in bot.room.walls for p in w] + [p[0] for p in bot.path]
    ys = [p[1] for w in bot.room.walls for p in w] + [p[1] for p in bot.path]
    margin = 30
    min_x, max_x = min(xs) - margin, max(xs) + margin
    min_y, max_y = min(ys) - margin, max(ys) + margin
    w = int((max_y - min_y) / cm_per_px)
    h = int((max_x - min_x) / cm_per_px) + 30
    img = np.full((h, w, 3), 255, np.uint8)

    def px(x, y):
        return int((max_y - y) / cm_per_px), int((max_x - x) / cm_per_px)

    for gx in range(int(min_x // 50 * 50), int(max_x) + 1, 50):
        cv2.line(img, px(gx, min_y), px(gx, max_y), (235, 235, 235), 1)
    for gy in range(int(min_y // 50 * 50), int(max_y) + 1, 50):
        cv2.line(img, px(min_x, gy), px(max_x, gy), (235, 235, 235), 1)
    for a, b in bot.room.walls:
        cv2.line(img, px(*a), px(*b), (0, 0, 0), 2)
    for it in bot.room.items:
        cv2.circle(img, px(it.x, it.y), max(2, int(it.radius / cm_per_px)), (200, 80, 0), -1)
    for x, y in map_points:
        cv2.circle(img, px(x, y), 2, (150, 150, 150), -1)
    for a, b in zip(believed, believed[1:]):
        cv2.line(img, px(*a), px(*b), (0, 140, 255), 2)
    for a, b in zip(bot.path, bot.path[1:]):
        cv2.line(img, px(*a), px(*b), (0, 170, 0), 2)
    corners = [px(*c) for c in bot.outline()]
    cv2.polylines(img, [np.array(corners, np.int32)], True, (0, 0, 220), 2)
    cv2.putText(img, title or "green = real path, orange = what the robot thinks, 50 cm grid",
                (6, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (80, 80, 80), 1)
    path.parent.mkdir(parents=True, exist_ok=True)
    return bool(cv2.imwrite(str(path), img))
