"""How much of the floor did the robot really pass over? (Simulator only: it knows the true path.)

The floor is cut into cell_cm squares. A square counts as cleaned when the robot's body
(a circle of radius_cm around its centre, a bit smaller than the 22 x 30 cm body) passed
over it. Squares inside items (bottles, cups) don't count: nothing can clean under them.
"""
import math
from typing import List, Tuple

from sim.world import Room


def coverage_percent(room: Room, path: List[Tuple[float, float]], radius_cm: float = 11.0,
                     cell_cm: float = 5.0) -> float:
    xs = [p[0] for w in room.walls for p in w]
    ys = [p[1] for w in room.walls for p in w]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    nx, ny = int((x1 - x0) / cell_cm), int((y1 - y0) / cell_cm)

    def centre(i, j):
        return x0 + (i + 0.5) * cell_cm, y0 + (j + 0.5) * cell_cm

    floor = set()
    for i in range(nx):
        for j in range(ny):
            cx, cy = centre(i, j)
            if all(math.hypot(cx - it.x, cy - it.y) > it.radius for it in room.items):
                floor.add((i, j))
    cleaned = set()
    reach = int(math.ceil(radius_cm / cell_cm))
    for px, py in path:          # every path point marks the squares within radius_cm of it
        pi, pj = int((px - x0) / cell_cm), int((py - y0) / cell_cm)
        for i in range(pi - reach, pi + reach + 1):
            for j in range(pj - reach, pj + reach + 1):
                if (i, j) in floor:
                    cx, cy = centre(i, j)
                    if math.hypot(cx - px, cy - py) <= radius_cm:
                        cleaned.add((i, j))
    return 100.0 * len(cleaned) / max(1, len(floor))
