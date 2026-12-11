"""The simulated room: straight walls (line segments), round items (bottles, cups) and
soft obstacles (a backpack or cloth bag: the ultrasonic gets no echo off it, the camera sees it).

Same directions as robot/explore.py: x = forward from where the robot starts,
y = to its LEFT, angles in degrees counter-clockwise. Distances in cm.
"""
import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

Point = Tuple[float, float]


@dataclass
class Item:
    x: float
    y: float
    radius: float = 3.5        # a 20 oz bottle is about 7 cm across
    label: str = "bottle"


@dataclass
class SoftObstacle:
    """Something big and soft on the floor (a bag): the ultrasonic does NOT see it (cloth and
    plastic swallow the echo, floor test 2026-12-10), the fake camera does, and the robot
    bumps into it like into a wall."""
    x: float
    y: float
    radius: float = 15.0       # a backpack is about 30 cm across
    label: str = "backpack"


@dataclass
class Room:
    walls: List[Tuple[Point, Point]] = field(default_factory=list)
    items: List[Item] = field(default_factory=list)
    obstacles: List[SoftObstacle] = field(default_factory=list)   # not in ray(): no echo

    def add_box(self, x0: float, y0: float, x1: float, y1: float) -> None:
        """Four walls around the rectangle x0..x1, y0..y1 (a room, or a box inside one)."""
        corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        for a, b in zip(corners, corners[1:] + corners[:1]):
            self.walls.append((a, b))

    def ray(self, x: float, y: float, heading_deg: float, max_cm: float = 1000.0,
            hit_items: bool = True) -> float:
        """How far a straight line from (x, y) going heading_deg travels before it hits something."""
        dx, dy = math.cos(math.radians(heading_deg)), math.sin(math.radians(heading_deg))
        best = max_cm
        for a, b in self.walls:
            d = _ray_segment(x, y, dx, dy, a, b)
            if d is not None and d < best:
                best = d
        if hit_items:
            for it in self.items:
                d = _ray_circle(x, y, dx, dy, it.x, it.y, it.radius)
                if d is not None and d < best:
                    best = d
        return best

    def touches(self, outline: List[Point]) -> bool:
        """True if the closed shape `outline` (the robot's corners) overlaps a wall or an item."""
        edges = list(zip(outline, outline[1:] + outline[:1]))
        for a, b in edges:
            for w0, w1 in self.walls:
                if _segments_cross(a, b, w0, w1):
                    return True
            for it in self.items + self.obstacles:
                if _point_segment_distance((it.x, it.y), a, b) < it.radius:
                    return True
        for it in self.items + self.obstacles:   # an item completely under the robot
            if _inside(outline, (it.x, it.y)):
                return True
        return False


# ---------------------------------------------------------------------------
# Rooms to try. The robot starts at (0, 0) facing +x.
# ---------------------------------------------------------------------------

def home_corridor() -> Room:
    """The home test spot: about 1.1 m wide and 2.7 m long, bottle by the doors at the far end."""
    room = Room()
    room.add_box(-40, -55, 230, 55)
    room.items.append(Item(200, 0))
    return room


def open_room(width: float = 300, length: float = 400, items: Optional[List[Item]] = None) -> Room:
    """A plain rectangle with the robot near one end, in the middle."""
    room = Room()
    room.add_box(-40, -width / 2, length - 40, width / 2)
    room.items.extend(items if items is not None else [Item(250, 60), Item(120, -90, 4.0, "cup")])
    return room


# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------

def _cross(ax: float, ay: float, bx: float, by: float) -> float:
    return ax * by - ay * bx


def _ray_segment(x, y, dx, dy, a: Point, b: Point) -> Optional[float]:
    ex, ey = b[0] - a[0], b[1] - a[1]
    den = _cross(dx, dy, ex, ey)
    if abs(den) < 1e-12:
        return None                      # parallel
    t = _cross(a[0] - x, a[1] - y, ex, ey) / den   # along the ray
    u = _cross(a[0] - x, a[1] - y, dx, dy) / den   # along the wall, 0..1
    if t >= 0 and 0 <= u <= 1:
        return t
    return None


def _ray_circle(x, y, dx, dy, cx, cy, r) -> Optional[float]:
    fx, fy = x - cx, y - cy
    b = fx * dx + fy * dy
    c = fx * fx + fy * fy - r * r
    disc = b * b - c
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    if t >= 0:
        return t
    return 0.0 if c <= 0 else None       # starting inside the circle


def _segments_cross(p1: Point, p2: Point, q1: Point, q2: Point) -> bool:
    def side(a, b, c):
        return _cross(b[0] - a[0], b[1] - a[1], c[0] - a[0], c[1] - a[1])
    d1, d2 = side(q1, q2, p1), side(q1, q2, p2)
    d3, d4 = side(p1, p2, q1), side(p1, p2, q2)
    return (d1 > 0) != (d2 > 0) and (d3 > 0) != (d4 > 0)


def _point_segment_distance(p: Point, a: Point, b: Point) -> float:
    ex, ey = b[0] - a[0], b[1] - a[1]
    length2 = ex * ex + ey * ey
    t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ex + (p[1] - a[1]) * ey) / length2))
    return math.hypot(p[0] - a[0] - t * ex, p[1] - a[1] - t * ey)


def _inside(outline: List[Point], p: Point) -> bool:
    inside = False
    for (x0, y0), (x1, y1) in zip(outline, outline[1:] + outline[:1]):
        if (y0 > p[1]) != (y1 > p[1]) and p[0] < x0 + (p[1] - y0) * (x1 - x0) / (y1 - y0):
            inside = not inside
    return inside
