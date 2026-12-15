"""Coverage: drive over a whole area in back-and-forth rows (a "lawnmower" pattern), light bar on.

No lidar and no side sensors: only the front ultrasonic, the IMU (for exact headings) and
timed driving. How it works:

1. Find a side wall: look left and right, turn toward the side with LESS room and drive to
   that wall. The first row then runs along it (that's the edge of the area cleaned).
2. Rows: drive straight until the wall ahead is wall_cm away (or the row is max_row_cm long),
   turn 90 degrees toward the uncleaned side, move over one lane (lane_cm), turn another 90 and
   drive back. Every heading is an exact multiple of 90 from the start, measured by the IMU,
   so small turn errors don't add up.
   A row is driven in pieces: measure the room ahead, drive at most that far (+ a little),
   measure again. So a long row goes on past the ultrasonic's 3 m range, and a reading off
   something at the edge of its cone (a bottle beside the path) only shortens one piece.
3. A cup or bottle in the path (on_row_step says "item", from the camera): it's noted in
   items (for the sanitize step), then the robot goes around it: sideways around_cm toward
   the uncleaned side, ahead pass_cm, back again, and the row goes on.
   A big obstacle close ahead (on_row_step says "obstacle": a bag, chair, pet... from the
   camera; robot/vision.py obstacle_in_path) is treated as a WALL: the ultrasonic can't hear
   a cloth or plastic bag, so the camera stops the robot instead. Moves with the item camera
   off (lane hops, going around, to the start corner) still ask see_obstacle().
4. Stop when there's no room for another lane, after max_rows rows, or after max_minutes.

The light bar (LIGHT, under the robot) is on for the whole run and always off at the end,
also when something stops it (person, power, error).

Angles: 0 = the way the robot faced when it started, counter-clockwise positive (as in
robot/explore.py). Distances in cm.
"""
import logging
import math
import time
from dataclasses import dataclass
from typing import Callable, List, Optional, Tuple

from robot.explore import Explorer, Stop, wrap

log = logging.getLogger(__name__)


def item_sideways_cm(offset: float, distance_cm: float, half_fov_deg: float,
                     camera_right_cm: float, camera_yaw_deg: float) -> float:
    """How far left (+) or right (-) of the robot's centre line an item is, from where it
    shows up in the picture (offset -1..1) and how far from the camera's LENS it is (so add
    camera_back_cm to an ultrasonic distance). The inverse of
    robot.approach.wanted_offset(): a camera right of centre and turned a little."""
    deg = -offset * half_fov_deg + camera_yaw_deg
    return distance_cm * math.tan(math.radians(deg)) - camera_right_cm


def in_path(offset: float, distance_cm: float, approach_settings, max_ahead_cm: float = 40.0,
            half_width_cm: float = 19.0) -> bool:
    """True when a cup/bottle seen by the camera is in the robot's way: no further than
    max_ahead_cm, and closer to the centre line than half_width_cm (half the 22 cm robot plus
    a margin, so a turn next to it doesn't brush it either)."""
    a = approach_settings
    if distance_cm > max_ahead_cm:
        return False
    side = item_sideways_cm(offset, distance_cm + a.camera_back_cm, a.half_fov_deg, a.camera_right_cm, a.camera_yaw_deg)
    return abs(side) <= half_width_cm


@dataclass
class CoverageSettings:
    lane_cm: float = 20.0          # how far apart the rows are (a bit less than the 22 cm robot: overlap)
    wall_cm: float = 25.0          # end a row when the wall ahead is this close (ultrasonic): room to turn
    side_wall_cm: float = 15.0     # moving over a lane: keep this far from the side wall (no turn-around there)
    max_row_cm: float = 500.0      # never drive further than this in one row
    overrun_cm: float = 20.0       # a row may be this much longer than the room measured at its start
    around_cm: float = 50.0        # going around an item: this far sideways...
    pass_cm: float = 85.0          # ...and this far ahead (camera sees it up to ~40 cm off + the robot)
    back_off_cm: float = 40.0      # sideways blocked at a row's end: back up this far, look again
    max_rows: int = 30
    max_minutes: float = 15.0
    light_level: int = 255         # light bar brightness while cleaning (0 = leave it off)

    @classmethod
    def from_config(cls, config: dict) -> "CoverageSettings":
        c = dict(config.get("coverage", {}))
        c.setdefault("light_level", config.get("lights", {}).get("on_level", 255))
        return cls(**{k: type(getattr(cls(), k))(v) for k, v in c.items() if hasattr(cls(), k)})


class Coverage:
    def __init__(self, explorer: Explorer, settings: CoverageSettings,
                 say: Callable[[str], None] = print,
                 on_row_step: Optional[Callable[[], Optional[str]]] = None,
                 pause_reasons: Tuple[str, ...] = (),
                 see_obstacle: Optional[Callable[[], bool]] = None):
        self.ex = explorer           # its turn(), distance(), pose, map and safety checks
        self.link = explorer.link
        self.s = settings
        self.say = say
        # Called about 10 times a second while driving. Return None to go on, "item" when the
        # camera sees a cup or bottle in the path close ahead (the robot goes around it, and
        # it's noted in items), "obstacle" for something big close ahead (a bag: ends the row
        # piece like a wall), or any other reason to end the whole run.
        self.on_row_step = on_row_step
        # Called instead of on_row_step on moves that don't look for items (look=False):
        # True = a big obstacle close ahead, stop as at a wall. Optional.
        self.see_obstacle = see_obstacle
        self.obstacle_stops = 0      # how often the camera stopped a move for an obstacle
        # on_row_step reasons that PAUSE the run instead of ending it (the mission runner uses
        # "bottle": go and sanitize it, then resume()). The light bar stays on, and resume()
        # carries on with the same row from wherever the robot is then.
        self.pause_reasons = pause_reasons
        self.started = False         # side wall + back corner done; the rows have begun
        self.side = 1                # +1: lanes move left (+y), -1: right
        self.row_heading = 0.0
        self.next_step = "row"       # what resume() does first: "row" or "lane"
        self._deadline = 0.0
        self.rows_done = 0
        self.items: List[Tuple[float, float]] = []   # where items were seen (map x, y; rough)
        self.found: Optional[str] = None

    # ------------------------------------------------------------------ moves

    def face(self, heading: float) -> None:
        """Turn to an absolute heading (degrees from the start direction)."""
        self.ex.turn(wrap(heading - self.ex.pose.heading))

    def drive_until_wall(self, max_cm: float, look: bool = True,
                         stop_cm: Optional[float] = None) -> Tuple[float, str]:
        """Drive straight until the wall ahead is wall_cm away, max_cm is reached, or
        on_row_step says stop (only when look is True; with look False only see_obstacle is
        asked). Returns (cm driven, why it stopped: "wall", "length" or on_row_step's reason,
        like "item"). A big obstacle the camera sees counts as "wall", so every caller turns
        away from it as from a wall."""
        stop_cm = self.s.wall_cm if stop_cm is None else stop_cm   # how close a wall may get
        speed = self.ex.s.drive_cm_per_s
        limit = max_cm / speed
        start = time.monotonic()
        start_pose = self.ex.pose
        why = "length"
        try:
            while time.monotonic() - start < limit:
                # Keep the pose current while driving: on_row_step places items by it, and
                # the panel's map draws it.
                self.ex.pose = start_pose.moved((time.monotonic() - start) * speed)
                self.ex._check()
                cm, age = self.link.distance()
                if cm is not None and 0 < cm <= stop_cm and age is not None and age < 0.3:
                    why = "wall"
                    # Something close ahead. If it's the cup/bottle we're looking for, go to it
                    # instead of turning away (the ultrasonic can't tell a bottle from a wall).
                    if look and self.on_row_step is not None:
                        reason = self.on_row_step()
                        if reason and reason != "obstacle":
                            why = reason
                    break
                reason = None
                if look and self.on_row_step is not None:
                    reason = self.on_row_step()
                elif not look and self.see_obstacle is not None and self.see_obstacle():
                    reason = "obstacle"
                if reason == "obstacle":
                    # The ultrasonic doesn't hear it (a bag), but it's there: same as a wall.
                    self.obstacle_stops += 1
                    self.say("something big in the way (camera): stopping as at a wall")
                    why = "wall"
                    break
                if reason:
                    why = reason
                    break
                self.link.move(self.ex.s.drive_speed, 0, 0)
                time.sleep(0.1)
        finally:
            self.link.stop()
        driven = (time.monotonic() - start) * speed
        self.ex.pose = start_pose.moved(driven)
        self.ex.map.poses.append(self.ex.pose)
        return driven, why

    def room_toward(self, heading: float) -> float:
        """Turn to heading and measure the room ahead (ultrasonic median)."""
        self.face(heading)
        time.sleep(self.ex.s.settle_s)
        return self.ex.distance()

    @property
    def items_seen(self) -> int:
        return len(self.items)

    def note_item(self) -> None:
        """Remember where an item was seen (about 30 cm ahead). The same item seen again from
        the next row counts once."""
        p = self.ex.pose.moved(30)
        for x, y in self.items:
            if (x - p.x) ** 2 + (y - p.y) ** 2 < 70 ** 2:
                return
        self.items.append((p.x, p.y))
        self.say(f"item {len(self.items)} at about x {p.x:.0f}, y {p.y:.0f}")

    def go_around(self, heading: float, side: int) -> bool:
        """Go around an item ahead: a step sideways toward the uncleaned side (side: +1 = left
        of the start direction, -1 = right), past it, and back.
        The camera is off on these moves (it would see the same item again); the ultrasonic
        still stops each one at a wall. Returns False when there's no room to get around."""
        if self.room_toward(90 * side) < self.s.around_cm + self.s.side_wall_cm:
            return False
        moved, _ = self.drive_until_wall(self.s.around_cm, look=False, stop_cm=self.s.side_wall_cm)
        if moved < self.s.around_cm * 0.8:
            return False
        self.face(heading)
        self.drive_until_wall(self.s.pass_cm, look=False)
        self.face(-90 * side)
        self.drive_until_wall(moved, look=False, stop_cm=self.s.side_wall_cm)
        self.face(heading)
        return True

    def drive_row(self, heading: float, side: int) -> Tuple[float, str]:
        """One whole row: drive in pieces until the wall, going around items on the way.
        Returns (cm driven, "wall", "length" (max_row_cm reached) or on_row_step's reason)."""
        total = 0.0
        while True:
            ahead = self.room_toward(heading)
            if ahead <= self.s.wall_cm + 5:
                return total, "wall"
            piece = min(self.s.max_row_cm - total, ahead - self.s.wall_cm + self.s.overrun_cm)
            driven, why = self.drive_until_wall(piece)
            total += driven
            if why == "item":
                self.note_item()
                if not self.go_around(heading, side):
                    self.say("no room to get around the item: row ends here")
                    return total, "wall"
                continue
            if why != "length":
                return total, why
            if total >= self.s.max_row_cm - 1:
                return total, "length"
            # Drove the whole piece by the clock: measure again and go on. (A robot stuck on
            # something the ultrasonic can't see still stops at max_row_cm; the IMU turn after
            # the row then says "wheels stuck?" and stops everything.)

    # ------------------------------------------------------------------ the run

    def _light(self, level: int) -> None:
        try:
            self.link.light(level)
        except Exception as e:          # the light must never stop a cleaning run or a stop
            log.warning("light %d failed: %s", level, e)

    def run(self) -> str:
        """Clean the area. Returns "done", "time", "max_rows", "stopped", a pause reason
        (then call resume()) or another reason on_row_step gave to end the run."""
        self._deadline = time.monotonic() + self.s.max_minutes * 60
        return self._go()

    def resume(self) -> str:
        """Go on after a pause (or after "stopped" by a person lock): same row, same pattern.
        Returns the same results as run()."""
        return self._go()

    def _go(self) -> str:
        if self.s.light_level > 0:
            self._light(self.s.light_level)
        paused = False
        try:
            if not self.started:
                why = self._to_start_corner()
                if why not in ("wall", "length"):
                    self.found = why
                    return why
                self.started = True
            result = self._rows()
            paused = result in self.pause_reasons
            return result
        except Stop as e:
            self.link.stop()
            self.say(f"STOPPED: {e}")
            return "stopped"
        finally:
            self.link.stop()
            if not paused:
                self._light(0)

    def _to_start_corner(self) -> str:
        """1. Which side has less room? Go to that wall; lanes then move toward the other side.
        ...and back into the corner behind, so the rows start at the very edge."""
        left = self.room_toward(90)
        right = self.room_toward(-90)
        self.side = 1 if right <= left else -1
        wall_heading = -90 * self.side
        self.say(f"room left {left:.0f} cm, right {right:.0f} cm: starting at the "
                 f"{'right' if self.side == 1 else 'left'} wall")
        self.face(wall_heading)
        _, why = self.drive_until_wall(self.s.max_row_cm, look=False)
        if why in ("wall", "length"):
            self.face(180)
            _, why = self.drive_until_wall(self.s.max_row_cm, look=False)
        return why

    def _rows(self) -> str:
        """2. Rows, alternating 0 and 180 degrees, one lane apart."""
        while True:
            if self.next_step == "row":
                driven, why = self.drive_row(self.row_heading, self.side)
                if why in self.pause_reasons:
                    self.found = why
                    return why                  # this row isn't finished: resume() goes on with it
                self.rows_done += 1
                self.say(f"row {self.rows_done}: {driven:.0f} cm ({why}); "
                         f"at x {self.ex.pose.x:.0f}, y {self.ex.pose.y:.0f}")
                if why not in ("wall", "length"):
                    self.found = why
                    return why
                if self.rows_done >= self.s.max_rows:
                    return "max_rows"
                if time.monotonic() > self._deadline:
                    return "time"
                self.next_step = "lane"
            # 3. Move over one lane, if there's room.
            lane_heading = 90.0 * self.side
            room = self.room_toward(lane_heading)
            # A narrower last lane is fine (the rows overlap a bit more there).
            lane = min(self.s.lane_cm, room - self.s.side_wall_cm)
            if lane < self.s.lane_cm * 0.4:
                # Maybe it's only an item beside the row's end (a bottle by the wall), not
                # the side wall: back up a bit along the row and look again, once.
                self.face(self.row_heading + 180)
                self.drive_until_wall(self.s.back_off_cm, look=False)
                room = self.room_toward(lane_heading)
                lane = min(self.s.lane_cm, room - self.s.side_wall_cm)
            if lane < self.s.lane_cm * 0.4:
                self.say(f"no room for another row ({room:.0f} cm): done")
                return "done"
            # (no camera on this short sideways hop; the ultrasonic still guards it)
            moved, why = self.drive_until_wall(lane, look=False, stop_cm=self.s.side_wall_cm)
            if moved < lane * 0.5:
                self.say("lane blocked: done")
                return "done"
            self.row_heading = 180.0 if self.row_heading == 0.0 else 0.0
            self.next_step = "row"
