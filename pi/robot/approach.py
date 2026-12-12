"""Drive up to a cup or bottle: the camera steers, the ultrasonic says when to stop.

Each step:
1. Look (front camera + AI HAT). No cup/bottle -> stop ("lost").
2. Ultrasonic says it's at target_cm or closer -> stop ("arrived").
3. It would pass more than miss_cm beside the robot's middle -> turn toward it (IMU), look again.
4. Straight ahead -> drive a short step, stopping early at target_cm.

"Straight ahead" is measured in cm, not in the picture: how far beside the robot's centre
line the bottle would be if it drove straight on. A fixed band in the picture was too loose
far away (0.10 off at 80 cm = ~3.6 cm, the floor run 2026-12-10 ended 3-4 cm to one side) and
too tight close up.

Safety: every turn and drive checks the PIR lock and the power (Explorer._check),
the ultrasonic stops the drive at target_cm, and it gives up after max_steps.
The arm goes to its "park" pose first, so it doesn't block the camera or ultrasonic.

plan() is pure (no hardware), so the unit tests can check every decision.
"""
import math
import time
from dataclasses import dataclass
from typing import Callable, Optional, Tuple

from robot.coverage import item_sideways_cm
from robot.explore import Stop
from robot.imu import IMUError, wrap


@dataclass
class ApproachSettings:
    target_cm: float = 15.0        # stop this far from the item (ultrasonic)
    step_cm: float = 20.0          # drive at most this far between looks
    centre_band: float = 0.15      # |offset| below this counts as "ahead" (offset -1 left .. +1 right).
                                   # Steering uses miss_cm now; this is still used to decide when the
                                   # camera's distance guess can be trusted (a bottle off to the side
                                   # looks wider = closer) and before a camera creep.
    miss_cm: float = 2.5           # steer: turn only if the bottle would end up more than this far
                                   # beside the robot's centre line (driving straight on from here)
    min_turn_deg: float = 6.0      # the smallest turn the robot really does (it coasts after STOP):
                                   # smaller turns are asked as this much, or not at all (see aim_deg)
    item_radius_cm: float = 3.5    # half the bottle's width: distances are to its front, the miss is
                                   # measured to its middle (a 500 ml bottle is ~7 cm across)
    half_fov_deg: float = 26.0     # degrees from the picture centre to its edge (measured: 10 deg turn = 0.39 offset)
    max_steps: int = 20            # give up after this many looks
    camera_right_cm: float = 8.0   # the webcam sits this far right of the robot's centre line
    camera_yaw_deg: float = 0.0    # the webcam is turned this far (negative = to the right)
    camera_back_cm: float = 0.0    # the webcam's lens is this far BEHIND the front ultrasonic. Distances to
                                   # an item are from the ultrasonic; the camera sees it from this much further.
    camera_ahead_cm: float = 0.0   # the webcam is this far ahead of the point the robot turns about
                                   # (negative = behind it).
                                   # Close up, a turn then moves the item across the picture MORE than
                                   # the turn (at 39 cm, 40 % more): turns aimed by the camera's angle
                                   # overshoot and swing left-right (sim + floor 2026-12-10).
    width_k: float = 8.07          # camera distance guess: cm = width_k / width + width_c
    width_c: float = -16.3         #   (fitted to a water bottle on 2026-12-08: 7 % wide = ~99 cm)
    disagree_cm: float = 15.0      # ultrasonic this much further than the camera's guess = it missed
    close_cm: float = 30.0         # lost from view closer than this (after driving at it): finish by ultrasonic
    edge_turn_deg: float = 10.0    # item cut off by the picture's edge: turn this far toward that edge
    far_cm: float = 120.0          # lost when last seen further than this: drive a step closer...
    max_creeps: int = 2            #   ...at most this many times per run, then look again
    look_retries: int = 2          # nothing seen: look this many more times before "lost"
    retry_wait_s: float = 0.5      #   waiting this long before each (a blurred picture passes)
    arrive_margin_cm: float = 5.0  # this close to target_cm counts as arrived (close up the off-side
                                   # camera can't centre it: a centred bottle sits at the picture's edge)
    final_creep_cm: float = 0.0    # > 0: after "arrived", drive the last bit straight to target_cm by
                                   # ultrasonic, at most this far. Off (0) by default. The sanitize arm
                                   # needs the robot ~10 cm from the bottle, but "arrived" can be
                                   # target_cm + arrive_margin_cm away (2026-12-09: 17 cm for a 10 cm target).
    camera_creep_cm: float = 0.0   # > 0: when the ultrasonic MISSED the bottle (reads far past it, e.g.
                                   # open floor behind), creep by the camera's distance instead, at most
                                   # this far. Off (0) by default. Needs a camera fit for this bottle
                                   # (2026-12-10: within 2 cm). Floor run 2026-12-10: stopped at 20 cm.
    camera_creep_short_cm: float = 1.0  # camera creep stops this much short of target_cm (negative = further)
    drive_speed: float = 0.6
    drive_cm_per_s: float = 17.0

    @classmethod
    def from_config(cls, config: dict) -> "ApproachSettings":
        a = dict(config.get("approach", {}))
        e = config.get("explore", {})
        a.setdefault("drive_speed", e.get("drive_speed", 0.6))
        a.setdefault("drive_cm_per_s", e.get("drive_cm_per_s", 17.0))
        return cls(**{k: type(getattr(cls(), k))(v) for k, v in a.items() if hasattr(cls(), k)})


def camera_distance(item, s: ApproachSettings) -> float:
    """Rough distance (cm) from how wide the item looks. Wider = closer."""
    return max(1.0, s.width_k / max(item.width, 0.01) + s.width_c)


def best_distance(item, ultrasonic_cm: Optional[float], s: ApproachSettings) -> float:
    """The ultrasonic is exact when it sees the item, but a narrow bottle slips past its
    beam and it measures the wall or door behind instead (floor run 9: 34 cm to the door
    while the bottle was 26 cm away, so it drove too far). So: take the CLOSER of the two.
    Stopping a little short is safe; driving too far is not."""
    cam = camera_distance(item, s)
    if ultrasonic_cm is None or ultrasonic_cm <= 0:
        return cam
    return float(min(cam, ultrasonic_cm))


def pick_item(items, label: Optional[str], last=None, min_score: float = 0.4,
              track_score: float = 0.2, track_offset: float = 0.4):
    """Choose which cup/bottle to drive to. Returns (item or None, label to stick to).

    label None (first look): take the one the AI is surest of and remember its kind.
    After that only that kind counts: floor run 5 had the AI call a plastic bin a "cup"
    (44 %) now and then, and the robot kept switching between the bin and the bottle.

    A new item needs min_score. Once it's been seen (last = the item from the previous
    look), a weaker sighting (track_score or more) also counts if it's within
    track_offset of where it was: from ~2.3 m the AI is only 20-30 % sure of a bottle
    (2026-12-09), so it was "lost" with the bottle in plain view."""
    strong = [i for i in items if i.score >= min_score]
    if label is None:
        if not strong:
            return None, None
        label = max(strong, key=lambda i: i.score).label
    same = [i for i in strong if i.label == label]
    if same:
        return max(same, key=lambda i: i.width), label
    if last is not None:
        near = [i for i in items if i.label == label and i.score >= track_score
                and abs(i.offset - last.offset) <= track_offset]
        if near:
            return max(near, key=lambda i: i.score), label
    return None, label


def swinging(turns, flips: int = 3) -> bool:
    """True when the last turns (+1 left / -1 right, no drive between) changed direction
    `flips` times: floor run 6 swung +10/-8 for 13 steps without moving closer."""
    changes = sum(1 for a, b in zip(turns, turns[1:]) if a != b)
    return changes >= flips


def steady_weak_sighting(looks, label: Optional[str] = None, track_score: float = 0.2,
                         need: int = 3, offset_tol: float = 0.05):
    """First sighting of a far item the AI is never 40 % sure of.

    looks: the items from several pictures in a row (a list of lists). A weak sighting
    (track_score or more) in the same place (offset within offset_tol) in at least `need`
    of them is real, not a one-off mistake: return the latest of those. Else None.
    From the room's end (~2.4 m, 2026-12-09) the bottle showed up at 20-30 % in 5 of
    15 pictures, always at the same spot."""
    weak = [i for items in looks for i in items
            if i.score >= track_score and (label is None or i.label == label)]
    for candidate in reversed(weak):
        same_place = sum(1 for items in looks
                         if any(i.label == candidate.label and i.score >= track_score
                                and abs(i.offset - candidate.offset) <= offset_tol for i in items))
        if same_place >= need:
            return candidate
    return None


EDGE = 0.01   # a box this close to the picture's side touches the edge


def cut_off(item) -> bool:
    """True when the item's box touches the left or right edge of the picture."""
    return item.box[0] <= EDGE or item.box[2] >= 1.0 - EDGE


def ultrasonic_sees_it(item, ultrasonic_cm: Optional[float], s: ApproachSettings) -> bool:
    """True when the ultrasonic reads about the same distance as the camera's guess,
    so its beam (straight ahead of the robot's centre) is hitting the item.

    "About the same" shrinks up close: within 30 % of the camera's guess (at least 5 cm,
    at most disagree_cm). A flat 15 cm let a 17 cm camera guess "agree" with the door
    29 cm away (floor run, 2026-12-09), and the robot stopped 28 cm short."""
    if ultrasonic_cm is None or ultrasonic_cm <= 0:
        return False
    cam = camera_distance(item, s)
    allowed = min(s.disagree_cm, max(5.0, 0.3 * cam))
    return abs(ultrasonic_cm - cam) <= allowed


def wanted_offset(distance_cm: float, s: ApproachSettings) -> float:
    """Where in the picture the item shows up when it's straight ahead of the ROBOT's centre.
    The camera sits camera_right_cm to the right, so such an item looks a bit LEFT (negative),
    more so the closer it is. A camera turned right (camera_yaw_deg < 0) shifts it left too,
    the same amount at every distance."""
    from_lens = max(distance_cm, 1.0) + s.camera_back_cm
    deg = math.degrees(math.atan2(s.camera_right_cm, from_lens)) - s.camera_yaw_deg
    return max(-1.0, min(1.0, -deg / s.half_fov_deg))


def robot_turn_deg(error: float, distance_cm: float, s: ApproachSettings) -> float:
    """How far to turn the ROBOT (CCW +) so its centre points at the item, from the item's
    offset error in the picture. The camera's own angle to it is -error * half_fov_deg. The
    robot turns about another point: if that's behind the camera it needs a bit less, if it's
    ahead of the camera (camera_ahead_cm negative) a bit more."""
    cam_deg = -error * s.half_fov_deg
    d = max(distance_cm, 1.0) + s.camera_back_cm          # from the lens
    sideways = d * math.tan(math.radians(cam_deg))
    return math.degrees(math.atan2(sideways, max(d + s.camera_ahead_cm, 1.0)))


def sideways_miss_cm(item, distance_cm: float, s: ApproachSettings) -> float:
    """How far left (+) or right (-) of the robot's centre line the item is, in cm. Driving
    straight on doesn't change this, so it's also how far beside the robot's middle the item
    will be when the robot gets there.
    distance_cm is to the item's front (ultrasonic); its middle is item_radius_cm further."""
    from_lens = max(distance_cm, 1.0) + s.item_radius_cm + s.camera_back_cm
    return item_sideways_cm(item.offset, from_lens, s.half_fov_deg,
                            s.camera_right_cm, s.camera_yaw_deg)


def at_least_min_turn(deg: float, s: ApproachSettings) -> float:
    """The robot can't turn less than min_turn_deg (it coasts on after the motors stop), so a
    smaller turn is asked as min_turn_deg: that's what it will really do anyway."""
    if 0 < abs(deg) < s.min_turn_deg:
        deg = math.copysign(s.min_turn_deg, deg)
    return round(deg, 1)


def aim_deg(item, distance_cm: float, s: ApproachSettings) -> Optional[float]:
    """The turn (deg, CCW +) to line the robot up with the item, or None = good enough, go straight.

    1. It would pass within miss_cm of the robot's middle: good enough.
    2. The turn needed is one the robot can do (min_turn_deg or more): turn.
    3. A smaller turn, and there's more than one drive step to go: don't turn yet. The robot
       really turns ~6-10 deg however little it's asked (sim: left-right swinging at 60 cm),
       and closer up the same miss in cm needs a bigger turn, so it gets fixed then.
    4. A smaller turn, and the last look before arriving (the next drive step gets it there,
       or it's within close_cm): turn min_turn_deg if that ends closer to the middle than now
       (the turn needed is at least half of it), else leave it. At the "arrived" distance half
       of 6 deg is ~2 cm sideways, under miss_cm."""
    if abs(sideways_miss_cm(item, distance_cm, s)) <= s.miss_cm:
        return None
    error = item.offset - wanted_offset(distance_cm, s)
    deg = robot_turn_deg(error, distance_cm, s)
    if abs(deg) >= s.min_turn_deg:
        return round(deg, 1)
    last_look = (distance_cm <= s.close_cm
                 or distance_cm - s.step_cm <= s.target_cm + s.arrive_margin_cm)
    if not last_look or abs(deg) < s.min_turn_deg / 2:
        return None
    return at_least_min_turn(deg, s)


def plan(item, distance_cm: Optional[float], s: ApproachSettings) -> Tuple[str, float]:
    """What to do next: ("lost", 0), ("arrived", 0), ("turn", deg CCW+), or ("drive", cm).

    item: the cup/bottle the camera sees (needs .offset and .width), or None.
    distance_cm: ultrasonic reading, or None/0/-1 if there isn't a good one."""
    if item is None:
        return "lost", 0.0
    dist = best_distance(item, distance_cm, s)
    sees = ultrasonic_sees_it(item, distance_cm, s)
    if dist <= s.target_cm + s.arrive_margin_cm:
        error = item.offset - wanted_offset(dist, s)
        if not sees and abs(error) > s.centre_band and not cut_off(item):
            # Only the camera says "close", and the item is off to the side of the picture,
            # where the wide lens stretches it: it looks wider = closer than it is (floor run
            # 2026-12-09: "18 cm" at offset -0.58, really 28 cm). Turn to it and look again.
            return "turn", at_least_min_turn(robot_turn_deg(error, dist, s), s)
        if sees or abs(error) <= s.centre_band:
            # Close, and the distance can be trusted. Still well off to one side (the arm
            # needs the bottle in front of the robot's middle)? Turn to it first.
            deg = aim_deg(item, dist, s)
            if deg is None or cut_off(item):
                return "arrived", 0.0
            return "turn", deg
    if dist < s.close_cm and sees and (cut_off(item) or aim_deg(item, dist, s) is None):
        # Close up the camera sees the item near the picture's edge, so its offset is poor.
        # But the ultrasonic points along the robot's centre and reads the same distance as
        # the camera: it's hitting the item. Drive the last bit straight.
        # (Unless the camera, item whole in the picture, says it's well off to one side: the
        # ultrasonic's beam is ~20 deg wide, so it also "hits" a bottle 8 cm off at 26 cm.)
        return "drive", round(dist - s.target_cm, 1)
    if cut_off(item) and item.width < 0.9:
        # The box only covers the part still in the picture, so its centre looks less far out
        # than the item really is (floor run 4: it turned the WRONG way here). Turn toward it.
        return "turn", s.edge_turn_deg if item.box[0] <= EDGE else -s.edge_turn_deg
    deg = aim_deg(item, dist, s)
    if deg is not None:
        # too far right = turn right = negative (clockwise)
        return "turn", deg
    return "drive", round(min(s.step_cm, dist - s.target_cm), 1)


def creep_cm(item, ultrasonic_cm: Optional[float], s: ApproachSettings) -> float:
    """After "arrived": how far to creep straight ahead to get to target_cm. 0 = don't."""
    return final_creep(item, ultrasonic_cm, s)[0]


def final_creep(item, ultrasonic_cm: Optional[float], s: ApproachSettings) -> Tuple[float, str]:
    """After "arrived": (cm to creep straight ahead, what measured it). (0, "") = don't.

    1. The ultrasonic is hitting the item (it reads about what the camera guesses): creep by
       the ultrasonic, at most final_creep_cm.
    2. The ultrasonic reads FURTHER than the camera: its beam slipped past the bottle (to the
       wall, or open floor). Creeping "to the wall" would push the robot into the bottle, so
       instead, if camera_creep_cm is on, creep by the camera's distance, a little short,
       at most camera_creep_cm. Only when the bottle is centred and whole in the picture.
    3. The ultrasonic reads CLOSER than the camera: something else is in front. Don't creep.
    """
    if s.final_creep_cm <= 0 or item is None:
        return 0.0, ""
    if ultrasonic_sees_it(item, ultrasonic_cm, s):
        gap = ultrasonic_cm - s.target_cm
        if gap < 1.0:
            return 0.0, ""      # already there
        return round(min(gap, s.final_creep_cm), 1), "ultrasonic"
    if s.camera_creep_cm <= 0 or cut_off(item):
        return 0.0, ""
    cam = camera_distance(item, s)
    if ultrasonic_cm is not None and 0 < ultrasonic_cm < cam:
        return 0.0, ""          # something closer than the bottle is in the way
    if abs(item.offset - wanted_offset(cam, s)) > s.centre_band:
        return 0.0, ""          # not straight ahead: creeping straight would miss or hit it
    gap = cam - s.target_cm - s.camera_creep_short_cm
    if gap < 1.0:
        return 0.0, ""
    return round(min(gap, s.camera_creep_cm), 1), "camera"


class Approach:
    def __init__(self, explorer, look: Callable[[], Optional[object]], settings: ApproachSettings,
                 say: Callable[[str], None] = print):
        self.ex = explorer          # robot.explore.Explorer: its turn(), distance() and safety checks
        self.link = explorer.link
        self.look = look            # returns the closest cup/bottle, or None
        self.s = settings
        self.say = say

    def drive(self, cm: float) -> Optional[float]:
        """Drive forward about cm (timed), stopping early if the ultrasonic says target_cm or closer.
        plan() already shortened cm when the camera thinks the item is close.
        Returns how many degrees the robot turned while driving (IMU; CCW +), or None without one.
        It should be ~0: anything else means the wheels pull the robot round."""
        imu = getattr(self.ex, "imu", None)
        yaw0 = self._yaw(imu)
        driven = self._drive(cm)
        yaw1 = self._yaw(imu)
        turned = None if yaw0 is None or yaw1 is None else round(wrap(yaw1 - yaw0), 1)
        # Keep the map's idea of where the robot is up to date (the mission drives back to
        # the row by it, and the panel draws it).
        pose = getattr(self.ex, "pose", None)
        if pose is not None:
            self.ex.pose = pose.moved(driven).turned(turned or 0.0)
            self.ex.map.poses.append(self.ex.pose)
        return turned

    @staticmethod
    def _yaw(imu) -> Optional[float]:
        if imu is None:
            return None
        try:
            return imu.yaw()
        except IMUError:
            return None

    def _drive(self, cm: float) -> float:
        """Drive forward (timed). Returns about how far it went (cm)."""
        limit = cm / self.s.drive_cm_per_s
        start = time.monotonic()
        try:
            while time.monotonic() - start < limit:
                self.ex._check()
                d, age = self.link.distance()
                if d is not None and 0 < d <= self.s.target_cm and age is not None and age < 0.3:
                    break
                self.link.move(self.s.drive_speed, 0, 0)
                time.sleep(0.1)
        finally:
            self.link.stop()
        return min(cm, (time.monotonic() - start) * self.s.drive_cm_per_s)

    def run(self) -> str:
        """Returns why it ended: arrived, lost, stuck, too_many_steps, or stopped (safety)."""
        last = None   # (action, best distance) from the step before; after a drive, the distance
                      # left (so "lost close up" below knows how far there is still to go)
        turns = []    # turn directions since the last drive, to spot left-right-left swinging
        creeps = 0    # steps driven blind toward an item lost far away
        miss_before = 0.0  # how far to the side the item was (cm) at the look before the last turn
        last_turn = 0.0    # degrees of the turn just made (0 after a drive or a turn back)
        try:
            for step in range(1, self.s.max_steps + 1):
                item = self.look()
                for _ in range(self.s.look_retries):
                    if item is not None:
                        break
                    # Floor run 8: a picture taken while the robot still rocked after a drive
                    # was too blurred for the AI. Wait and look again before calling it lost.
                    time.sleep(self.s.retry_wait_s)
                    item = self.look()
                dist = self.ex.distance()
                action, amount = plan(item, dist, self.s)
                if action == "lost" and last and last[0] == "drive" and last[1] < self.s.close_cm:
                    # Close and lined up, then it slid out of the picture (the camera sits off to
                    # the side). The ultrasonic points along the robot's centre: finish with it.
                    # Go by what the ultrasonic reads NOW when it's plausible, not by the estimate
                    # from before the drive: floor test 2026-12-11, the camera guessed 27 cm (the
                    # ultrasonic said 42), so "7 cm left" was really ~22 and it stopped 20 cm short.
                    left = last[1]
                    if dist is not None and 0 < dist < 2 * self.s.close_cm:
                        left = dist
                    self.say(f"step {step}: out of the picture at ~{left:.0f} cm -> finishing by ultrasonic")
                    self.drive(max(0.0, left - self.s.target_cm))
                    return "arrived"
                if action == "lost" and last_turn:
                    # Floor test 2026-12-11: a bottle at the picture's edge was gone after a
                    # 12 deg turn toward it (the turn overshot it out of view). Turn back half
                    # way and look again, once, before giving up.
                    back = -last_turn / 2
                    self.say(f"step {step}: lost right after turning {last_turn:+.0f} deg"
                             f" -> turning back {back:+.0f} deg to look again")
                    self.ex.turn(back)
                    last_turn = 0.0
                    time.sleep(0.5)
                    continue
                if action == "lost" and last and last[1] > self.s.far_cm and creeps < self.s.max_creeps:
                    # Far away the AI misses a small bottle now and then. It was last seen
                    # straight-ish ahead: drive one step closer (it looks bigger) and look again.
                    creeps += 1
                    self.say(f"step {step}: lost at ~{last[1]:.0f} cm (far, small in the picture)"
                             f" -> driving {self.s.step_cm:.0f} cm closer to look again")
                    self.drive(self.s.step_cm)
                    time.sleep(0.5)
                    continue
                if item is not None:
                    last = (action, best_distance(item, dist, self.s))
                seen = (f"{item.label} offset {item.offset:+.2f}, width {item.width:.0%} "
                        f"(~{camera_distance(item, self.s):.0f} cm)" if item is not None else "nothing")
                self.say(f"step {step}: camera {seen} | ultrasonic {dist:.0f} cm -> {action}"
                         + (f" {amount:+.0f}" if action in ("turn", "drive") else ""))
                if action == "arrived":
                    extra, by = final_creep(item, dist, self.s)
                    if extra > 0:
                        self.say(f"         creeping the last {extra:.0f} cm straight, measured by the {by}"
                                 " (the ultrasonic can still stop it early)")
                        self.drive(extra)
                if action in ("arrived", "lost"):
                    return action
                if action == "turn":
                    turns.append(1 if amount > 0 else -1)
                    d = best_distance(item, dist, self.s)
                    miss = sideways_miss_cm(item, d, self.s)
                    if swinging(turns):
                        # Small turns overshoot (the robot can't turn less than ~6 deg). If the
                        # item is nearly straight ahead anyway, stop turning and drive on.
                        step_cm = min(self.s.step_cm, d - self.s.target_cm)
                        if abs(miss) <= 2 * self.s.miss_cm and step_cm >= 1:
                            if abs(miss_before) < abs(miss):
                                # Swinging between two headings: the one before was the better
                                # one (sim: drove on 4 cm off when the other side was 2 cm off).
                                # This turn goes back to it.
                                self.say(f"         swinging, but nearly straight ahead: back to the better"
                                         f" side ({miss_before:+.1f} cm, not {miss:+.1f}), then driving {step_cm:.0f} cm")
                                self.ex.turn(amount)
                            else:
                                self.say(f"         swinging, but nearly straight ahead: driving {step_cm:.0f} cm")
                            turns = []
                            self.drive(step_cm)
                            last = ("drive", d - step_cm)
                            time.sleep(0.5)
                            continue
                        self.say("turning back and forth without getting closer -> stopping")
                        return "stuck"
                    miss_before = miss
                    self.ex.turn(amount)
                    last_turn = amount
                else:
                    turns = []
                    last_turn = 0.0
                    turned = self.drive(amount)
                    # Sim: a drive from 31 cm ended 11 cm away, too close for the camera to
                    # see the bottle, and "31 cm" was too far for the close-up rule: lost.
                    last = ("drive", max(0.0, last[1] - amount))
                    if turned is not None:
                        self.say(f"         (heading changed {turned:+.1f} deg while driving)")
                time.sleep(0.5)   # let it settle before the next look
            return "too_many_steps"
        except Stop as e:
            self.link.stop()
            self.say(f"STOPPED: {e}")
            return "stopped"
