"""Sanitize: trace an upside-down U around a cup/bottle with the arm LED on.

The robot has already stopped in front of the item (scripts/approach.py with --target-cm and
--final-creep). Then:

1. Light bar (under the robot) OFF.
2. The arm leaves park in the "travel" pose: forearm level, shoulder straight up,
   turns to the front, then goes to top_centre.
3. Arm LED (ARMLIGHT, stands in for UV) ON, centred over the cap. Then, from the taught poses
   in pi/arm_poses.yaml (user's order, 2026-12-10):
   down the left   top_centre -> high_left -> low_left    (then the claw rolls left)
   back up         low_left -> lifted left -> top_centre
   down the right  top_centre -> high_right -> low_right  (then the claw rolls right)
   back up         low_right -> lifted right -> top_centre
   Between the middle and a side the shoulder goes straight up first (with the poses of
   2026-12-13 it already is).
   The forearm never goes above level (90): higher than that overloaded its servo (2026-12-13).
   "Lifted" is straight up from the low pose (same base, so the same gap to the bottle), forearm
   level and the shoulder lift_shoulder_deg further back than the high pose (0 in config.yaml
   since 2026-12-13: shoulder straight up). The claw goes up still rolled, and only rolls back to centre up there: rolling
   it back on the way up swung the jaws into the bottle (2026-12-10).
   waiting dwell_s at each pose. The claw never opens.
4. Centred again: arm LED OFF, shoulder back (claw up and in), turn (slowly), fold into park.
5. Light bar back ON (light_bar_after; 0 = leave it off).

Moves go one joint at a time, in a safe order: first the moves that lift the claw (forearm
up, shoulder back), then turning the base, then the moves that lower it (shoulder forward,
forearm down), and the wrist roll last, on its own (it used to ride along with the forearm going
down; one servo at a time is easier on the power, 2026-12-13). So the base only turns with the
claw up, never through the bottle.
The base turns slower than the other joints (base_deg_per_s): a fast swing made the forearm
dip, and on 2026-12-10 the swing back to park with the shoulder upright brushed the bottle.

Safety: if the ESP32 locks (person, power) it has already frozen the arm and turned the lights
off. run() then stops right there and returns "person" or "refused": it doesn't move the arm
again or turn any light back on.
"""
import logging
import time
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from robot.arm_control import JOINTS

log = logging.getLogger(__name__)

BASE, SHOULDER, UPPER, WRIST, CLAW = range(5)
U_POSES = ("low_left", "high_left", "top_centre", "high_right", "low_right")
# The path, by pose name: start and end centred over the cap.
# "lift_*" = straight up from the low pose, shoulder further back, claw still rolled;
# "lift_*_c" = the same with the claw centred. Only the taught poses get a dwell.
# "back_*" = claw as high as top_centre, but closer to the robot (TRAVEL_SHOULDER): every
# sideways turn near the middle is done there, not over the cap (2026-12-12: the forearm sagged
# and the turn from the left side back to the middle knocked the bottle over).
TRACE = ("top_centre", "back_centre", "back_high_left", "high_left", "low_left",
         "lift_left", "lift_left_c", "back_low_left", "back_centre", "top_centre",
         "back_centre", "back_high_right", "high_right", "low_right",
         "lift_right", "lift_right_c", "back_low_right", "back_centre", "top_centre")
LEVEL = 90             # forearm level
TRAVEL_SHOULDER = 90   # shoulder straight up for base swings (was 70, leaned back; user, 2026-12-13)
TRAVEL_UPPER = 90      # ...and the forearm level, never higher (115 overloaded its servo, 2026-12-13)
CLAW_CLOSED_MAX = 90   # the claw stays closed: a pose asking for more than this is refused


@dataclass
class SanitizeSettings:
    dwell_s: float = 1.0           # wait this long at each U pose (arm LED on)
    passes: int = 1                # how many times to do the left side and the right side
    deg_per_s: float = 40.0        # joint speed for these moves (slow; the ESP32 caps it at 60)
    base_deg_per_s: float = 20.0   # the base turns slower: the arm swings over the bottle
    upper_deg_per_s: float = 20.0  # the forearm too: 90 <-> 30 at the sides in 3 s (less strain)
    wrist_roll_deg: int = 30       # low_left rolls the claw left (wrist - this), low_right right (+)
    lift_shoulder_deg: int = 10    # coming up: shoulder this much further back than the high pose
    arm_light_level: int = 255
    light_bar_after: int = 255     # light bar level when done (0 = leave it off)

    @classmethod
    def from_config(cls, config: dict) -> "SanitizeSettings":
        c = dict(config.get("sanitize", {}))
        c.setdefault("light_bar_after", config.get("lights", {}).get("on_level", 255))
        return cls(**{k: type(getattr(cls(), k))(v) for k, v in c.items() if hasattr(cls(), k)})


Move = List[Tuple[int, int]]      # one arm move: [(joint, angle), ...]


def joint_steps(start: Sequence[int], target: Sequence[int]) -> List[Move]:
    """The moves from start to target, in the safe order: lift, turn, lower. Each move turns
    one joint; the wrist goes after the lifting, turning and lowering. Joints already there
    are skipped."""
    order = []
    if target[UPPER] > start[UPPER]:
        order.append(UPPER)            # forearm up: lifts the claw
    if target[SHOULDER] < start[SHOULDER]:
        order.append(SHOULDER)         # shoulder back: lifts and pulls the claw in
    order.append(BASE)                 # turn (the claw is as high as it'll get)
    if target[SHOULDER] > start[SHOULDER]:
        order.append(SHOULDER)         # shoulder forward: reaches out and down
    if target[UPPER] < start[UPPER]:
        order.append(UPPER)            # forearm down: lowers the claw
    moves = [[(j, int(target[j]))] for j in order if int(target[j]) != int(start[j])]
    if int(target[WRIST]) != int(start[WRIST]):
        moves.append([(WRIST, int(target[WRIST]))])
    if int(target[CLAW]) != int(start[CLAW]):
        moves.append([(CLAW, int(target[CLAW]))])
    return moves


class Sanitizer:
    def __init__(self, arm, link, settings: SanitizeSettings, poses: Optional[Dict[str, List[int]]] = None,
                 say: Callable[[str], None] = print, should_stop: Optional[Callable[[], bool]] = None):
        self.arm = arm                   # robot.arm_control.Arm (or anything with go() and angles())
        self.link = link                 # for the lights and the lock
        self.s = settings
        self.poses = poses if poses is not None else arm.poses
        self.say = say
        self.should_stop = should_stop   # the mission's stop flag; checked between moves
        self.at: List[int] = [int(a) for a in arm.angles()]   # where the arm is (commanded)

    # ------------------------------------------------------------------ moves

    def step_to(self, target: Sequence[int]) -> Optional[str]:
        """Move to target (see joint_steps). None = arrived, else why it stopped."""
        for move in joint_steps(self.at, target):
            if self.should_stop and self.should_stop():
                return "stopped"
            new = list(self.at)
            ms = 600
            for joint, angle in move:
                new[joint] = angle
                speed = {BASE: self.s.base_deg_per_s, UPPER: self.s.upper_deg_per_s}.get(joint, self.s.deg_per_s)
                ms = max(ms, int(abs(angle - self.at[joint]) / speed * 1000))
                log.info("%s %d -> %d", JOINTS[joint], self.at[joint], angle)
            if not self.arm.go(new, ms=ms):
                return self._why_failed()
            self.at = new
        return None

    def travel_at(self, base: int) -> List[int]:
        """The travel pose turned to base: forearm level, shoulder straight up, claw centred (a rolled
        claw sticks out further on the swing over the bottle)."""
        return [base, TRAVEL_SHOULDER, TRAVEL_UPPER, LEVEL, self.at[CLAW]]

    def go_via_travel(self, target: Sequence[int]) -> Optional[str]:
        """Up into the travel pose where it is, turn to target's base, then reach target."""
        for pose in (self.travel_at(self.at[BASE]), self.travel_at(target[BASE]), target):
            why = self.step_to(pose)
            if why:
                return why
        return None

    def _why_failed(self) -> str:
        if self.link.is_locked():
            return "person" if self.link.lock_reason() == "person" else "refused"
        return "refused"

    def _arm_light(self, level: int) -> None:
        try:
            self.link.arm_light(level)
        except Exception as e:      # never let a light stop the arm from finishing or stopping
            log.warning("arm light %d failed: %s", level, e)

    # ------------------------------------------------------------------ the run

    def check_poses(self) -> Optional[str]:
        """None if every pose needed is saved and keeps the claw closed, else a message."""
        for name in U_POSES + ("park",):
            if name not in self.poses:
                return f"no pose called {name!r} in arm_poses.yaml"
            if self.poses[name][CLAW] > CLAW_CLOSED_MAX:
                return f"pose {name!r} opens the claw ({self.poses[name][CLAW]}): the claw stays closed"
        return None

    def run(self) -> str:
        """Returns "done", "no_pose", "person" (locked by the PIR), "refused" (other lock or
        error) or "stopped" (should_stop said so). On anything but "done" the arm stays where it
        stopped, with the arm LED off."""
        problem = self.check_poses()
        if problem:
            self.say(problem)
            return "no_pose"
        if self.link.is_locked():
            return self._why_failed()

        poses = {n: list(self.poses[n]) for n in U_POSES}
        poses["back_centre"] = list(poses["top_centre"])
        poses["back_centre"][SHOULDER] = TRAVEL_SHOULDER
        poses["low_left"][WRIST] = max(10, poses["low_left"][WRIST] - self.s.wrist_roll_deg)
        poses["low_right"][WRIST] = min(170, poses["low_right"][WRIST] + self.s.wrist_roll_deg)
        for side in ("left", "right"):
            lifted = list(poses[f"high_{side}"])
            lifted[BASE] = poses[f"low_{side}"][BASE]                 # straight up, keeping the gap
            lifted[SHOULDER] = max(60, lifted[SHOULDER] - self.s.lift_shoulder_deg)
            poses[f"lift_{side}_c"] = list(lifted)                  # claw centred
            lifted[WRIST] = poses[f"low_{side}"][WRIST]
            poses[f"lift_{side}"] = lifted                          # claw still rolled
            for level in ("high", "low"):
                back = list(poses["back_centre"])
                back[BASE] = poses[f"{level}_{side}"][BASE]
                poses[f"back_{level}_{side}"] = back
        names = list(TRACE)
        for _ in range(max(1, self.s.passes) - 1):
            names += list(TRACE[1:])            # again: left side, right side, back to centre
        trace = [poses[n] for n in names]

        self.link.light(0)                          # light bar off while the arm works
        try:
            self.say("reaching over the cap (top_centre)")
            why = self.go_via_travel(trace[0])
            if why:
                return why
            self.say("arm LED on")
            self._arm_light(self.s.arm_light_level)
            for name, pose in zip(names, trace):
                why = self.step_to(pose)
                if why:
                    return why
                log.info("at %s", name)
                if name in U_POSES:
                    time.sleep(self.s.dwell_s)
            self._arm_light(0)
            self.say("arm LED off, folding into park")
            why = self.go_via_travel(self.poses["park"])
            if why:
                return why
            if self.s.light_bar_after > 0:
                self.link.light(self.s.light_bar_after)
            return "done"
        finally:
            self._arm_light(0)                      # always off at the end, whatever happened
