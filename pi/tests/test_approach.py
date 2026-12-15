"""Tests for driving up to a cup/bottle. No hardware: a pretend robot and camera."""
import math

import pytest

from robot.approach import (Approach, ApproachSettings, aim_deg, best_distance, camera_distance, creep_cm,
                            final_creep, pick_item, plan, sideways_miss_cm, steady_weak_sighting, swinging,
                            ultrasonic_sees_it, wanted_offset, robot_turn_deg)
from robot.explore import ExploreSettings, Explorer
from robot.vision import Item

S = ApproachSettings(target_cm=15, step_cm=20, centre_band=0.15, half_fov_deg=35, camera_right_cm=0)


def bottle(offset=0.0, width=0.1):
    centre = (offset + 1) / 2
    return Item("bottle", 0.9, (centre - width / 2, 0.3, centre + width / 2, 0.8))


def test_lost_when_nothing_seen():
    assert plan(None, 80, S) == ("lost", 0.0)


def test_arrived_at_target():
    assert plan(bottle(), 15, S) == ("arrived", 0.0)
    assert plan(bottle(), 9, S) == ("arrived", 0.0)


def test_turns_toward_it():
    action, deg = plan(bottle(offset=0.5), 80, S)        # on the right
    assert action == "turn" and deg == pytest.approx(-17.5)   # right = clockwise = negative
    action, deg = plan(bottle(offset=-0.4), 80, S)       # on the left
    assert action == "turn" and deg == pytest.approx(14.0)


def test_drives_when_ahead():
    assert plan(bottle(offset=0.05), 80, S) == ("drive", 20)
    assert plan(bottle(), 25, S) == ("drive", 10)       # last bit: only up to the target
    assert plan(bottle(), None, S) == ("drive", 20)      # no ultrasonic reading: a normal step
    assert plan(bottle(), 0, S) == ("drive", 20)


def test_bad_reading_is_not_arrived():
    assert plan(bottle(), 0, S)[0] == "drive"
    assert plan(bottle(), -1, S)[0] == "drive"


def test_camera_distance_from_width():
    s = ApproachSettings()
    assert camera_distance(bottle(width=0.07), s) == pytest.approx(99, abs=3)   # measured 99 cm
    assert camera_distance(bottle(width=0.20), s) == pytest.approx(24, abs=3)   # measured 24 cm


def test_ultrasonic_that_missed_the_bottle_is_ignored():
    s = ApproachSettings()
    close = bottle(width=0.25)                         # camera: about 16 cm
    assert best_distance(close, 69, s) < 30            # the real run: ultrasonic said 69 (the wall)
    assert plan(close, 69, s)[0] != "drive" or plan(close, 69, s)[1] < 10
    assert best_distance(bottle(width=0.10), 60, s) == 60   # they agree: the ultrasonic wins


def test_closer_of_camera_and_ultrasonic_wins():
    s = ApproachSettings()
    b = bottle(width=0.19)                              # camera: ~26 cm
    assert best_distance(b, 34, s) == pytest.approx(26, abs=1)   # floor run 9: 34 was the door
    assert best_distance(b, 20, s) == 20                 # ultrasonic closer: believe it


def test_camera_off_centre_aims_the_robot_not_the_camera():
    s = ApproachSettings(camera_right_cm=8, half_fov_deg=26)
    assert wanted_offset(88, s) == pytest.approx(-0.2, abs=0.02)
    # 45 cm away, bottle dead centre in the picture: that's actually right of the robot's
    # centre (the camera sits right), so it must turn RIGHT (negative).
    action, deg = plan(bottle(offset=0.0, width=0.13), 45, s)
    assert action == "turn" and deg < 0
    # Bottle where it should be for a centred robot: drive.
    assert plan(bottle(offset=wanted_offset(45, s), width=0.13), 45, s)[0] == "drive"


def test_agreement_is_tighter_up_close():
    s = ApproachSettings(half_fov_deg=26)
    close = bottle(width=0.24)                      # camera ~17 cm
    assert ultrasonic_sees_it(close, 21, s)         # 4 cm apart: the beam hits it
    assert not ultrasonic_sees_it(close, 29, s)     # 12 cm apart: that's the door behind it
    far = bottle(width=0.07)                        # camera ~99 cm
    assert ultrasonic_sees_it(far, 112, s)          # far away 15 cm still counts as the same
    assert not ultrasonic_sees_it(far, 120, s)


def test_camera_alone_says_close_but_item_is_off_to_the_side_turns_first():
    # Floor run 2026-12-09, last look: bottle at offset -0.58, width 0.24 ("~17 cm"), the
    # ultrasonic saw the door at 29 cm. Really 28 cm away and a bit LEFT. It used to say "arrived".
    # (camera settings of that run, before the webcam was moved)
    s = ApproachSettings(camera_right_cm=1, camera_yaw_deg=-6.6, half_fov_deg=26)
    action, deg = plan(bottle(offset=-0.58, width=0.24), 29, s)
    assert action == "turn" and deg > 0             # left = counter-clockwise = positive
    # Once it's where a bottle straight ahead should be, the camera can be trusted: arrived.
    centred = bottle(offset=wanted_offset(17, s), width=0.24)
    assert plan(centred, 29, s) == ("arrived", 0.0)
    # Or when the ultrasonic agrees, even off-centre: arrived.
    assert plan(bottle(offset=-0.58, width=0.24), 18, s) == ("arrived", 0.0)


def test_close_and_ultrasonic_agrees_drives_the_last_bit():
    s = ApproachSettings(camera_right_cm=8, half_fov_deg=26)
    # The real run (step 14): bottle near the picture's left edge, camera ~17 cm,
    # ultrasonic 19 cm. It used to turn here; both sensors see it in front: finish.
    near_edge = bottle(offset=-0.66, width=0.24)
    assert plan(near_edge, 19, s) == ("arrived", 0.0)    # within arrive_margin_cm of 15
    a_bit_further = bottle(offset=-0.66, width=0.20)     # camera ~24 cm, ultrasonic 26: agree
    action, cm = plan(a_bit_further, 26, s)
    assert action == "drive"
    assert cm == pytest.approx(9, abs=0.5)               # to 15 cm, by the closer reading
    # Ultrasonic reads far past it (beam misses the bottle): keep steering by the camera.
    assert plan(near_edge, 70, s)[0] != "drive" or plan(near_edge, 70, s)[1] < 5
    # Still far: the close-up rule doesn't apply, the camera steers.
    assert plan(bottle(offset=-0.9, width=0.07), 99, s)[0] == "turn"


def test_cut_off_at_the_edge_turns_toward_that_edge():
    s = ApproachSettings(camera_right_cm=8, half_fov_deg=26)
    # Floor run 4, step 6: bottle half out of the picture on the left, camera ~17 cm,
    # ultrasonic missed it (79). The box's centre (-0.76) said "turn right": wrong way.
    left = Item("bottle", 0.9, (0.0, 0.3, 0.15, 0.9))      # camera ~38 cm
    assert plan(left, 79, s) == ("turn", 10.0)
    right = Item("bottle", 0.9, (0.85, 0.3, 1.0, 0.9))
    assert plan(right, 79, s) == ("turn", -10.0)
    # Not touching the edge: normal steering.
    assert plan(bottle(offset=-0.5, width=0.1), 60, s)[0] in ("turn", "drive")


def test_sticks_to_the_kind_it_started_with():
    real = Item("bottle", 0.96, (0.35, 0.25, 0.51, 0.95))
    bin_ = Item("cup", 0.44, (0.0, 0.17, 0.36, 0.97))     # floor run 5: a plastic bin, wider
    item, label = pick_item([bin_, real], None)
    assert label == "bottle"
    assert item is real                                    # surest wins, not widest
    assert pick_item([bin_], "bottle") == (None, "bottle")  # only the bin: not a target
    assert pick_item([], None) == (None, None)
    assert pick_item([bin_, real], "cup")[0] is bin_       # --item cup asked for cups


def test_weak_sighting_counts_only_near_the_last_one():
    seen = Item("bottle", 0.9, (0.39, 0.3, 0.42, 0.5))              # offset -0.19
    weak_same = Item("bottle", 0.22, (0.40, 0.3, 0.43, 0.5))        # 2026-12-09 at ~2.3 m
    weak_elsewhere = Item("bottle", 0.25, (0.85, 0.3, 0.88, 0.5))   # far right: not it
    assert pick_item([weak_same], None) == (None, None)             # never seen: needs 40 %
    assert pick_item([weak_same], "bottle") == (None, "bottle")     # no last sighting: no
    assert pick_item([weak_same], "bottle", last=seen)[0] is weak_same
    assert pick_item([weak_elsewhere], "bottle", last=seen)[0] is None


def test_steady_weak_sighting_starts_a_far_approach():
    b = Item("bottle", 0.22, (0.40, 0.3, 0.42, 0.5))                 # offset -0.18
    b2 = Item("bottle", 0.29, (0.405, 0.3, 0.425, 0.5))              # same place
    odd = Item("bottle", 0.25, (0.80, 0.3, 0.82, 0.5))               # one-off, elsewhere
    looks = [[b], [], [odd], [b2], [], [b], [], [], [], []]          # 3 of 10 at -0.18
    assert steady_weak_sighting(looks) is b                          # latest of the steady ones
    assert steady_weak_sighting([[b], [], [odd], [], [b2]]) is None  # only 2: not sure
    assert steady_weak_sighting([[odd]] * 3, label="cup") is None    # wrong kind


def test_lost_far_away_drives_closer_and_finds_it(monkeypatch):
    monkeypatch.setattr("robot.approach.time.sleep", lambda s: None)
    w = World(dist=200, angle=0)
    a = make(w)
    calls = []

    def flaky_far():
        calls.append(1)
        return None if 2 <= len(calls) <= 4 else w.look()   # look 1 sees it, 2-4 miss (far)

    a.look = flaky_far
    assert a.run() == "arrived"


def test_lost_far_away_gives_up_after_max_creeps(monkeypatch):
    monkeypatch.setattr("robot.approach.time.sleep", lambda s: None)
    w = World(dist=250, angle=0)
    a = make(w, max_creeps=1)
    calls = []

    def seen_once():
        calls.append(1)
        return w.look() if len(calls) == 1 else None

    a.look = seen_once
    assert a.run() == "lost"
    assert w.vx == 0


def test_swinging_back_and_forth_is_spotted():
    assert not swinging([1, 1, 1])                 # turning the same way: fine
    assert not swinging([1, -1, 1])                # two direction changes: not yet
    assert swinging([1, -1, 1, -1])                # floor run 6: +10, -8, +10, -8 ...


def test_fitted_camera_matches_the_measured_placements():
    # 2026-12-09: bottle dead ahead of the robot's middle read -0.295 at 50 cm, -0.274 at 100 cm.
    s = ApproachSettings(camera_right_cm=1, camera_yaw_deg=-6.6, half_fov_deg=26)
    assert wanted_offset(50, s) == pytest.approx(-0.295, abs=0.01)
    assert wanted_offset(100, s) == pytest.approx(-0.274, abs=0.01)
    assert wanted_offset(15, s) > -0.5           # close up it stays well inside the picture


def test_settings_from_config():
    s = ApproachSettings.from_config({"approach": {"target_cm": 12},
                                      "explore": {"drive_speed": 0.7, "drive_cm_per_s": 20}})
    assert s.target_cm == 12 and s.drive_speed == 0.7 and s.drive_cm_per_s == 20
    s = ApproachSettings.from_config({"approach": {"miss_cm": 3, "min_turn_deg": 7}})
    assert s.miss_cm == 3.0 and s.min_turn_deg == 7.0


# --- a pretend robot: a bottle at some distance and angle -------------------

class World:
    """The bottle is `dist` cm away at `angle` degrees (positive = to the left).
    MOVE forward brings it closer; turning changes the angle (the IMU sees the turn)."""

    def __init__(self, dist=80.0, angle=-20.0, locked=False):
        self.dist, self.angle, self.yaw_now = dist, angle, 0.0
        self.vx = self.wz = 0.0
        self.locked = locked
        self.reads = 0

    # link
    def move(self, vx, vy, wz):
        self.vx, self.wz = vx, wz

    def stop(self):
        self.vx = self.wz = 0.0
        return True

    def is_locked(self):
        return self.locked

    def lock_reason(self):
        return "person" if self.locked else None

    def distance(self):
        self.reads += 1
        if self.vx:
            self.dist = max(0.0, self.dist - 2.0)     # each 0.1 s at speed: 2 cm closer
        return round(self.dist), 0.01 + (self.reads % 10) / 100

    # IMU
    def yaw(self):
        if self.wz:
            step = 3.0 if self.wz > 0 else -3.0
            self.yaw_now += step
            self.angle -= step                          # turning left moves the bottle right
        return self.yaw_now

    # camera
    def look(self):
        if abs(self.angle) > 35:
            return None                                 # out of the picture
        return bottle(offset=-self.angle / 35)


def make(world, **settings):
    ex = Explorer(world, ExploreSettings(settle_s=0, turn_deg_per_s=60), say=lambda m: None, imu=world)
    s = ApproachSettings(target_cm=15, step_cm=20, drive_cm_per_s=200, half_fov_deg=35,
                         camera_right_cm=0, width_k=1e9, **settings)   # camera guess off: ultrasonic only
    return Approach(ex, world.look, s, say=lambda m: None)


def test_drives_up_and_stops_at_target(monkeypatch):
    monkeypatch.setattr("robot.explore.time.sleep", lambda s: None)
    monkeypatch.setattr("robot.approach.time.sleep", lambda s: None)
    w = World(dist=80, angle=-20)                       # 80 cm away, 20 degrees to the right
    assert make(w).run() == "arrived"
    assert w.dist <= 16 and abs(w.angle) < 10           # close, and roughly facing it
    assert w.vx == 0 and w.wz == 0                      # wheels stopped


def test_lost_when_close_finishes_by_ultrasonic(monkeypatch):
    monkeypatch.setattr("robot.approach.time.sleep", lambda s: None)
    w = World(dist=25, angle=0)
    looks = iter([bottle(), None])                     # seen, then slides out of the picture
    ex = Explorer(w, ExploreSettings(settle_s=0), say=lambda m: None, imu=w)
    s = ApproachSettings(target_cm=15, drive_cm_per_s=200, camera_right_cm=0, width_k=1e9)
    assert Approach(ex, lambda: next(looks, None), s, say=lambda m: None).run() == "arrived"
    assert w.dist <= 16 and w.vx == 0


def test_lost_bottle_stops():
    w = World(angle=60)                                 # not in the picture at all
    assert make(w).run() == "lost"
    assert w.vx == 0


def test_one_blurred_picture_is_not_lost(monkeypatch):
    monkeypatch.setattr("robot.approach.time.sleep", lambda s: None)
    w = World(dist=40, angle=0)
    a = make(w)
    calls = []

    def blurred_first():
        calls.append(1)
        return None if len(calls) == 1 else w.look()    # floor run 8: first look blurred

    a.look = blurred_first
    assert a.run() == "arrived"
    assert len(calls) > 2                               # it looked again instead of giving up


def test_person_lock_stops(monkeypatch):
    monkeypatch.setattr("robot.approach.time.sleep", lambda s: None)
    w = World(locked=True)
    assert make(w).run() == "stopped"
    assert w.vx == 0 and w.wz == 0


def test_gives_up_after_max_steps():
    # Real waiting here: each 0.1 s drive step moves the pretend bottle only 2 cm.
    w = World(dist=500, angle=0)
    assert make(w, max_steps=3).run() == "too_many_steps"
    assert w.vx == 0


# --- final creep: the sanitize arm needs the robot ~10 cm from the bottle ---------

CREEP = ApproachSettings(target_cm=10, camera_right_cm=0, width_k=100, width_c=0, final_creep_cm=10)


def sized(dist_cm, offset=0.0):
    """A bottle the camera guesses is dist_cm away (CREEP: cm = 100 / width)."""
    return bottle(offset=offset, width=100 / dist_cm)


def test_creep_is_off_by_default():
    assert creep_cm(sized(17), 17, S) == 0.0


def test_creeps_the_last_bit_when_the_ultrasonic_sees_the_bottle():
    # 2026-12-09: target 10, "arrived" at 17 cm (camera guessed 12)
    assert creep_cm(sized(12), 17, CREEP) == 7.0
    assert creep_cm(sized(10), 10.5, CREEP) == 0.0          # already there


def test_no_creep_when_the_ultrasonic_hits_the_wall_behind():
    assert creep_cm(sized(12), 30, CREEP) == 0.0            # beam slipped past the bottle
    assert creep_cm(sized(12), None, CREEP) == 0.0
    assert creep_cm(None, 17, CREEP) == 0.0


def test_creep_never_more_than_final_creep_cm():
    s = ApproachSettings(target_cm=10, camera_right_cm=0, width_k=100, width_c=0, final_creep_cm=3)
    assert creep_cm(sized(15), 15, s) == 3.0


def test_run_with_creep_ends_at_target(monkeypatch):
    monkeypatch.setattr("robot.approach.time.sleep", lambda s: None)
    w = World(dist=14, angle=0)
    ex = Explorer(w, ExploreSettings(settle_s=0), say=lambda m: None, imu=w)
    s = ApproachSettings(target_cm=10, drive_cm_per_s=200, camera_right_cm=0,
                         width_k=100, width_c=0, final_creep_cm=10)
    a = Approach(ex, lambda: sized(w.dist), s, say=lambda m: None)
    assert a.run() == "arrived"
    assert 8 <= w.dist <= 10 and w.vx == 0                  # crept from 14 to ~10, wheels stopped


# --- camera creep: the ultrasonic missed the bottle (open floor behind) ------------

def near(dist_cm, offset=0.0):
    """A bottle the camera guesses is dist_cm away with width_k=10 (box fits in the picture)."""
    return bottle(offset=offset, width=10 / dist_cm)


CAM_CREEP = ApproachSettings(target_cm=7, camera_right_cm=0, width_k=10, width_c=0,
                             final_creep_cm=12, camera_creep_cm=12, camera_creep_short_cm=1)


def test_camera_creep_is_off_by_default():
    assert final_creep(near(18), 118, ApproachSettings(target_cm=7, camera_right_cm=0, width_k=10, width_c=0, final_creep_cm=12)) == (0.0, "")


def test_camera_creep_when_the_ultrasonic_reads_far_past_the_bottle():
    # floor run 2026-12-10: camera ~18 cm, ultrasonic 118 cm (open floor), stopped at 20 cm
    assert final_creep(near(18), 118, CAM_CREEP) == (10.0, "camera")   # 18 - 7 - 1 short
    assert final_creep(near(18), None, CAM_CREEP) == (10.0, "camera")  # no echo at all


def test_camera_creep_is_capped():
    s = ApproachSettings(target_cm=7, camera_right_cm=0, width_k=10, width_c=0,
                         final_creep_cm=12, camera_creep_cm=5)
    assert final_creep(near(18), 118, s) == (5.0, "camera")


def test_no_camera_creep_when_something_closer_is_in_the_way():
    assert final_creep(near(18), 12, CAM_CREEP) == (0.0, "")   # ultrasonic says 12, camera 18


def test_no_camera_creep_when_the_bottle_is_off_to_the_side():
    assert final_creep(near(18, offset=0.4), 118, CAM_CREEP) == (0.0, "")


def test_no_camera_creep_when_the_bottle_is_cut_off_by_the_edge():
    item = bottle(offset=-0.8, width=10 / 18)       # box from -0.3 off the left edge
    assert final_creep(item, 118, CAM_CREEP) == (0.0, "")


def test_ultrasonic_still_wins_when_it_sees_the_bottle():
    assert final_creep(near(17), 17, CAM_CREEP) == (10.0, "ultrasonic")


# --- steering by the sideways miss (cm), not by a band in the picture -----------------

# Like config.yaml: the camera ahead of the turning centre, stop 7 cm away, "arrived" at 19.
AIM = ApproachSettings(target_cm=7, arrive_margin_cm=12, step_cm=20, half_fov_deg=26, camera_right_cm=0,
                       camera_yaw_deg=0, camera_ahead_cm=15, width_k=1e9)   # camera guess off: ultrasonic only


def beside(left_cm, dist_cm, s=AIM):
    """A bottle left_cm to the left of the robot's centre line (negative = right), dist_cm away."""
    deg = math.degrees(math.atan2(left_cm, dist_cm + s.item_radius_cm))
    return bottle(offset=-deg / s.half_fov_deg)


def test_sideways_miss_in_cm():
    assert sideways_miss_cm(beside(4, 60), 60, AIM) == pytest.approx(4, abs=0.01)
    assert sideways_miss_cm(beside(-3, 25), 25, AIM) == pytest.approx(-3, abs=0.01)
    s = ApproachSettings(camera_right_cm=8, half_fov_deg=26)      # off-centre camera: same answer
    ahead = bottle(offset=wanted_offset(40 + s.item_radius_cm, s))
    assert sideways_miss_cm(ahead, 40, s) == pytest.approx(0, abs=0.01)


def test_lens_behind_the_ultrasonic_and_the_turning_centre():
    # Like the robot since 2026-12-12: lens 20 cm behind the ultrasonic, 8 cm behind the turning centre.
    s = ApproachSettings(half_fov_deg=26, camera_right_cm=0, camera_yaw_deg=0, item_radius_cm=0,
                         camera_back_cm=20, camera_ahead_cm=-8)
    # A bottle 30 cm from the ultrasonic, 10 cm left: the lens sees it 50 cm away.
    seen = bottle(offset=-math.degrees(math.atan2(10, 50)) / 26)
    assert sideways_miss_cm(seen, 30, s) == pytest.approx(10, abs=0.01)
    # The robot turns about a point 42 cm from it, so it must turn MORE than the camera's angle.
    assert robot_turn_deg(seen.offset, 30, s) == pytest.approx(math.degrees(math.atan2(10, 42)), abs=0.01)


def test_small_miss_drives_on():
    assert plan(beside(2, 80), 80, AIM) == ("drive", 20)
    # Offset 0.18 off is outside the old 0.15 band, but at 25 cm it's only ~2.3 cm: drive.
    near = bottle(offset=0.18)
    assert abs(sideways_miss_cm(near, 25, AIM)) < AIM.miss_cm
    assert plan(near, 25, AIM) == ("drive", 18)


def test_miss_too_small_to_turn_for_far_away_is_fixed_closer():
    # Floor run 2026-12-10: ~3.6 cm off from 80 cm in. The turn for that (~2 deg) is smaller
    # than the robot can do: drive closer first...
    assert plan(beside(3.6, 80), 80, AIM)[0] == "drive"
    # ...on the last look before arriving, turn: at least the smallest turn the robot can do.
    assert plan(beside(3.6, 35), 35, AIM) == ("turn", AIM.min_turn_deg)
    assert plan(beside(-3.6, 35), 35, AIM) == ("turn", -AIM.min_turn_deg)


def test_big_miss_turns_by_what_it_needs():
    action, deg = plan(beside(-30, 80), 80, AIM)
    assert action == "turn" and deg == pytest.approx(-17, abs=1)   # right = negative, ~atan(30 / 98)


def test_no_turn_that_would_end_further_off_than_now():
    # 2.6 cm off, 120 cm away: the turn for it (~1 deg) is too small for the robot. Not now.
    assert aim_deg(beside(2.6, 120), 120, AIM) is None
    # At arrival distance 3 cm off needs ~4 deg: half of 6 or more, so a 6 deg turn helps.
    assert aim_deg(beside(3, 19), 19, AIM) == AIM.min_turn_deg


def test_arrived_only_when_lined_up():
    assert plan(beside(1, 19), 19, AIM) == ("arrived", 0.0)
    action, deg = plan(beside(-6, 19), 19, AIM)                      # 6 cm right: the arm would miss
    assert action == "turn" and deg < 0


class OvershootWorld(World):
    """Every turn goes 9 degrees, however little was asked (the real robot coasts)."""

    def yaw(self):
        if self.wz:
            step = 9.0 if self.wz > 0 else -9.0
            self.yaw_now += step
            self.angle -= step
        return self.yaw_now


@pytest.mark.parametrize("start_angle", [5.0, -4.0])
def test_swinging_drives_on_from_the_better_side(monkeypatch, start_angle):
    # 35 cm away the bottle swings between 5 deg left (~3.4 cm) and 4 deg right (~2.7 cm):
    # each 6 deg turn really goes 9. After a few swings it drives on, from the 4 deg side.
    monkeypatch.setattr("robot.explore.time.sleep", lambda s: None)
    monkeypatch.setattr("robot.approach.time.sleep", lambda s: None)
    w = OvershootWorld(dist=35, angle=start_angle)
    ex = Explorer(w, ExploreSettings(settle_s=0, turn_deg_per_s=60), say=lambda m: None, imu=w)
    s = ApproachSettings(target_cm=15, step_cm=20, drive_cm_per_s=200, half_fov_deg=35,
                         camera_right_cm=0, width_k=1e9)
    said = []
    assert Approach(ex, w.look, s, say=said.append).run() == "arrived"
    assert any("swinging" in m for m in said)
    assert w.angle == pytest.approx(-4.0)
    assert w.dist <= 16


def test_lost_right_after_a_turn_turns_back_and_finds_it(monkeypatch):
    """Floor test 2026-12-11: a bottle at the picture's edge vanished after the turn toward it.
    Here the first turn overshoots it out of view; turning back half way finds it again."""
    monkeypatch.setattr("robot.explore.time.sleep", lambda s: None)
    monkeypatch.setattr("robot.approach.time.sleep", lambda s: None)
    w = World(dist=60, angle=-30)                       # near the right edge of the picture
    real_look = w.look
    overshoot = {"done": False}

    def look():
        # The first turn swings past the bottle: it ends up beyond the LEFT edge until turned back.
        if not overshoot["done"] and w.yaw_now < -20:
            overshoot["done"] = True
            w.angle += 45
        return real_look()

    a = make(w)
    a.look = look
    said = []
    a.say = said.append
    assert a.run() == "arrived"
    assert any("turning back" in m for m in said)


def test_finishing_close_up_goes_by_the_ultrasonic_not_the_old_guess(monkeypatch):
    """Floor test 2026-12-11: the camera guessed 27 cm (really 42); after a 20 cm drive the
    bottle left the picture and the robot finished by the stale '7 cm left': 20 cm short."""
    monkeypatch.setattr("robot.explore.time.sleep", lambda s: None)
    monkeypatch.setattr("robot.approach.time.sleep", lambda s: None)
    w = World(dist=42, angle=0)
    looks = iter([bottle(width=0.19), None, None, None])    # camera: ~27 cm (closer than it is), then gone
    ex = Explorer(w, ExploreSettings(settle_s=0), say=lambda m: None, imu=w)
    s = ApproachSettings(target_cm=7, step_cm=20, drive_cm_per_s=200, camera_right_cm=0)
    Approach(ex, lambda: next(looks, None), s, say=lambda m: None).run()
    assert w.dist <= 10
