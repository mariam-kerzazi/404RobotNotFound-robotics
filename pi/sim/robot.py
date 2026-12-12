"""A fake robot for the simulator. It answers the same calls the real code makes:

SimRobot  - like robot.serial_link.SerialLink: move, move_for, stop, distance, light, ...
SimIMU    - like robot.imu.BNO055: yaw()
SimClock  - stands in for the `time` module: monotonic() and sleep(). Sleeping moves the
            simulated robot forward in time, so nothing really waits.

Use it by swapping the `time` module inside the code under test:

    clock = SimClock()
    bot = SimRobot(room, clock)
    robot.explore.time = clock      # the explorer now runs on simulated time

The robot is a 30 x 22 cm rectangle (length x width incl. the arm), its centre is
its position. The ultrasonic sensor sits at the front middle.
"""
import math
import random
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

from sim.world import Room


def wrap(angle_deg: float) -> float:
    return (angle_deg + 180.0) % 360.0 - 180.0


@dataclass
class SimSettings:
    """How the fake robot behaves. The defaults match config.yaml on 2026-12-09."""
    cm_per_s_at_full: float = 17 / 0.6     # drive_cm_per_s / drive_speed
    deg_per_s_at_full: float = 58 / 0.5    # turn_deg_per_s / turn_speed
    length_cm: float = 30.0
    width_cm: float = 22.0
    lease_s: float = 0.3                   # the ESP32 stops if MOVE isn't repeated within this
    sonar_every_s: float = 0.1             # DIST arrives 10 times a second
    sonar_half_cone_deg: float = 10.0      # the ultrasonic "sees" a cone, not a thin line
    sonar_max_cm: float = 400.0            # farther = no echo = -1
    coast_s: float = 0.08                  # keeps rolling this long after STOP (~5 deg of a turn)
    # Ways the real robot differs from what the code believes (0 / 1.0 = perfect):
    drive_scale: float = 1.0               # 0.9 = really drives 10 % less than timed
    turn_scale: float = 1.0
    sonar_noise_cm: float = 0.0
    drift_deg_per_m: float = 0.0           # heading creep while driving straight
    seed: int = 0
    # Fake camera, for where a soft obstacle's bottom edge shows up in the picture (the
    # real camera, measured 2026-12-12).
    camera_height_cm: float = 28.0
    camera_tilt_deg: float = 16.0          # looking this far down
    camera_back_cm: float = 20.0           # the lens is this far behind the robot's front (measured 2026-12-12)
    camera_half_vfov_deg: float = 15.0     # 16:9 picture with half_fov_deg 26 across


class SimClock:
    """Fake time. Anything registered with on_tick() is stepped as time passes."""

    def __init__(self, dt: float = 0.01):
        self.t = 0.0
        self.dt = dt
        self._tickers = []

    def on_tick(self, fn) -> None:
        self._tickers.append(fn)

    def monotonic(self) -> float:
        return self.t

    def time(self) -> float:
        return self.t

    def sleep(self, seconds: float) -> None:
        if seconds <= 0:
            return
        end = self.t + seconds
        while self.t < end - 1e-9:
            step = max(min(self.dt, end - self.t), 1e-6)
            self.t += step
            for fn in self._tickers:
                fn(step)


@dataclass
class TruePose:
    x: float = 0.0
    y: float = 0.0
    heading: float = 0.0


class SimRobot:
    """The fake ESP32 + wheels + ultrasonic. True position in self.pose; never shown to the code under test."""

    def __init__(self, room: Room, clock: SimClock, settings: Optional[SimSettings] = None):
        self.room = room
        self.clock = clock
        self.s = settings or SimSettings()
        self.rng = random.Random(self.s.seed)
        self.pose = TruePose()
        self.path: List[Tuple[float, float]] = [(0.0, 0.0)]
        self.command = (0.0, 0.0, 0.0)
        self.lease_until = 0.0
        self.bumps = 0                 # how many times it drove into something
        self._bumping = False
        self.light_level = 0
        self.lit_moving_s = 0.0        # seconds spent moving with the light bar on / off
        self.dark_moving_s = 0.0
        self.arm_light_level = 0
        self.arm = [90, 90, 90, 90, 90]
        self.arm_log: List[Tuple[float, Tuple[int, ...], int, int]] = []
        self._arm_ms = 0
        self.last_error: Optional[str] = None
        self._sonar_cm = -1
        self._sonar_at = -1.0
        self.locked_reason: Optional[str] = None
        clock.on_tick(self._tick)

    # ----- the SerialLink calls -----

    def move(self, vx: float, vy: float, wz: float) -> None:
        clamp = lambda v: max(-1.0, min(1.0, v))
        self.command = (clamp(vx), clamp(vy), clamp(wz))
        self.lease_until = self.clock.monotonic() + self.s.lease_s

    def stop(self) -> bool:
        # The real robot rolls on a little after STOP (that's why the explorer cuts the
        # motors imu_stop_early_deg early): keep the last command for coast_s more.
        self.lease_until = min(self.lease_until, self.clock.monotonic() + self.s.coast_s)
        return True

    def move_for(self, vx: float, vy: float, wz: float, seconds: float) -> None:
        end = self.clock.monotonic() + seconds
        try:
            while end - self.clock.monotonic() > 1e-6:    # (a tiny leftover would loop forever)
                self.move(vx, vy, wz)
                self.clock.sleep(min(0.1, end - self.clock.monotonic()))
        finally:
            self.stop()

    def distance(self) -> Tuple[Optional[int], Optional[float]]:
        if self._sonar_at < 0:
            return None, None
        return self._sonar_cm, self.clock.monotonic() - self._sonar_at

    def is_locked(self) -> bool:
        return self.locked_reason is not None

    def lock_reason(self) -> Optional[str]:
        return self.locked_reason

    def is_alive(self) -> bool:
        return True

    def light(self, level: int) -> None:
        self.light_level = int(level)

    def arm_light(self, level: int) -> None:
        self.arm_light_level = int(level)

    def arm_move(self, angles, ms: int = 0) -> None:
        """Like the ESP32: refused while locked; otherwise it goes there (no arm physics)."""
        if self.locked_reason is not None:
            self.last_error = f"locked {self.locked_reason}"
            return
        self.arm = [int(a) for a in angles]
        self._arm_ms = ms
        # What happened, for the tests: (time, angles, arm LED level, light bar level)
        self.arm_log.append((self.clock.t, tuple(self.arm), self.arm_light_level, self.light_level))

    def arm_angles(self):
        return tuple(self.arm)

    def wait_arm(self, timeout: float = 15.0) -> bool:
        self.clock.sleep(self._arm_ms / 1000.0)   # the move takes its time
        self._arm_ms = 0
        return self.locked_reason is None

    def item_ahead(self, max_cm: float = 40.0, margin_cm: float = 8.0) -> bool:
        """Fake camera: True when a cup/bottle is in the robot's path (it would hit it if it went
        straight on, or brush it turning: margin_cm) and no more than max_cm past its front. The real camera can
        tell this from where the box is in the picture plus its distance guess.
        (No AI here: the simulator knows where the items are.)"""
        p = self.pose
        h = math.radians(p.heading)
        for it in self.room.items:
            dx, dy = it.x - p.x, it.y - p.y
            forward = dx * math.cos(h) + dy * math.sin(h)            # along the robot
            sideways = -dx * math.sin(h) + dy * math.cos(h)          # left of the robot
            gap_ahead = forward - self.s.length_cm / 2 - it.radius
            in_path = abs(sideways) <= self.s.width_cm / 2 + it.radius + margin_cm
            if in_path and -it.radius <= gap_ahead <= max_cm:
                return True
        return False

    def camera_items(self, half_fov_deg: float = 26.0, width_k: float = 8.26, width_c: float = -21.3,
                     max_cm: float = 200.0, min_gap_cm: float = 12.0) -> list:
        """Fake camera + AI: the cups/bottles in view, as boxes like robot.vision.Item.
        The camera sits camera_back_cm behind the middle of the robot's front, looking straight ahead (so use
        camera_right_cm 0 and camera_yaw_deg 0 with it). Box width follows the same rule the
        real code reads distance with: width = width_k / (gap - width_c). Closer than
        min_gap_cm only the cap shows, and the real AI doesn't find it: neither does this."""
        from robot.vision import Item as SeenItem
        p = self.pose
        h = math.radians(p.heading)
        cx = p.x + self.s.length_cm / 2 * math.cos(h)
        cy = p.y + self.s.length_cm / 2 * math.sin(h)
        seen = []
        for it in self.room.items:
            dx, dy = it.x - cx, it.y - cy
            forward = dx * math.cos(h) + dy * math.sin(h)
            left = -dx * math.sin(h) + dy * math.cos(h)
            gap = forward - it.radius
            if gap < min_gap_cm or gap > max_cm:
                continue
            # hidden behind a wall?
            bearing = math.degrees(math.atan2(dy, dx))
            if self.room.ray(cx, cy, bearing, math.hypot(dx, dy), hit_items=False) < math.hypot(dx, dy) - it.radius:
                continue
            offset = -math.degrees(math.atan2(left, forward + self.s.camera_back_cm)) / half_fov_deg
            width = width_k / max(gap - width_c, 1.0)
            centre = (offset + 1) / 2
            x0, x1 = centre - width / 2, centre + width / 2
            if x1 <= 0 or x0 >= 1:
                continue                   # outside the picture
            seen.append(SeenItem(it.label, 0.9, (max(0.0, x0), 0.3, min(1.0, x1), 0.8)))
        seen += self._camera_obstacles(cx, cy, h, half_fov_deg, max_cm)
        return seen

    def _camera_obstacles(self, cx: float, cy: float, h: float, half_fov_deg: float,
                          max_cm: float) -> list:
        """Soft obstacles (bags) in view. The box spans the angles the bag covers; its bottom
        is where the floor at the bag's near side is seen by a camera camera_height_cm up,
        tilted down: the closer, the lower in the picture (1.0 = cut off by the bottom edge)."""
        from robot.vision import Item as SeenItem
        seen = []
        for ob in self.room.obstacles:
            dx, dy = ob.x - cx, ob.y - cy
            forward = dx * math.cos(h) + dy * math.sin(h)
            left = -dx * math.sin(h) + dy * math.cos(h)
            centre_cm = math.hypot(dx, dy)
            gap = centre_cm - ob.radius               # camera to the bag's near side
            if forward <= 0 or gap > max_cm:
                continue
            bearing = math.degrees(math.atan2(dy, dx))
            if self.room.ray(cx, cy, bearing, centre_cm, hit_items=False) < gap:
                continue                   # hidden behind a wall
            # Angles right of straight ahead (as offset counts them): centre +- half its size.
            angle = -math.degrees(math.atan2(left, forward))
            half = math.degrees(math.asin(min(1.0, ob.radius / centre_cm)))
            x0 = ((angle - half) / half_fov_deg + 1) / 2
            x1 = ((angle + half) / half_fov_deg + 1) / 2
            if x1 <= 0 or x0 >= 1:
                continue                   # outside the picture
            down_deg = math.degrees(math.atan2(self.s.camera_height_cm, max(gap, 0.1) + self.s.camera_back_cm))
            down_deg -= self.s.camera_tilt_deg
            bottom = max(0.0, min(1.0, 0.5 + 0.5 * down_deg / self.s.camera_half_vfov_deg))
            seen.append(SeenItem(ob.label, 0.8, (max(0.0, x0), 0.2, min(1.0, x1), bottom)))
        return seen

    # ----- the simulation itself -----

    def outline(self, pose: Optional[TruePose] = None) -> List[Tuple[float, float]]:
        """The robot's four corners in the room."""
        p = pose or self.pose
        c, s = math.cos(math.radians(p.heading)), math.sin(math.radians(p.heading))
        hl, hw = self.s.length_cm / 2, self.s.width_cm / 2
        return [(p.x + c * fx - s * fy, p.y + s * fx + c * fy)
                for fx, fy in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]

    def _tick(self, dt: float) -> None:
        now = self.clock.monotonic()
        vx, vy, wz = self.command if now <= self.lease_until else (0.0, 0.0, 0.0)
        if (vx, vy, wz) != (0.0, 0.0, 0.0):
            self._drive(vx, vy, wz, dt)
            if self.light_level > 0:
                self.lit_moving_s += dt          # moving with the light bar on
            else:
                self.dark_moving_s += dt
        if now - self._sonar_at >= self.s.sonar_every_s - 1e-9:
            self._sonar_cm = self._read_sonar()
            self._sonar_at = now

    def _drive(self, vx: float, vy: float, wz: float, dt: float) -> None:
        p = self.pose
        speed = self.s.cm_per_s_at_full * self.s.drive_scale
        fwd, left = vx * speed * dt, vy * speed * dt
        turn = wz * self.s.deg_per_s_at_full * self.s.turn_scale * dt
        turn += self.s.drift_deg_per_m * math.hypot(fwd, left) / 100.0
        h = math.radians(p.heading)
        new = TruePose(p.x + fwd * math.cos(h) - left * math.sin(h),
                       p.y + fwd * math.sin(h) + left * math.cos(h),
                       wrap(p.heading + turn))
        if self.room.touches(self.outline(new)):
            if not self._bumping:
                self.bumps += 1
            self._bumping = True
            return                       # wheels spin, robot stays put
        self._bumping = False
        self.pose = new
        if math.hypot(new.x - self.path[-1][0], new.y - self.path[-1][1]) >= 2.0:
            self.path.append((new.x, new.y))

    def _read_sonar(self) -> int:
        p = self.pose
        h = math.radians(p.heading)
        sx = p.x + self.s.length_cm / 2 * math.cos(h)
        sy = p.y + self.s.length_cm / 2 * math.sin(h)
        cone = self.s.sonar_half_cone_deg
        nearest = min(self.room.ray(sx, sy, p.heading + a, self.s.sonar_max_cm + 1)
                      for a in (-cone, -cone / 2, 0.0, cone / 2, cone))
        if nearest > self.s.sonar_max_cm:
            return -1
        if self.s.sonar_noise_cm:
            nearest += self.rng.gauss(0, self.s.sonar_noise_cm)
        return max(2, int(round(nearest)))


class SimIMU:
    """The BNO055 stand-in: the robot's true heading, counter-clockwise positive."""

    def __init__(self, robot: SimRobot):
        self.robot = robot

    def yaw(self) -> float:
        return wrap(self.robot.pose.heading)
