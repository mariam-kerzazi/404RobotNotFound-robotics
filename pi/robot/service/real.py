"""The real robot behind the monitor feed (robotd.py without --fake). Spec steps 3 and 5.

Fills the feed from the real parts:
  - SerialLink to the ESP32: link, PIR, lock, PIR-off countdown, distance, arm angles
  - PowerMonitor: volts, level, throttled flags, battery %, and power.csv (the only writer)
  - the IMU (BNO055) if it answers: heading
and serves the commands STOP, PIR off/on, and Start cleaning / End mission: the mission
(robot/mission.py) runs in its own thread, see robot/service/real_mission.py.

The camera + AI HAT (step 4) belong to one CameraFeed thread (robot/service/camera_feed.py):
video, boxes, the vision section, "run detection", and the mission's looks all come from it.

If the ESP32 isn't there or stops answering, the feed keeps going with link.esp32 = false
and the program tries to connect again every few seconds.
"""
import logging
import subprocess
import threading
import time
from typing import Callable, Optional

from robot.front_guard import FrontGuard, GuardedLink, PersonStopSettings
from robot.power import PowerMonitor, PowerStatus, throttled_words
from robot.serial_link import LinkError, SerialLink
from robot.service.arm_track import ArmTracker, load_arm_poses
from robot.service.history import History
from robot.service.hub import StateHub
from robot.service.real_mission import LightsLink, MissionJob, Serialized, TrackedArm, thin_path
from robot.service.server import CommandError

log = logging.getLogger(__name__)

JOINTS = ("base", "shoulder", "upper", "wrist", "claw")
PHASES = [{"name": "explore", "built": True}, {"name": "approach", "built": True},
          {"name": "sanitize", "built": True}]
STEP_HZ = 10
RECONNECT_S = 5.0          # try the ESP32 again this often while it's missing
LINK_LOST_S = 2.0          # silent this long = an event (short gaps are normal noise)
OK_MARGIN_V = 0.03         # power: back to "ok" only this far above warn_volts
LEVEL_EVENT_EVERY_S = 30   # power: at most one level-change event this often


def git_version(folder) -> Optional[str]:
    try:
        out = subprocess.run(["git", "-C", str(folder), "rev-parse", "--short", "HEAD"],
                             capture_output=True, text=True, timeout=3)
        return out.stdout.strip() or None
    except (OSError, subprocess.SubprocessError):
        return None


def cpu_temp_c() -> Optional[float]:
    try:
        with open("/sys/class/thermal/thermal_zone0/temp", encoding="ascii") as f:
            return round(int(f.read().strip()) / 1000.0, 1)
    except (OSError, ValueError):
        return None


def arm_poses() -> dict:
    return load_arm_poses()


class LevelFilter:
    """Power level with hysteresis (spec section 10, step 3).

    PowerMonitor switches ok <-> low exactly at warn_volts, so a voltage sitting on the line
    flips at every check. Here: once low, it says "ok" again only above warn_volts + margin.
    "critical" always passes straight through: it's the one that must never wait.
    """

    def __init__(self, warn_volts: float, margin: float = OK_MARGIN_V):
        self.warn_volts = warn_volts
        self.margin = margin
        self.level: Optional[str] = None

    def update(self, status: PowerStatus) -> str:
        new = status.level
        if (new == "ok" and self.level in ("low", "critical") and status.volts is not None
                and status.volts < self.warn_volts + self.margin):
            new = "low"
        self.level = new
        return new


class RealRobot:
    def __init__(self, config: dict, name: str = "robot1", history_dir=None,
                 link: Optional[SerialLink] = None, power: Optional[PowerMonitor] = None,
                 imu=None, find_imu: Optional[Callable[[], object]] = None,
                 version: Optional[str] = None, temp_reader: Callable[[], Optional[float]] = cpu_temp_c,
                 make_camera: Optional[Callable[[Callable[[dict], None]], object]] = None,
                 runner_class=None):
        self.config = config
        self.name = name
        self.link = link or SerialLink.from_config(config)
        self.power = power or PowerMonitor.from_config(config)
        self.imu = imu
        self._find_imu = find_imu          # called at start if no imu was given
        self._read_temp = temp_reader
        self.hub = StateHub(name, version=version)
        self.history = History(name, history_dir, on_event=lambda e: self.hub.publish("event", e))
        self.levels = LevelFilter(self.power.warn_volts)
        self.arm = ArmTracker(self.link, poses=arm_poses())   # missions move the arm through this

        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._link_up = False              # the link is open (it may still go quiet)
        self._last_try = 0.0
        self._connect_failed = False
        self._quiet_since: Optional[float] = None
        self._lost_reported = False
        self._last_ping = 0.0
        self._ping_ms: Optional[float] = None
        self._last_lock: Optional[str] = None
        self._last_power = 0.0
        self._last_level: Optional[str] = None
        self._last_level_event = -1e9
        self._pending_level: Optional[PowerStatus] = None
        self._imu_ok = False
        self._heading: Optional[float] = None
        self.lights = {"strip": None, "arm": None}   # only what we commanded; None = unknown
        self.stop_requests = 0             # STOP presses so far: anything waiting to start the robot
                                           # by itself (autostart.py) must give up when this changes
        # Camera (step 4): make_camera(on_vision) -> CameraFeed, or None = no camera.
        self._make_camera = make_camera
        self.camera = None
        self.camera_error: Optional[str] = None
        # A person close in FRONT (webcam) stops the robot too; the PIR lock only sees behind it.
        self.guard = FrontGuard(PersonStopSettings.from_config(config), on_stop=self._front_stop)
        # Missions (step 5): one job at a time; runner_class is swapped out in the tests.
        self._runner_class = runner_class
        self.job: Optional[MissionJob] = None
        self.mission_end_time: Optional[float] = None
        self._missions_run = 0

    # ------------------------------------------------------------------ run

    def start(self) -> None:
        self.history.event("boot", f"robot program {self.hub.version or ''}".strip())
        if self.imu is None and self._find_imu is not None:
            self.imu = self._find_imu()
            log.info("IMU: %s", "found" if self.imu else "not found (no heading)")
        if self.imu is not None:
            self.imu = Serialized(self.imu)   # the state thread and a mission both read it
        self.hub.set("mission", {"state": "idle", "phases": PHASES})
        self._start_camera()
        self._connect(time.monotonic())
        self._thread = threading.Thread(target=self._loop, name="robot-state", daemon=True)
        self._thread.start()

    def close(self) -> None:
        job = self.job
        if job is not None and job.active:
            job.stop_flag.set()
            job.join(timeout=3)
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2)
        if self.camera is not None:
            self.camera.stop()
        self.power.stop()
        self.link.close()                  # sends STOP
        if self.imu is not None:
            try:
                self.imu.close()
            except Exception:
                pass

    def _loop(self) -> None:
        period = 1.0 / STEP_HZ
        while not self._stop.wait(period):
            try:
                self.step(time.monotonic())
            except Exception:
                log.exception("robot state step failed")

    # ------------------------------------------------------------------ one step

    def step(self, now: float) -> None:
        if not self._link_up and now - self._last_try >= RECONNECT_S:
            self._connect(now)
        if self._link_up and now - self._last_ping >= 1.0:
            self._last_ping = now
            rtt = self.link.ping(timeout=0.3)
            self._ping_ms = round(rtt * 1000, 1) if rtt is not None else None
        with self._lock:
            self._link_state(now)
            self._safety()
            if now - self._last_power >= self.power.check_every_s or not self._last_power:
                self._last_power = now
                self._power(now)
            self._sensors()
            self._arm_lights()
            self._vision()
            if self.job is not None and self.job.active:
                self.publish_mission()          # elapsed_s ticks
                self._map_state()

    def _connect(self, now: float) -> None:
        self._last_try = now
        try:
            self.link.open()
        except LinkError as e:
            if not self._connect_failed:     # say it once, not every 5 s
                log.warning("ESP32 not reachable: %s (trying again every %.0f s)", e, RECONNECT_S)
            self._connect_failed = True
            return
        self._connect_failed = False
        self._link_up = True
        self._quiet_since = None
        log.info("ESP32 connected (firmware %s)", self.link.firmware_version)

    def _link_state(self, now: float) -> None:
        alive = self._link_up and self.link.is_alive()
        if alive:
            if self._lost_reported:
                self.history.event("link_back", f"ESP32 {self.link.firmware_version or ''}".strip())
                self._lost_reported = False
            self._quiet_since = None
        else:
            if self._quiet_since is None:
                self._quiet_since = now
            if not self._lost_reported and now - self._quiet_since >= LINK_LOST_S:
                self._lost_reported = True
                self.history.event("link_lost", "ESP32 silent")
            reader = getattr(self.link, "_reader", None)
            if self._link_up and (reader is None or not reader.is_alive()):
                # The port itself failed (unplugged): close it, connect again later.
                self._link_up = False
                try:
                    self.link.close()
                except Exception:
                    pass
        self.hub.set("link", {"esp32": alive, "ping_ms": self._ping_ms if alive else None,
                              "esp32_version": self.link.firmware_version})

    def _safety(self) -> None:
        alive = self._link_up and self.link.is_alive()
        reason = self.link.lock_reason() if alive else None
        by_pir = bool(reason)
        if reason == "":                    # not locked by the ESP32: the front camera stop?
            reason = self.guard.reason()
        if reason != self._last_lock and self._last_lock is not None and reason is not None:
            self.history.event("lock" if reason else "unlock", reason or "")
            if reason == "person":
                self.history.event("person_seen", "PIR" if by_pir else "front camera")
        if reason is not None:
            self._last_lock = reason
        if reason:                          # the ESP32 turns the lights off when it locks
            self.lights = {"strip": 0, "arm": 0}
        pir_on = self.link.pir_lock_on() if alive else None
        self.hub.set("safety", {
            "pir": self.link.pir() if alive else None,
            "locked": None if reason is None else bool(reason),
            "lock_reason": reason or None,
            "pir_lock_on": pir_on,
            "pir_off_left_s": self.link.pir_lock_back_in_s() if pir_on is False else None,
        }, max_age_s=3)

    def _power(self, now: float) -> None:
        status = self.power.check()        # also writes power.csv once a minute
        level = self.levels.update(status) if status.level != "unknown" else "unknown"
        if level != self._last_level:
            if self._last_level is not None and level != "unknown":
                self._pending_level = status
            self._last_level = level
            if level == "critical":
                self._power_critical(status)
        # One event per change, at most every LEVEL_EVENT_EVERY_S; critical goes out at once.
        if self._pending_level is not None and (
                level == "critical" or now - self._last_level_event >= LEVEL_EVENT_EVERY_S):
            s = self._pending_level
            self._pending_level = None
            self._last_level_event = now
            v = f"{s.volts:.2f} V " if s.volts is not None else ""
            self.history.event("power_level", f"{v}{level.upper()}" + (f" ({s.reason})" if s.reason else ""))
        job = self.job
        if job is not None and job.active and status.volts is not None:
            job.min_volts = status.volts if job.min_volts is None else min(job.min_volts, status.volts)
        flags = status.flags
        battery = getattr(self.power, "battery", None)
        self.hub.set("power", {
            **(battery.as_dict() if battery is not None else {}),
            "volts": round(status.volts, 3) if status.volts is not None else None,
            "level": None if level == "unknown" else level,
            "undervolt_now": status.undervolt_now if flags is not None else None,
            "undervolt_since_boot": bool(flags & 0x10000) if flags is not None else None,
            "cpu_temp_c": self._read_temp(),
            "throttled_flags": throttled_words(flags), "throttled_raw": hex(flags) if flags is not None else None,
            "low_v": self.power.warn_volts, "critical_v": self.power.critical_volts,
        }, max_age_s=self.power.check_every_s * 2.5)

    def _power_critical(self, status: PowerStatus) -> None:
        """Critical power: wheels stopped, lights off (spec: "critical" = stop, lights off)."""
        log.error("Power critical (%s): stopping, lights off", status.describe())
        self._all_off()

    def _sensors(self) -> None:
        cm, age = self.link.distance() if self._link_up else (None, None)
        if self.imu is not None:
            try:
                self._heading = round(self.imu.yaw(), 1)
                if not self._imu_ok:
                    log.info("IMU answering")
                self._imu_ok = True
            except Exception as e:      # IMUError, OSError: wires
                if self._imu_ok:
                    log.warning("IMU stopped answering: %s", e)
                self._imu_ok, self._heading = False, None
        self.hub.set("sensors", {
            "distance_cm": cm if (cm is not None and age is not None and age < 1.0) else None,
            "heading_deg": self._heading,
            "imu": self._imu_ok if self.imu is not None else False,
        }, max_age_s=2)

    def _arm_lights(self) -> None:
        self.hub.set("arm", self.arm.feed())
        self.hub.set("lights", {"strip": self.lights["strip"], "arm": self.lights["arm"], "max": 255})

    # ------------------------------------------------------------------ camera (step 4)

    def _start_camera(self) -> None:
        if self._make_camera is None:
            self.camera_error = "no camera in this robot program"
            return
        try:
            camera = self._make_camera(self._on_vision)
            camera.start()
        except Exception as e:              # no webcam / AI HAT: everything else still works
            self.camera_error = f"camera / AI HAT did not start: {e}"
            log.error("%s", self.camera_error)
            self.history.event("error", self.camera_error)
            return
        self.camera = camera
        log.info("Camera feed running")

    def _on_vision(self, msg: dict) -> None:
        """Every AI result, in the camera's thread. The person stop goes first."""
        self.guard.see([p["box"] for p in msg["people"]])
        self.hub.publish("vision", msg)

    def _front_stop(self, reason: str) -> None:
        """The front guard started blocking: everything off. Called from the camera thread or the
        state thread with the guard's lock held, so it must not take self._lock."""
        job = self.job
        if job is None or not job.active:
            return                         # nothing is moving, and no light is on
        problems = self._all_off()
        try:
            self.link.arm_stop()
        except LinkError as e:
            problems.append(f"arm ({e})")
        if problems:
            log.error("front stop: ESP32 did not take: %s", ", ".join(problems))

    def _vision(self) -> None:
        if self.camera is None:
            self.hub.set("vision", {"ai_fps": None, "video_fps": None, "people_now": None,
                                    "items_now": None, "camera_error": self.camera_error})
            return
        self.hub.set("vision", self.camera.status(), max_age_s=3)

    def _camera_problem(self) -> Optional[str]:
        if self.camera is None:
            return self.camera_error or "no camera"
        return self.camera.status().get("camera_error")

    # ------------------------------------------------------------------ feed extras

    def video_frames(self, closing: threading.Event):
        return self.camera.frames(closing) if self.camera is not None else None

    def _map_state(self) -> None:
        m = self.map_json()
        self.hub.set("map", {"seq": m["seq"], "pose": m["pose"]})

    def map_json(self) -> dict:
        job = self.job
        ex = job.explorer if job is not None else None
        if ex is None:
            return {"note": "no mission since the robot program started",
                    "seq": self._missions_run, "path": [], "obstacles": [], "pose": None}
        poses, points = list(ex.map.poses), list(ex.map.points)
        p = ex.pose
        return {"note": "dead reckoning (wheel timing + IMU heading): drifts, cm",
                # changes whenever the map grows, and for every new mission
                "seq": self._missions_run * 1_000_000 + len(poses) + len(points),
                "path": thin_path(poses), "obstacles": [[round(x, 1), round(y, 1)] for x, y in points],
                "pose": {"x_cm": round(p.x, 1), "y_cm": round(p.y, 1), "heading_deg": round(p.heading, 1)}
                if job.active else None}

    # ------------------------------------------------------------------ missions

    def _on_light(self, which: str, level: int) -> None:
        self.lights[which] = level

    def _mission_safe(self) -> Optional[str]:
        """The mission's extra check before and while moving (the ESP32 lock is checked anyway)."""
        if self._last_level == "critical":
            return "Pi power critical"
        return None

    def _new_explorer(self):
        from robot.explore import Explorer, ExploreSettings
        link = GuardedLink(LightsLink(self.link, self._on_light), self.guard)
        return Explorer(link, ExploreSettings.from_config(self.config),
                        safe_to_move=self._mission_safe, say=lambda m: log.info("explore: %s", m), imu=self.imu)

    def _new_runner(self, explorer, look_items, should_stop, on_event):
        runner_class = self._runner_class
        if runner_class is None:
            from robot.mission import MissionRunner as runner_class
        arm = TrackedArm(self.arm, GuardedLink(self.link, self.guard), arm_poses())
        return runner_class(explorer, look_items, arm, self.config, say=lambda m: log.info("mission: %s", m),
                            should_stop=should_stop, on_event=on_event)

    def publish_mission(self) -> None:
        job = self.job
        if job is not None:
            self.hub.set("mission", job.feed())

    def mission_ended(self, job: MissionJob, result: str) -> None:
        """Called by the mission thread when the runner returns (or fails to start)."""
        end = time.time()
        with self._lock:
            self.mission_end_time = end
            record = job.finish(result, end)
            self.publish_mission()
        self.history.add_mission(record)
        self.history.event("mission_end", f"{result}: {job.items_sanitized} sanitized, "
                                          f"{job.items_found} found")
        log.info("Mission %s ended: %s", job.id, result)

    # ------------------------------------------------------------------ commands

    def _all_off(self) -> list:
        """STOP, strip off, arm light off. Returns what the ESP32 didn't take."""
        problems = []
        if not self._link_up:
            return ["ESP32 not connected (its 300 ms watchdog stops the wheels anyway)"]
        if not self.link.stop():
            problems.append("wheels")
        for name, key, action in (("strip", "strip", lambda: self.link.light(0)),
                                  ("arm light", "arm", lambda: self.link.arm_light(0))):
            try:
                action()
                self.lights[key] = 0
            except LinkError as e:
                problems.append(f"{name} ({e})")
        return problems

    def stop(self) -> dict:
        self.stop_requests += 1
        job = self.job
        if job is not None and job.active:
            job.stop_flag.set()                # the mission's drive loops see it within ~0.1 s
        problems = self._all_off()
        self.history.event("stop", "panel")
        if problems:
            raise CommandError(503, "ESP32 did not take: " + ", ".join(problems))
        return {"stopped": True}

    def mission_start(self) -> dict:
        with self._lock:
            if self.job is not None and self.job.active:
                raise CommandError(409, "a mission is already running")
            if not (self._link_up and self.link.is_alive()):
                raise CommandError(503, "ESP32 not connected")
            reason = self.link.lock_reason()
            if reason:
                raise CommandError(409, f"robot is locked ({reason})")
            if self.guard.reason() == "person":
                raise CommandError(409, "robot is locked (person close in front)")
            if self.imu is None or not self._imu_ok:
                raise CommandError(409, "no IMU heading: the mission's turns need it")
            if self._last_level == "critical":
                raise CommandError(409, "Pi power is critical")
            problem = self._camera_problem()
            if problem:
                raise CommandError(409, f"camera not working: {problem}")
            if self.guard.reason():
                raise CommandError(409, "camera not working: no new pictures")
            self._missions_run += 1
            self.mission_end_time = None
            job = MissionJob(self, time.strftime("%Y%m%d-%H%M%S"), self.camera.look_items,
                             make_runner=self._new_runner, make_explorer=self._new_explorer)
            self.job = job
            self.publish_mission()
        self.history.event("mission_start", "cleaning")
        job.start()
        return {"mission": job.id}

    def mission_stop(self) -> dict:
        job = self.job
        if job is None or not job.active:
            raise CommandError(409, "no mission is running")
        self.history.event("mission_stop", "panel")
        return self.stop()

    def set_pir(self, on: bool) -> dict:
        if not (self._link_up and self.link.is_alive()):
            raise CommandError(503, "ESP32 not connected")
        try:
            self.link.set_pir_lock(on)
        except LinkError as e:
            raise CommandError(503, str(e))
        self.history.event("pir_on" if on else "pir_off", "panel")
        return {"pir_lock_on": on}

    def detect(self) -> dict:
        problem = self._camera_problem()
        if problem:
            raise CommandError(503, f"camera not working: {problem}")
        from robot.vision import is_cup_or_bottle
        people, everything, _ = self.camera.latest()
        items = [i for i in everything if is_cup_or_bottle(i)]
        blocking = [i for i in everything if not is_cup_or_bottle(i)]
        found = ", ".join(f"{i.label} {i.score:.2f}" for i in items) or "no items"
        detail = f"{len(people)} people, {found}" + (
            "; obstacles: " + ", ".join(f"{i.label} {i.score:.2f}" for i in blocking) if blocking else "")
        self.history.event("detect", detail)
        return {"people": len(people), "items": len(items), "detail": detail}
