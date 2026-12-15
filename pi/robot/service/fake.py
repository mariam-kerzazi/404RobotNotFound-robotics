"""A pretend robot for building and testing the monitor panel on a laptop (robotd.py --fake).

What's real: the SerialLink code, talking to the fake ESP32 from tests/fake_esp32.py,
so PIR, lock, the PIR-off countdown, distance, arm angles and light levels travel the
same way they will on the robot.
What's simulated: power, heading, the camera (a drawn test picture), detections,
the cleaning mission (explore -> approach -> sanitize "not built") and its map.
Every so often "a person walks by": the fake ESP32 locks and the mission pauses.

It serves the same feed as the real robot, so the panel can't tell the difference,
apart from "version": "fake".
"""
import logging
import math
import random
import threading
import time
from collections import deque
from typing import Iterator, Optional

from robot.explore import Pose, wrap
from robot.power import classify, throttled_words
from robot.serial_link import LinkError, SerialLink
from robot.service.arm_track import ArmTracker, load_arm_poses
from robot.service.history import History
from robot.service.hub import StateHub
from robot.service.server import CommandError

log = logging.getLogger(__name__)

REACH = (90, 100, 70, 90, 60)   # fake only: "reach for the item"; upper <= 90 (the real servo can't hold more)
JOINTS = ("base", "shoulder", "upper", "wrist", "claw")
PHASES = [{"name": "explore", "built": True}, {"name": "approach", "built": True},
          {"name": "sanitize", "built": False}]
DRIVE_CM_S = 17.0
TURN_DEG_S = 45.0
EXPLORE_S = 20.0      # explore this long, then "find" a bottle
APPROACH_S = 8.0
STEP_HZ = 10


class FakeRobot:
    def __init__(self, name: str = "robot1", history_dir=None, person_every_s: Optional[float] = 75.0,
                 seed: Optional[int] = None, still: bool = False):
        from tests.fake_esp32 import FakeEsp32   # fake mode only

        self.name = name
        self.esp = FakeEsp32(distance_cm=120)
        self.link = SerialLink("fake-esp32", ready_timeout_s=2.0, link_timeout_s=1.5,
                               serial_factory=lambda: self.esp)
        self.hub = StateHub(name, version="fake")
        self.park = tuple(load_arm_poses()["park"])   # the taught park in pi/arm_poses.yaml
        self.arm = ArmTracker(self.link, poses={"park": self.park, "reach": REACH})
        self._park_at = None          # fake: park the arm again at this time
        self.stop_requests = 0        # STOP presses so far (autostart.py gives up when it changes)
        self.history = History(name, history_dir, on_event=lambda e: self.hub.publish("event", e))
        self.person_every_s = person_every_s
        self.still = still             # the camera scene never moves (for checking box alignment)
        self._rand = random.Random(seed)
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self.t0 = time.monotonic()

        self.mission: Optional[dict] = None
        self.pose = Pose()
        self.path = []
        self.obstacles = []
        self.map_seq = 0
        self._drive = None             # explore: ("drive", seconds left) or ("turn", degrees left)
        self._last_path_t = 0.0

        self._power_level = None
        self._last_power = 0.0
        self._last_lock = None
        self._person_at = time.monotonic() + (person_every_s or 0)
        self._person_until = 0.0
        self._clear_at = None
        self._ping_ms = None
        self._last_ping = 0.0
        self._vision = {"people": [], "items": []}
        self._vision_times = deque(maxlen=20)
        self._video_viewers = 0
        self._video_fps = None

    # ------------------------------------------------------------------ run

    def start(self) -> None:
        self.link.open()
        self.arm.move(self.park)
        self.history.event("boot", "fake robot")
        self._thread = threading.Thread(target=self._loop, name="fake-robot", daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2)
        self.link.close()

    def _loop(self) -> None:
        period = 1.0 / STEP_HZ
        last = time.monotonic()
        while not self._stop.wait(period):
            now = time.monotonic()
            try:
                self.step(now, now - last)
            except Exception:
                log.exception("fake robot step failed")
            last = now

    # ------------------------------------------------------------------ one step

    def step(self, now: float, dt: float) -> None:
        t = now - self.t0
        if now - self._last_ping >= 1.0:          # outside the lock: it waits up to 0.3 s
            self._last_ping = now
            rtt = self.link.ping(timeout=0.3)
            self._ping_ms = round(rtt * 1000, 1) if rtt is not None else None
        with self._lock:
            self._people(now)
            self._safety()
            self._mission(now, dt)
            if now - self._last_power >= 1.0:     # a real sensor isn't read 10 times a second
                self._last_power = now
                self._power(t)
            self._sensors(t)
            self._vision_step(now, t)
            self._arm_lights()
            alive = self.link.is_alive()
            self.hub.set("link", {"esp32": alive, "ping_ms": self._ping_ms if alive else None,
                                  "esp32_version": self.link.firmware_version})

    def _people(self, now: float) -> None:
        if self.person_every_s and now >= self._person_at:
            self._person_at = now + self.person_every_s
            self._person_until = now + 4.0
            self._clear_at = now + 8.0           # the real ESP32 waits 30 s; shorter here
            self.esp.see_person()
            self.history.event("person_seen", "PIR + camera")
        if self._clear_at is not None and now >= self._clear_at:
            self._clear_at = None
            self.esp.clear()

    def _safety(self) -> None:
        reason = self.link.lock_reason()        # None = not heard yet, "" = unlocked
        if reason != self._last_lock and self._last_lock is not None and reason is not None:
            if reason:
                self.history.event("lock", reason)
            else:
                self.history.event("unlock", "")
        self._last_lock = reason
        pir_on = self.link.pir_lock_on()
        self.hub.set("safety", {
            "pir": self.link.pir(),
            "locked": None if reason is None else bool(reason),
            "lock_reason": reason or None,
            "pir_lock_on": pir_on,
            "pir_off_left_s": self.link.pir_lock_back_in_s() if pir_on is False else None,
        }, max_age_s=3)

    def _power(self, t: float) -> None:
        volts = 5.06 - 0.22 * (0.5 + 0.5 * math.sin(t / 60.0)) + self._rand.uniform(-0.005, 0.005)
        flags = 0x10000 if t > 150 else 0        # pretend a dip was flagged after a while
        status = classify(volts, flags & 0x1)    # level from the voltage only, like a fresh boot
        if status.level != self._power_level:
            if self._power_level is not None:
                self.history.event("power_level", status.describe())
            self._power_level = status.level
        if self.mission and self.mission["state"] in ("running", "paused"):
            self.mission["min_volts"] = min(self.mission["min_volts"], volts)
        self.hub.set("power", {
            "volts": round(volts, 3), "level": status.level, "undervolt_now": status.undervolt_now,
            "undervolt_since_boot": bool(flags & 0x10000),
            "cpu_temp_c": round(58 + 6 * math.sin(t / 40.0), 1),
            "throttled_flags": throttled_words(flags), "throttled_raw": hex(flags),
            "low_v": 4.90, "critical_v": 4.75,      # classify()'s defaults
            # fake battery: 14 Wh pack, about 6 W, draining from 80 %
            "battery_pct": round(max(0.0, 80 - t / 60.0), 1), "battery_wh_used": round(2.8 + t / 600.0, 3),
            "battery_capacity_wh": 14.0, "battery_runs": 2, "pi_watts": round(6 + 0.5 * math.sin(t / 7.0), 2),
            "battery_minutes_left": round(max(0.0, 80 - t / 60.0) / 100 * 14.0 / 6 * 60),
        }, max_age_s=12)

    def _sensors(self, t: float) -> None:
        if not (self.mission and self.mission["state"] == "running" and self.mission["phase"] == "approach"):
            self.esp.distance_cm = int(110 + 40 * math.sin(t / 5.0))
        cm, age = self.link.distance()
        self.hub.set("sensors", {
            "distance_cm": cm if (cm is not None and age is not None and age < 1.0) else None,
            "heading_deg": round(self.pose.heading, 1), "imu": True,
        }, max_age_s=2)
        if self.mission is not None:
            self.hub.set("map", {"seq": self.map_seq, "pose": {
                "x_cm": round(self.pose.x, 1), "y_cm": round(self.pose.y, 1),
                "heading_deg": round(self.pose.heading, 1)}})

    def _arm_lights(self) -> None:
        if self._park_at is not None and time.monotonic() >= self._park_at:
            self._park_at = None
            self._arm_move(self.park)
        self.hub.set("arm", self.arm.feed())
        self.hub.set("lights", {"strip": self.esp.light_level, "arm": self.esp.arm_light_level, "max": 255})

    # ------------------------------------------------------------------ mission

    def _mission(self, now: float, dt: float) -> None:
        m = self.mission
        if m is None:
            return
        if m["state"] in ("running", "paused"):
            reason = self.link.lock_reason()
            locked = reason is None or reason != ""
            if locked and m["state"] == "running":
                m.update(state="paused", paused=True, pause_reason=reason or "unknown")
                m["interruptions"] += 1
            elif not locked and m["state"] == "paused":
                m.update(state="running", paused=False, pause_reason=None)
                self._light(255)
            m["elapsed_s"] = int(time.time() - m["started_t"])
        if m["state"] == "running":
            m["phase_s"][m["phase"]] = m["phase_s"].get(m["phase"], 0.0) + dt
            m["phase_t"] += dt
            if m["phase"] == "explore":
                self._explore(now, dt)
                if m["phase_t"] >= EXPLORE_S:
                    m["items_found"] += 1
                    self.history.event("item_found", "bottle")
                    self._phase("approach")
            elif m["phase"] == "approach":
                frac = min(1.0, m["phase_t"] / APPROACH_S)
                self.esp.distance_cm = int(100 - 85 * frac)
                self._move(DRIVE_CM_S * 0.5 * dt)
                if frac >= 1.0:
                    m["items_approached"] += 1
                    self._park_at = now + self._arm_move(REACH, 2500) / 1000.0 + 1.5
                    self._phase("sanitize")
                    self.history.event("phase_skipped", "sanitize: not built yet")
                    self._phase("explore")
        self.hub.set("mission", {k: m[k] for k in (
            "state", "phase", "phases", "started_t", "elapsed_s", "paused", "pause_reason",
            "items_found", "items_approached", "interruptions", "end_reason")})

    def _phase(self, name: str) -> None:
        self.mission.update(phase=name, phase_t=0.0)
        self.history.event("phase", name)

    def _explore(self, now: float, dt: float) -> None:
        if self._drive is None:
            self._drive = ["drive", 2.5]
        kind, left = self._drive
        if kind == "drive":
            self._move(DRIVE_CM_S * dt)
            left -= dt
            if left <= 0:
                self._scan()
                self._drive = ["turn", self._rand.choice([-1, 1]) * self._rand.uniform(50, 120)]
                return
        else:
            step = math.copysign(min(abs(left), TURN_DEG_S * dt), left)
            self.pose = self.pose.turned(step)
            left -= step
            if abs(left) < 0.5:
                self._drive = ["drive", self._rand.uniform(1.5, 3.0)]
                return
        self._drive[1] = left

    def _move(self, cm: float) -> None:
        self.pose = self.pose.moved(cm)
        now = time.monotonic()
        if now - self._last_path_t >= 0.5:
            self._last_path_t = now
            self.path.append([round(self.pose.x, 1), round(self.pose.y, 1), round(self.pose.heading, 1)])
            self.map_seq += 1

    def _scan(self) -> None:
        for rel in range(0, 360, 30):
            if self._rand.random() < 0.55:
                d = self._rand.uniform(70, 220)
                r = math.radians(self.pose.heading + rel)
                self.obstacles.append([round(self.pose.x + d * math.cos(r), 1),
                                       round(self.pose.y + d * math.sin(r), 1)])
        self.map_seq += 1

    def _arm_move(self, angles, ms: int = 0) -> int:
        try:
            return self.arm.move(angles, ms)
        except LinkError:
            return 0

    def _light(self, level: int) -> None:
        try:
            self.link.light(level)
        except LinkError:
            pass

    def _end(self, reason: str) -> None:
        m = self.mission
        m.update(state="ended", paused=False, pause_reason=None, end_reason=reason,
                 elapsed_s=int(time.time() - m["started_t"]))
        end = time.time()
        self.history.add_mission({
            "id": m["id"], "robot": self.name, "start": round(m["started_t"], 3), "end": round(end, 3),
            "duration_s": int(end - m["started_t"]), "end_reason": reason,
            "phase_s": {k: round(v, 1) for k, v in m["phase_s"].items()},
            "items_found": m["items_found"], "items_approached": m["items_approached"],
            "interruptions": m["interruptions"],
            "min_volts": round(m["min_volts"], 3) if m["min_volts"] < 99 else None,
            "map": {"path": list(self.path), "obstacles": list(self.obstacles)},
        })
        self.history.event("mission_end", reason)
        self.hub.set("mission", {k: m[k] for k in ("state", "paused", "pause_reason", "end_reason", "elapsed_s")})

    # ------------------------------------------------------------------ vision + video

    def _vision_step(self, now: float, t: float) -> None:
        items = []
        m = self.mission
        approaching = m is not None and m["state"] == "running" and m["phase"] == "approach"
        if self.still:
            cx, w = 0.4, 0.1
        elif approaching:
            frac = min(1.0, m["phase_t"] / APPROACH_S)
            cx, w = 0.5 + 0.25 * (1 - frac) * math.cos(t), 0.07 + 0.18 * frac
        elif math.cos(t / 11.0) > -0.3:
            cx, w = 0.5 + 0.3 * math.sin(t / 7.0), 0.07
        else:
            cx = None
        if cx is not None:
            h = w * 2.6
            cy = 0.55 + (w - 0.07) * 0.8
            items.append({"kind": "bottle", "box": [round(cx - w / 2, 3), round(cy - h / 2, 3),
                                                    round(cx + w / 2, 3), round(cy + h / 2, 3)],
                          "score": round(0.62 + 0.15 * abs(math.sin(t)), 2),
                          "offset": round((cx - 0.5) * 2, 3), "width": round(w, 3)})
        people = []
        if now < self._person_until:
            people.append({"box": [0.62, 0.1, 0.86, 0.96], "score": 0.83, "near": True})
        self._vision = {"people": people, "items": items}
        self._vision_times.append(now)
        self.hub.publish("vision", {"robot": self.name, "t": round(time.time(), 3),
                                    "frame_w": 640, "frame_h": 480, **self._vision})
        span = self._vision_times[-1] - self._vision_times[0] if len(self._vision_times) > 1 else 0
        self.hub.set("vision", {
            "ai_fps": round((len(self._vision_times) - 1) / span, 1) if span else None,
            "video_fps": self._video_fps if self._video_viewers else None,
            "people_now": len(people), "items_now": len(items)}, max_age_s=2)

    def video_frames(self, closing: threading.Event) -> Optional[Iterator[bytes]]:
        try:
            import cv2
            import numpy as np
        except ImportError:
            return None
        return self._frames(cv2, np, closing)

    def _frames(self, cv2, np, closing) -> Iterator[bytes]:
        W, H = 640, 480
        base = np.zeros((H, W, 3), np.uint8)
        for y in range(H):   # wall above, floor below
            base[y, :] = (70 + y // 8, 64 + y // 9, 58 + y // 10) if y > H * 0.45 else (150, 140, 128)
        for i in range(-8, 9):
            cv2.line(base, (W // 2 + i * 30, int(H * 0.45)), (W // 2 + i * 160, H), (95, 88, 80), 1)
        with self._lock:
            self._video_viewers += 1
        times = deque(maxlen=10)
        try:
            while not closing.is_set() and not self._stop.is_set():
                img = base.copy()
                with self._lock:
                    vision = dict(self._vision)
                for p in vision["people"]:
                    x1, y1, x2, y2 = (int(v * s) for v, s in zip(p["box"], (W, H, W, H)))
                    cv2.ellipse(img, ((x1 + x2) // 2, y1 + (y2 - y1) // 8), ((x2 - x1) // 4, (y2 - y1) // 9), 0, 0, 360, (60, 60, 70), -1)
                    cv2.rectangle(img, (x1 + (x2 - x1) // 6, y1 + (y2 - y1) // 4), (x2 - (x2 - x1) // 6, y2), (60, 60, 70), -1)
                for it in vision["items"]:
                    x1, y1, x2, y2 = (int(v * s) for v, s in zip(it["box"], (W, H, W, H)))
                    cv2.rectangle(img, (x1, y1), (x2, y2), (200, 140, 40), -1)
                    cv2.rectangle(img, (x1 + (x2 - x1) // 3, y1 - (y2 - y1) // 8), (x2 - (x2 - x1) // 3, y1), (240, 240, 240), -1)
                cv2.putText(img, "FAKE CAMERA (robotd.py --fake)", (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
                cv2.putText(img, time.strftime("%H:%M:%S"), (W - 100, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
                ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
                if ok:
                    yield jpg.tobytes()
                    times.append(time.monotonic())
                    if len(times) > 1:
                        self._video_fps = round((len(times) - 1) / (times[-1] - times[0]), 1)
                closing.wait(0.2)   # ~5 fps
        finally:
            with self._lock:
                self._video_viewers -= 1

    def map_json(self) -> dict:
        with self._lock:
            return {"note": "fake robot: simulated dead-reckoning map, cm",
                    "seq": self.map_seq, "path": list(self.path), "obstacles": list(self.obstacles),
                    "pose": None if self.mission is None else {
                        "x_cm": round(self.pose.x, 1), "y_cm": round(self.pose.y, 1),
                        "heading_deg": round(self.pose.heading, 1)}}

    # ------------------------------------------------------------------ commands

    def stop(self) -> dict:
        self.stop_requests += 1
        problems = []
        for name, action in (("wheels", self.link.stop), ("strip", lambda: self.link.light(0)),
                             ("arm light", lambda: self.link.arm_light(0))):
            try:
                result = action()
                if result is False:
                    problems.append(name)
            except LinkError as e:
                problems.append(f"{name} ({e})")
        with self._lock:
            if self.mission and self.mission["state"] in ("running", "paused"):
                self._end("stopped")
        self.history.event("stop", "panel")
        if problems:
            raise CommandError(503, "ESP32 did not confirm: " + ", ".join(problems))
        return {"stopped": True}

    def mission_start(self) -> dict:
        with self._lock:
            if self.mission and self.mission["state"] in ("running", "paused"):
                raise CommandError(409, "a mission is already running")
            reason = self.link.lock_reason()
            if reason is None or reason:
                raise CommandError(409, f"robot is locked ({reason or 'unknown'})")
            started = time.time()
            self.pose, self.path, self.obstacles, self._drive = Pose(), [[0.0, 0.0, 0.0]], [], None
            self.map_seq += 1
            self.mission = {"id": time.strftime("%Y%m%d-%H%M%S"), "state": "running", "phase": "explore",
                            "phases": PHASES, "started_t": round(started, 3), "elapsed_s": 0,
                            "paused": False, "pause_reason": None, "items_found": 0,
                            "items_approached": 0, "interruptions": 0, "end_reason": None,
                            "phase_t": 0.0, "phase_s": {}, "min_volts": 99.0}
            self._light(255)
            self.history.event("mission_start", "cleaning")
            self.history.event("phase", "explore")
            return {"mission": self.mission["id"]}

    def mission_stop(self) -> dict:
        with self._lock:
            if not (self.mission and self.mission["state"] in ("running", "paused")):
                raise CommandError(409, "no mission is running")
        return self.stop()

    def set_pir(self, on: bool) -> dict:
        self.link.set_pir_lock(on)
        self.history.event("pir_on" if on else "pir_off", "panel")
        return {"pir_lock_on": on}

    def detect(self) -> dict:
        with self._lock:
            v = dict(self._vision)
        items = ", ".join(f"{i['kind']} {i['score']:.2f}" for i in v["items"]) or "no items"
        detail = f"{len(v['people'])} people, {items}"
        self.history.event("detect", detail)
        return {"people": len(v["people"]), "items": len(v["items"]), "detail": detail}
