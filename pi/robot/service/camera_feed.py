"""The robot program's camera: one thread owns the webcam and the AI HAT, everyone else asks it.

Only one program (and one thread) can use the camera, but three things need it:
- the panel's live video (/video.mjpg, about 5 pictures a second),
- the panel's detection boxes (the "vision" feed message, at the AI's rate),
- the mission (look_items(): the cups and bottles in a picture taken AFTER it asked, so
  never a picture from while the robot was still moving).

    feed = CameraFeed(PersonDetector.from_config(config), on_vision=lambda msg: hub.publish("vision", msg))
    feed.start()
    ...  feed.frames(closing)   # JPEG pictures for /video.mjpg
    ...  feed.look_items()      # for MissionRunner
    ...  feed.status()          # for the "vision" section of the state
    feed.stop()

The detector is anything with open(), close(), detect_all(skip) -> (people, items) and
last_frame (an RGB picture, as robot.vision.PersonDetector has), so tests use a fake.
"""
from __future__ import annotations

import logging
import threading
import time
from collections import deque
from typing import Callable, Iterator, List, Optional

from robot.vision import is_cup_or_bottle

log = logging.getLogger(__name__)


class CameraFeed:
    def __init__(self, detector, on_vision: Optional[Callable[[dict], None]] = None,
                 robot_name: str = "robot1", video_fps: float = 5.0, video_width: int = 640,
                 jpeg_quality: int = 70, near_height: float = 0.6, zoom=None,
                 show_threshold: float = 0.0):
        self.detector = detector
        self.on_vision = on_vision
        self.robot_name = robot_name
        self.video_fps = video_fps
        self.video_width = video_width          # pictures are made this wide for the video
        self.jpeg_quality = jpeg_quality
        self.near_height = near_height          # a person this tall in the picture = "near"
        self.zoom = zoom                        # optional second look for far items (halves the AI rate)
        # The detector reports weak sightings too (the approach follows an item down to 20 %),
        # but the panel's boxes and counts only show items at least this sure.
        self.show_threshold = show_threshold
        self._lock = threading.Condition()
        self._frame = None                      # latest RGB picture
        self._frame_t = 0.0                     # when it was taken (time.time())
        self._people: list = []
        self._items: list = []
        self._seq = 0                           # counts AI results
        self._ai_times = deque(maxlen=20)
        self._video_times = deque(maxlen=10)
        self._viewers = 0
        self._errors = 0
        self.error: Optional[str] = None        # the last camera/AI problem, None = fine
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    @classmethod
    def from_config(cls, config: dict, **kwargs) -> "CameraFeed":
        import copy
        from robot.vision import PersonDetector
        v = config.get("vision", {})
        zoom = tuple(v["zoom_box"]) if v.get("feed_zoom") and v.get("zoom_box") else None
        show = float(v.get("item_threshold", 0.4))
        # Like scripts/approach.py: ask the AI for sightings down to 20 %. pick_item() only uses
        # those to keep following an item already seen at item_threshold+, near where it was.
        detector_config = copy.deepcopy(config)
        detector_config.setdefault("vision", {})["item_threshold"] = min(show, 0.2)
        return cls(PersonDetector.from_config(detector_config), near_height=v.get("near_height", 0.6),
                   video_fps=v.get("video_fps", 5.0), zoom=zoom, show_threshold=show, **kwargs)

    # ------------------------------------------------------------------ the thread

    def start(self) -> None:
        self.detector.open()
        self._thread = threading.Thread(target=self._loop, name="camera-feed", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3)
        try:
            self.detector.close()
        except Exception as e:
            log.debug("closing the camera: %s", e)
        with self._lock:
            self._lock.notify_all()

    def _loop(self) -> None:
        while not self._stop.is_set():
            try:
                taken = time.time()
                people, items = self.detector.detect_all(skip=0, zoom=self.zoom)
                frame = self.detector.last_frame
            except Exception as e:      # a bad picture must not kill the robot program
                self._errors += 1
                self.error = str(e)
                if self._errors in (1, 10) or self._errors % 100 == 0:
                    log.warning("camera/AI problem (%d so far): %s", self._errors, e)
                self._stop.wait(0.5)
                continue
            self.error = None
            with self._lock:
                self._frame, self._frame_t = frame, taken
                self._people, self._items = list(people), list(items)
                self._seq += 1
                self._ai_times.append(time.monotonic())
                self._lock.notify_all()
            if self.on_vision is not None:
                try:
                    self.on_vision(self.vision_message(frame, taken, people, items))
                except Exception as e:
                    log.debug("on_vision failed: %s", e)

    # ------------------------------------------------------------------ for the mission

    def look_items(self, timeout_s: float = 2.0) -> list:
        """The cups/bottles in the first picture taken after this call (at most timeout_s
        later; [] if the camera has nothing new). The robot has stopped by the time the
        mission looks, so this picture shows where things are now. Includes weak sightings
        (down to 20 %): the mission filters by score itself."""
        asked = time.time()
        deadline = time.monotonic() + timeout_s
        with self._lock:
            while not self._stop.is_set():
                if self._frame_t >= asked:
                    return list(self._items)
                left = deadline - time.monotonic()
                if left <= 0:
                    return []
                self._lock.wait(left)
        return []

    def latest(self):
        """(people, items, time the picture was taken) of the newest AI result."""
        with self._lock:
            return list(self._people), list(self._items), self._frame_t

    # ------------------------------------------------------------------ for the panel

    def _shown(self, item) -> bool:
        return item.score >= self.show_threshold

    def vision_message(self, frame, taken: float, people, items) -> dict:
        """The feed's "vision" message (spec 5.2): boxes as fractions of the picture.
        "items" = cups and bottles (what the robot sanitizes); "obstacles" = big soft things
        the camera stops the robot at (bags, chairs, ...), which detect_all() mixes into items."""
        h, w = (frame.shape[:2] if frame is not None else (480, 640))

        def box(i):
            return {"kind": i.label, "box": [round(v, 3) for v in i.box], "score": round(i.score, 2),
                    "offset": round(i.offset, 3), "width": round(i.width, 3)}
        return {
            "robot": self.robot_name, "t": round(taken, 3), "frame_w": int(w), "frame_h": int(h),
            "people": [{"box": [round(v, 3) for v in p.box], "score": round(p.score, 2),
                        "near": (p.box[3] - p.box[1]) >= self.near_height} for p in people],
            "items": [box(i) for i in items if self._shown(i) and is_cup_or_bottle(i)],
            "obstacles": [box(i) for i in items if self._shown(i) and not is_cup_or_bottle(i)],
        }

    def status(self) -> dict:
        """For the state's "vision" section."""
        with self._lock:
            ai = _rate(self._ai_times)
            video = _rate(self._video_times) if self._viewers else None
            shown = sum(1 for i in self._items if self._shown(i) and is_cup_or_bottle(i))
            return {"ai_fps": ai, "video_fps": video, "people_now": len(self._people),
                    "items_now": shown, "camera_error": self.error}

    def frames(self, closing: threading.Event) -> Optional[Iterator[bytes]]:
        """JPEG pictures for /video.mjpg, about video_fps a second. None without OpenCV."""
        try:
            import cv2
        except ImportError:
            return None
        return self._frames(cv2, closing)

    def _frames(self, cv2, closing: threading.Event) -> Iterator[bytes]:
        with self._lock:
            self._viewers += 1
        last_seq = -1
        try:
            while not closing.is_set() and not self._stop.is_set():
                with self._lock:
                    if self._seq == last_seq:
                        self._lock.wait(1.0)
                    frame, last_seq = self._frame, self._seq
                if frame is None:
                    continue
                h, w = frame.shape[:2]
                if w > self.video_width:
                    frame = cv2.resize(frame, (self.video_width, int(h * self.video_width / w)))
                ok, jpg = cv2.imencode(".jpg", cv2.cvtColor(frame, cv2.COLOR_RGB2BGR),
                                       [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
                if ok:
                    with self._lock:
                        self._video_times.append(time.monotonic())
                    yield jpg.tobytes()
                closing.wait(1.0 / self.video_fps)
        finally:
            with self._lock:
                self._viewers -= 1


def _rate(times) -> Optional[float]:
    if len(times) < 2:
        return None
    span = times[-1] - times[0]
    return round((len(times) - 1) / span, 1) if span > 0 else None
