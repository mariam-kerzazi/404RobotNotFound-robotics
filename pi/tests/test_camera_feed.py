"""The robot program's camera thread, with a fake camera + AI. No hardware."""
import threading
import time

import numpy as np

from robot.service.camera_feed import CameraFeed
from robot.vision import Item, Person


class FakeDetector:
    def __init__(self, fail=False):
        self.opened = self.closed = False
        self.calls = 0
        self.fail = fail
        self.last_frame = None

    def open(self):
        self.opened = True

    def close(self):
        self.closed = True

    def detect_all(self, skip=0, zoom=None):
        time.sleep(0.02)                      # ~50 pictures a second
        self.calls += 1
        if self.fail:
            raise RuntimeError("no picture")
        self.last_frame = np.full((720, 1280, 3), self.calls % 255, np.uint8)
        return ([Person(0.8, (0.6, 0.1, 0.8, 0.9))],
                [Item("bottle", 0.9, (0.45, 0.4, 0.55, 0.8))])


def running(**kw):
    det = FakeDetector(**kw)
    msgs = []
    feed = CameraFeed(det, on_vision=msgs.append)
    feed.start()
    return feed, det, msgs


def test_look_items_waits_for_a_picture_taken_after_asking():
    feed, det, _ = running()
    try:
        time.sleep(0.1)
        before = det.calls
        items = feed.look_items()
        assert items and items[0].label == "bottle"
        assert det.calls > before
    finally:
        feed.stop()
    assert det.opened and det.closed


def test_vision_message_matches_the_spec():
    feed, _, msgs = running()
    try:
        time.sleep(0.15)
    finally:
        feed.stop()
    m = msgs[-1]
    assert m["frame_w"] == 1280 and m["frame_h"] == 720
    assert m["people"][0]["near"] is True             # 0.8 of the height
    it = m["items"][0]
    assert it["kind"] == "bottle" and it["box"] == [0.45, 0.4, 0.55, 0.8]
    assert it["offset"] == 0.0 and it["width"] == 0.1


def test_video_frames_are_jpegs_640_wide():
    import cv2
    feed, _, _ = running()
    closing = threading.Event()
    try:
        frames = feed.frames(closing)
        jpg = next(frames)
        assert jpg[:2] == b"\xff\xd8"                  # JPEG start
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        assert img.shape[1] == 640
        deadline = time.monotonic() + 2
        while feed.status()["ai_fps"] is None and time.monotonic() < deadline:
            time.sleep(0.02)                           # needs 2 AI results (slow on some laptops)
        assert feed.status()["ai_fps"] is not None
        closing.set()
        frames.close()
        assert feed._viewers == 0
    finally:
        feed.stop()


def test_camera_problems_are_reported_not_fatal():
    feed, det, msgs = running(fail=True)
    try:
        time.sleep(0.1)
        assert feed.status()["camera_error"] == "no picture"
        assert feed.look_items(timeout_s=0.2) == []
        det.fail = False
        time.sleep(0.7)
        assert feed.status()["camera_error"] is None
        assert feed.look_items()
    finally:
        feed.stop()


def test_weak_sightings_go_to_the_mission_but_not_the_panel():
    class Weak(FakeDetector):
        def detect_all(self, skip=0, zoom=None):
            people, _ = super().detect_all(skip, zoom)
            return people, [Item("bottle", 0.9, (0.1, 0.4, 0.2, 0.8)), Item("cup", 0.25, (0.6, 0.4, 0.7, 0.8))]
    msgs = []
    feed = CameraFeed(Weak(), on_vision=msgs.append, show_threshold=0.4)
    feed.start()
    try:
        assert [i.label for i in feed.look_items()] == ["bottle", "cup"]   # the mission sees both
        time.sleep(0.05)
        assert [i["kind"] for i in msgs[-1]["items"]] == ["bottle"]       # the panel shows the sure one
        assert feed.status()["items_now"] == 1
    finally:
        feed.stop()


def test_from_config_asks_the_ai_for_weak_sightings():
    from robot.config import load_config
    feed = CameraFeed.from_config(load_config())
    assert feed.detector.item_threshold == 0.2
    assert feed.show_threshold == 0.4


def test_obstacles_are_kept_apart_from_items():
    from robot.service.camera_feed import CameraFeed
    from robot.vision import Item
    feed = CameraFeed(detector=None)
    bag = Item("backpack", 0.8, (0.1, 0.3, 0.4, 0.9))
    bottle = Item("bottle", 0.7, (0.5, 0.5, 0.55, 0.8))
    msg = feed.vision_message(None, 1.0, [], [bag, bottle])
    assert [i["kind"] for i in msg["items"]] == ["bottle"]
    assert [o["kind"] for o in msg["obstacles"]] == ["backpack"]
    feed._items = [bag, bottle]
    assert feed.status()["items_now"] == 1                 # only what the robot sanitizes
