"""Find people (and cups and bottles) in front of the robot: camera -> AI HAT (Hailo-8L) -> YOLOv8.

Usage (on the Pi):

    with PersonDetector.from_config(config) as eyes:
        people = eyes.detect()          # list of Person, biggest (closest) first
        view = summarize(people)        # one answer for the decision code
        if view.present and view.near:
            ...

What each Person tells you (all in fractions, so it works for any camera size):
- score     how sure the AI is (0..1)
- offset    where the person is left/right: -1 = far left, 0 = straight ahead, +1 = far right
- height    how much of the picture's height the person fills (0..1). Bigger = closer.
- box       (x0, y0, x1, y1), each 0..1, from the top-left corner of the picture

The camera and AI HAT libraries only exist on the Pi, so they are imported
inside the methods that need them. Everything else (the maths) runs anywhere,
which is what the unit tests check.

Cups and bottles come from the same AI pass (no extra time):

    people, items = eyes.detect_all()   # items: list of Item, biggest (closest) first
    for it in items:
        print(it.label, it.offset, it.width)

Big soft obstacles (bags, a chair, a pet) come from the same pass too, mixed into items with
their own labels (vision.obstacles.labels in config.yaml). The ultrasonic can't hear a cloth
or plastic bag, so the cleaning rows stop in front of one: see obstacle_in_path().
Code that wants only cups and bottles checks is_cup_or_bottle(item).
"""
import logging
import time
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

log = logging.getLogger(__name__)

PERSON_CLASS = 0  # "person" is class 0 in the COCO list YOLOv8 was trained on
ITEM_CLASSES = {39: "bottle", 41: "cup"}   # their numbers in the same COCO list

# Things on a floor the robot must not drive into, by their COCO name -> number. Which of
# these the AI reports is set in config.yaml (vision.obstacles.labels).
OBSTACLE_CLASSES = {
    "cat": 15, "dog": 16, "backpack": 24, "handbag": 26, "suitcase": 28,
    "chair": 56, "couch": 57, "potted plant": 58, "bed": 59,
}
# Default list: the soft ones the ultrasonic misses, plus chair legs and pets. Couch and bed
# are left out: the ultrasonic hears them fine, and their wide boxes would end rows far away.
DEFAULT_OBSTACLE_LABELS = ("backpack", "handbag", "suitcase", "chair", "potted plant")


def is_cup_or_bottle(item) -> bool:
    """True for the things the robot sanitizes (not obstacles)."""
    return item.label in ITEM_CLASSES.values()


def obstacle_classes(labels) -> dict:
    """COCO number -> name for the obstacle names in config. Unknown names are skipped
    (with a warning), so a typo in config.yaml can't stop the robot program."""
    classes = {}
    for name in labels:
        if name in OBSTACLE_CLASSES:
            classes[OBSTACLE_CLASSES[name]] = name
        else:
            log.warning("vision.obstacles.labels: unknown name %r (known: %s)",
                        name, ", ".join(sorted(OBSTACLE_CLASSES)))
    return classes


# ---------------------------------------------------------------------------
# Results
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Person:
    score: float
    box: Tuple[float, float, float, float]   # x0, y0, x1, y1 as fractions of the picture

    @property
    def offset(self) -> float:
        """-1 = far left, 0 = centre, +1 = far right."""
        return (self.box[0] + self.box[2]) - 1.0

    @property
    def height(self) -> float:
        """Fraction of the picture's height the person fills. Bigger = closer."""
        return self.box[3] - self.box[1]


@dataclass(frozen=True)
class Item:
    """A cup or bottle (or a big obstacle, like a backpack) the AI found. Same fractions as Person."""
    label: str
    score: float
    box: Tuple[float, float, float, float]   # x0, y0, x1, y1 as fractions of the picture

    @property
    def offset(self) -> float:
        """-1 = far left, 0 = centre, +1 = far right."""
        return (self.box[0] + self.box[2]) - 1.0

    @property
    def width(self) -> float:
        """Fraction of the picture's width it fills. Bigger = closer."""
        return self.box[2] - self.box[0]

    @property
    def bottom(self) -> float:
        """How far down the picture its base is (0 top .. 1 bottom). Lower = closer, on a flat floor."""
        return self.box[3]


@dataclass
class ObstacleSettings:
    """When a big obstacle the AI sees counts as "in the path, close": the cleaning rows then
    stop in front of it as if it were a wall. Distance from box WIDTH (approach.camera_distance)
    only works for a bottle, so this uses where the box's bottom edge is instead: on a flat
    floor, lower in the picture = closer. Stopping a bit early is fine; driving into it is not."""
    labels: tuple = DEFAULT_OBSTACLE_LABELS
    min_score: float = 0.6     # AI sureness needed
    bottom: float = 0.85       # close: its bottom edge is this far down the picture or lower (0 top..1 bottom)
    arm_top: float = 1.0       # ignore boxes that start below this: that's the robot's own parked arm
    width: float = 0.7         # ...or it fills this much of the picture's width
    middle: float = 0.6        # in the path: the box reaches into the middle 60 % of the picture

    @classmethod
    def from_config(cls, config: dict) -> "ObstacleSettings":
        o = dict(config.get("vision", {}).get("obstacles") or {})
        s = cls()
        for k, v in o.items():
            if k == "labels":
                s.labels = tuple(v or ())
            elif hasattr(s, k):
                setattr(s, k, float(v))
        return s


def obstacle_in_path(items: Sequence["Item"], s: ObstacleSettings) -> Optional["Item"]:
    """The first big obstacle that is close and in the robot's path, or None.

    In the path: the box reaches into the middle part of the picture (the robot is about as
    wide as what the camera sees close up, so anything in the middle band is in its way).
    Close: its bottom edge is low in the picture, or it's very wide. Cups and bottles are
    never obstacles here (the robot goes around them or sanitizes them)."""
    band_left, band_right = 0.5 - s.middle / 2, 0.5 + s.middle / 2
    for item in items:
        if item.label not in s.labels or item.score < s.min_score:
            continue
        if item.box[1] >= s.arm_top:
            continue               # the robot's own arm, at the bottom of the picture
        in_band = item.box[2] >= band_left and item.box[0] <= band_right
        close = item.bottom >= s.bottom or item.width >= s.width
        if in_band and close:
            return item
    return None


@dataclass(frozen=True)
class View:
    """The one answer the decision code needs."""
    present: bool                  # at least one person
    count: int = 0
    near: bool = False             # the closest person fills more than near_height
    offset: float = 0.0            # closest person's left/right offset
    height: float = 0.0            # closest person's height fraction
    score: float = 0.0


def summarize(people: Sequence[Person], near_height: float = 0.6) -> View:
    """Boil a list of people down to one View, based on the closest (tallest) person."""
    if not people:
        return View(present=False)
    closest = max(people, key=lambda p: p.height)
    return View(
        present=True,
        count=len(people),
        near=closest.height >= near_height,
        offset=round(closest.offset, 2),
        height=round(closest.height, 2),
        score=round(closest.score, 2),
    )


# ---------------------------------------------------------------------------
# Letterboxing: fit any picture into the model's square input without squashing
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Letterbox:
    """How a w x h picture was shrunk and padded into a size x size square."""
    width: int        # original picture
    height: int
    size: int         # model input (square)
    scaled_w: int     # picture size inside the square
    scaled_h: int
    pad_x: int        # empty border on the left (and right)
    pad_y: int        # empty border on top (and bottom)


def letterbox_geometry(width: int, height: int, size: int) -> Letterbox:
    scale = size / max(width, height)
    scaled_w, scaled_h = round(width * scale), round(height * scale)
    return Letterbox(width, height, size, scaled_w, scaled_h,
                     (size - scaled_w) // 2, (size - scaled_h) // 2)


def unletterbox(lb: Letterbox, box_model: Sequence[float]) -> Tuple[float, float, float, float]:
    """Box from the model (y0, x0, y1, x1 as fractions of the square) -> (x0, y0, x1, y1) of the picture."""
    y0, x0, y1, x1 = box_model

    def fx(v: float) -> float:
        return min(1.0, max(0.0, (v * lb.size - lb.pad_x) / lb.scaled_w))

    def fy(v: float) -> float:
        return min(1.0, max(0.0, (v * lb.size - lb.pad_y) / lb.scaled_h))

    return fx(x0), fy(y0), fx(x1), fy(y1)


def people_from_results(results, lb: Letterbox, threshold: float) -> List[Person]:
    """Hailo YOLOv8 output (one list per class of [y0, x0, y1, x1, score]) -> people, closest first."""
    if len(results) <= PERSON_CLASS:
        return []
    people = [
        Person(score=float(d[4]), box=unletterbox(lb, d[:4]))
        for d in results[PERSON_CLASS]
        if float(d[4]) >= threshold
    ]
    return sorted(people, key=lambda p: p.height, reverse=True)


def items_from_results(results, lb: Letterbox, threshold: float,
                       classes=ITEM_CLASSES) -> List[Item]:
    """Hailo YOLOv8 output -> cups and bottles (or whatever classes says), biggest (closest) first."""
    items = []
    for class_id, label in classes.items():
        if len(results) <= class_id:
            continue
        items += [Item(label=label, score=float(d[4]), box=unletterbox(lb, d[:4]))
                  for d in results[class_id] if float(d[4]) >= threshold]
    return sorted(items, key=lambda it: it.width, reverse=True)


# ---------------------------------------------------------------------------
# Zoom: a second look at part of the picture, for small far-away items
# ---------------------------------------------------------------------------

def crop_box_to_frame(box, crop) -> Tuple[float, float, float, float]:
    """A box as fractions of the crop -> fractions of the whole picture.
    crop = (x0, y0, x1, y1), the part of the picture that was cut out."""
    cx0, cy0, cx1, cy1 = crop
    x0, y0, x1, y1 = box
    return (cx0 + x0 * (cx1 - cx0), cy0 + y0 * (cy1 - cy0),
            cx0 + x1 * (cx1 - cx0), cy0 + y1 * (cy1 - cy0))


def overlap(a, b) -> float:
    """How much two boxes overlap: 0 (not at all) .. 1 (the same box)."""
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def merge_zoomed(full: Sequence[Item], zoomed: Sequence[Item], crop, edge: float = 0.01) -> List[Item]:
    """Items from the whole picture + items from the zoomed crop (boxes already in
    whole-picture fractions). The same item seen in both keeps the surer one. A zoomed
    box touching an inner side of the crop is cut off by the crop: dropped (if it's
    big, the whole-picture look sees it anyway). Biggest first, like items_from_results."""
    cx0, cy0, cx1, cy1 = crop
    kept = list(full)
    for z in zoomed:
        x0, y0, x1, y1 = z.box
        if ((x0 <= cx0 + edge and cx0 > 0) or (x1 >= cx1 - edge and cx1 < 1)
                or (y0 <= cy0 + edge and cy0 > 0) or (y1 >= cy1 - edge and cy1 < 1)):
            continue
        same = [k for k in kept if k.label == z.label and overlap(k.box, z.box) > 0.3]
        if not same:
            kept.append(z)
        elif z.score > max(k.score for k in same):
            kept = [k for k in kept if k not in same] + [z]
    return sorted(kept, key=lambda it: it.width, reverse=True)


# ---------------------------------------------------------------------------
# Cameras (Pi only)
# ---------------------------------------------------------------------------

class PiCamera:
    """The Pi Camera Module on the ribbon cable."""

    def __init__(self, width: int = 640, height: int = 480):
        from picamera2 import Picamera2  # Pi only
        self._cam = Picamera2()
        # "RGB888" in picamera2 is stored blue-green-red; read() converts to red-green-blue.
        self._cam.configure(self._cam.create_preview_configuration(
            main={"size": (width, height), "format": "RGB888"}))
        self._cam.start()
        time.sleep(1.0)  # auto-exposure settles

    def read(self):
        frame = self._cam.capture_array("main")
        return frame[:, :, ::-1]  # BGR -> RGB

    def close(self) -> None:
        self._cam.stop()
        self._cam.close()


class UsbCamera:
    """A USB webcam (the Logitech Brio)."""

    def __init__(self, device: str, width: int = 1280, height: int = 720):
        import cv2  # comes from apt on the Pi
        self._cv2 = cv2
        self._cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        self._cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        if not self._cap.isOpened():
            raise RuntimeError(f"can't open webcam {device} (plugged in? privacy shutter open?)")
        for _ in range(10):  # auto-exposure settles
            self._cap.read()

    def read(self):
        ok, frame = self._cap.read()
        if not ok:
            raise RuntimeError("webcam gave no picture")
        return self._cv2.cvtColor(frame, self._cv2.COLOR_BGR2RGB)

    def close(self) -> None:
        self._cap.release()


# ---------------------------------------------------------------------------
# The detector
# ---------------------------------------------------------------------------

class PersonDetector:
    def __init__(self, camera: str = "picamera", usb_device: Optional[str] = None,
                 hef: str = "/usr/share/hailo-models/yolov8s_h8l.hef",
                 threshold: float = 0.5, near_height: float = 0.6, item_threshold: float = 0.4,
                 obstacle_labels=DEFAULT_OBSTACLE_LABELS):
        if camera not in ("picamera", "usb"):
            raise ValueError(f"camera must be 'picamera' or 'usb', got {camera!r}")
        self.camera_name = camera
        self.usb_device = usb_device
        self.hef = hef
        self.threshold = threshold
        self.near_height = near_height
        self.item_threshold = item_threshold
        # The classes reported as items: cups and bottles + the big obstacles.
        self.item_classes = {**ITEM_CLASSES, **obstacle_classes(obstacle_labels)}
        self._camera = None
        self._hailo = None
        self._size = 640
        self.last_frame = None       # RGB picture used for the last detect() (for saving/debugging)
        self.last_inference_ms = 0.0

    @classmethod
    def from_config(cls, config: dict, camera: Optional[str] = None) -> "PersonDetector":
        v = config.get("vision", {})
        cam = config.get("camera", {})
        return cls(
            camera=camera or cam.get("source", "picamera"),
            usb_device=cam.get("usb_device"),
            hef=v.get("hef", "/usr/share/hailo-models/yolov8s_h8l.hef"),
            threshold=v.get("person_threshold", 0.5),
            near_height=v.get("near_height", 0.6),
            item_threshold=v.get("item_threshold", 0.4),
            obstacle_labels=ObstacleSettings.from_config(config).labels,
        )

    def open(self) -> None:
        from picamera2.devices import Hailo  # Pi only
        log.info("Loading %s on the AI HAT", self.hef)
        self._hailo = Hailo(self.hef)
        h, w, _ = self._hailo.get_input_shape()
        if h != w:
            raise RuntimeError(f"expected a square model input, got {w}x{h}")
        self._size = w
        log.info("Opening camera: %s", self.camera_name)
        if self.camera_name == "usb":
            self._camera = UsbCamera(self.usb_device)
        else:
            self._camera = PiCamera()

    def close(self) -> None:
        if self._camera is not None:
            self._camera.close()
            self._camera = None
        if self._hailo is not None:
            self._hailo.close()
            self._hailo = None

    def __enter__(self) -> "PersonDetector":
        self.open()
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def detect(self) -> List[Person]:
        """Take one picture and return the people in it, closest first."""
        return self.detect_all()[0]

    def detect_all(self, skip: int = 0, zoom=None) -> Tuple[List[Person], List[Item]]:
        """Take one picture: (people, items), each closest first. Items: cups, bottles and
        the big obstacles in vision.obstacles.labels (check item.label).

        skip: throw away this many pictures first. A USB webcam keeps a few old
        pictures queued, so after the robot moves, skip=4 makes sure it's a new one.
        zoom: (x0, y0, x1, y1) part of the picture to ALSO look at on its own, at full
        size, for cups/bottles too small to see in the whole picture (far away)."""
        for _ in range(skip):
            self._camera.read()
        frame = self._camera.read()
        self.last_frame = frame

        start = time.monotonic()
        results, lb = self._run(frame)
        people = people_from_results(results, lb, self.threshold)
        items = items_from_results(results, lb, self.item_threshold, self.item_classes)
        if zoom is not None:
            h, w = frame.shape[:2]
            x0, y0, x1, y1 = zoom
            part = frame[int(y0 * h):int(y1 * h), int(x0 * w):int(x1 * w)]
            zres, zlb = self._run(part)
            zoomed = [Item(i.label, i.score, crop_box_to_frame(i.box, zoom))
                      for i in items_from_results(zres, zlb, self.item_threshold, self.item_classes)]
            items = merge_zoomed(items, zoomed, zoom)
        self.last_inference_ms = (time.monotonic() - start) * 1000
        return people, items

    def _run(self, picture):
        """Letterbox a picture into the model's square and run the AI HAT on it."""
        import cv2
        import numpy as np

        h, w = picture.shape[:2]
        lb = letterbox_geometry(w, h, self._size)
        square = np.zeros((self._size, self._size, 3), dtype=np.uint8)
        square[lb.pad_y:lb.pad_y + lb.scaled_h, lb.pad_x:lb.pad_x + lb.scaled_w] = \
            cv2.resize(picture, (lb.scaled_w, lb.scaled_h))
        return self._hailo.run(square), lb

    def look(self) -> View:
        return summarize(self.detect(), self.near_height)


def draw_people(frame_rgb, people: Sequence[Person], items: Sequence[Item] = ()):
    """Return a BGR copy of the picture with a box and score on each person (green)
    and each cup or bottle (orange), for saving."""
    import cv2
    img = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
    h, w = img.shape[:2]
    boxes = [("person", p.score, p.box, (0, 200, 0)) for p in people]
    boxes += [(it.label, it.score, it.box, (0, 140, 255)) for it in items]
    for label, score, box, colour in boxes:
        x0, y0, x1, y1 = (int(box[0] * w), int(box[1] * h), int(box[2] * w), int(box[3] * h))
        cv2.rectangle(img, (x0, y0), (x1, y1), colour, 2)
        cv2.putText(img, f"{label} {score:.0%}", (x0 + 4, max(18, y0 + 18)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, colour, 2)
    return img
