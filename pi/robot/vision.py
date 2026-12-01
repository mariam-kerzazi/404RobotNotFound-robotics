"""Find people in front of the robot: camera -> AI HAT (Hailo-8L) -> YOLOv8.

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
"""
import logging
import time
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

log = logging.getLogger(__name__)

PERSON_CLASS = 0  # "person" is class 0 in the COCO list YOLOv8 was trained on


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
                 threshold: float = 0.5, near_height: float = 0.6):
        if camera not in ("picamera", "usb"):
            raise ValueError(f"camera must be 'picamera' or 'usb', got {camera!r}")
        self.camera_name = camera
        self.usb_device = usb_device
        self.hef = hef
        self.threshold = threshold
        self.near_height = near_height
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
        import cv2
        import numpy as np

        frame = self._camera.read()
        self.last_frame = frame
        h, w = frame.shape[:2]
        lb = letterbox_geometry(w, h, self._size)
        square = np.zeros((self._size, self._size, 3), dtype=np.uint8)
        square[lb.pad_y:lb.pad_y + lb.scaled_h, lb.pad_x:lb.pad_x + lb.scaled_w] = \
            cv2.resize(frame, (lb.scaled_w, lb.scaled_h))

        start = time.monotonic()
        results = self._hailo.run(square)
        self.last_inference_ms = (time.monotonic() - start) * 1000
        return people_from_results(results, lb, self.threshold)

    def look(self) -> View:
        return summarize(self.detect(), self.near_height)


def draw_people(frame_rgb, people: Sequence[Person]):
    """Return a BGR copy of the picture with a box and score on each person (for saving)."""
    import cv2
    img = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
    h, w = img.shape[:2]
    for p in people:
        x0, y0, x1, y1 = (int(p.box[0] * w), int(p.box[1] * h), int(p.box[2] * w), int(p.box[3] * h))
        cv2.rectangle(img, (x0, y0), (x1, y1), (0, 200, 0), 2)
        cv2.putText(img, f"person {p.score:.0%}", (x0 + 4, max(18, y0 + 18)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 0), 2)
    return img
