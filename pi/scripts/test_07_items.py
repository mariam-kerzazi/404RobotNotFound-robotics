#!/usr/bin/env python3
"""Step 7: find cups and bottles with the camera and the AI HAT.  (Wheels do NOT move.)

Run on the Pi:   cd ~/404RobotNotFound-robotics/pi && ~/.venvs/robot404/bin/python scripts/test_07_items.py
Options:         --camera usb     use the Logitech webcam instead of the Pi camera
                 --seconds 5      how long to watch
                 --save out.jpg   save the last picture with boxes (cups/bottles orange, people green)

What to do: put a cup or a bottle on the floor in front of the robot, about 50 cm away.
Try it straight ahead, then to the left and right, then closer and further.

PASS if it finds the cup or bottle, and "left/ahead/right" follows where you put it.
"""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # so "import robot" works

from robot.config import load_config
from robot.logsetup import setup_logging
from robot.vision import PersonDetector, draw_people


def where(offset: float) -> str:
    if offset < -0.33:
        return "<- left"
    if offset > 0.33:
        return "right ->"
    return "ahead"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", choices=["picamera", "usb"], help="default: camera.source in config.yaml")
    parser.add_argument("--seconds", type=float, default=5)
    parser.add_argument("--save", help="save the last picture with boxes, e.g. /tmp/items.jpg")
    args = parser.parse_args()

    config = load_config()
    setup_logging(config)

    try:
        detector = PersonDetector.from_config(config, camera=args.camera)
        detector.open()
    except ImportError:
        print("FAIL: the camera/AI HAT libraries are missing. This test only runs on the Pi.")
        return 1
    except Exception as e:
        print(f"FAIL: could not start the camera or AI HAT: {e}")
        return 1

    print(f"Looking for cups and bottles with the {detector.camera_name} camera for {args.seconds:.0f} s...")
    seen, people, items = False, [], []
    start = time.monotonic()
    try:
        while time.monotonic() - start < args.seconds:
            people, items = detector.detect_all()
            if items:
                seen = True
                line = "  ".join(f"{it.label} {where(it.offset)} (width {it.width:.0%}, "
                                 f"base at {it.bottom:.0%} down, {it.score:.0%} sure)" for it in items[:3])
            else:
                line = "no cup or bottle"
            print(f"  {time.monotonic() - start:4.1f}s  {line}")
            time.sleep(0.25)
    except KeyboardInterrupt:
        print()
    finally:
        if args.save and detector.last_frame is not None:
            import cv2
            cv2.imwrite(args.save, draw_people(detector.last_frame, people, items))
            print(f"Saved {args.save}")
        detector.close()

    print("PASS" if seen else "No cup or bottle seen: is it in view? Lens covered? Try closer or more light.")
    return 0 if seen else 1


if __name__ == "__main__":
    sys.exit(main())
