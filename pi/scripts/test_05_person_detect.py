#!/usr/bin/env python3
"""Step 5: person detection with the camera and the AI HAT.  (Wheels do NOT move.)

Run on the Pi:   cd ~/404RobotNotFound-robotics/pi && python3 scripts/test_05_person_detect.py
Options:         --camera usb     use the Logitech webcam instead of the Pi camera
                 --seconds 10     how long to watch
                 --save out.jpg   save the last picture with boxes drawn on the people

What to do: start with nobody in view, then walk in, move left and right, come
closer, and walk out again.

PASS if: "nobody" when the view is empty, "PERSON" when you're in it, the
left/right arrow follows you, and "NEAR" shows up when you get close.
"""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # so "import robot" works

from robot.config import load_config
from robot.logsetup import setup_logging
from robot.vision import PersonDetector, draw_people, summarize


def where(offset: float) -> str:
    if offset < -0.33:
        return "<- left"
    if offset > 0.33:
        return "right ->"
    return "ahead"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", choices=["picamera", "usb"], help="default: camera.source in config.yaml")
    parser.add_argument("--seconds", type=float, default=10)
    parser.add_argument("--save", help="save the last picture with boxes, e.g. /tmp/people.jpg")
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

    print(f"Watching with the {detector.camera_name} camera for {args.seconds:.0f} s...")
    frames, seen_person, people = 0, False, []
    start = time.monotonic()
    try:
        while time.monotonic() - start < args.seconds:
            people = detector.detect()
            view = summarize(people, detector.near_height)
            frames += 1
            if view.present:
                seen_person = True
                line = (f"PERSON x{view.count}  {where(view.offset):9} height {view.height:.0%}"
                        f"{'  NEAR' if view.near else ''}  ({view.score:.0%} sure)")
            else:
                line = "nobody"
            print(f"  {time.monotonic() - start:5.1f}s  {line:60} AI {detector.last_inference_ms:3.0f} ms")
            time.sleep(0.25)
    except KeyboardInterrupt:
        print()
    finally:
        if args.save and detector.last_frame is not None:
            import cv2
            cv2.imwrite(args.save, draw_people(detector.last_frame, people))
            print(f"Saved {args.save}")
        detector.close()

    fps = frames / max(0.001, time.monotonic() - start)
    print(f"\n{frames} pictures checked ({fps:.1f} per second including the 0.25 s pauses).")
    print("PASS" if seen_person else "No person seen: was anyone in view? Is the lens covered or the room dark?")
    return 0 if seen_person else 1


if __name__ == "__main__":
    sys.exit(main())
