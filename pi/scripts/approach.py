#!/usr/bin/env python3
"""Drive up to a cup or bottle in front of the robot.  !!! THE WHEELS MOVE !!!

Run on the Pi:  cd ~/404RobotNotFound-robotics/pi && ~/.venvs/robot404/bin/python scripts/approach.py
Options:        --target-cm 7     stop this far from it (ultrasonic; default: config approach.target_cm)
                --max-steps 20    give up after this many looks
                --save end.jpg    save the last camera picture with boxes
                --yes             don't ask "on the floor?" (for scripted runs)
                --item bottle     only drive to bottles (default: the first look decides)
                --final-creep 12  after arriving, creep straight to --target-cm by ultrasonic
                                  (default: config approach.final_creep_cm, set for the sanitize arm)

Before running: robot ON THE FLOOR, a cup or bottle in front of it (up to about
1.5 m away), nothing else in the way. Ctrl+C stops it at any time.

What it does: arm to "park" (out of the camera's and ultrasonic's way), then
look -> turn toward it (IMU) -> drive a short step -> look again, until the
ultrasonic says target_cm. Stops for a person (PIR lock), critical power, a lost
item, or too many steps.
"""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # so "import robot" works

from robot.approach import Approach, ApproachSettings, pick_item, steady_weak_sighting
from robot.arm_control import Arm
from robot.config import load_config
from robot.explore import ExploreSettings, Explorer
from robot.imu import find_imu
from robot.logsetup import setup_logging
from robot.ports import find_esp32_port
from robot.power import PowerMonitor
from robot.serial_link import LinkError, SerialLink
from robot.vision import PersonDetector, draw_people


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--target-cm", type=float)
    parser.add_argument("--max-steps", type=int)
    parser.add_argument("--final-creep", type=float,
                        help="after arriving, creep up to this many cm closer to reach --target-cm "
                             "(only when the ultrasonic sees the item). Default: config approach.final_creep_cm")
    parser.add_argument("--save", help="save the last picture, e.g. /tmp/approach.jpg")
    parser.add_argument("--yes", action="store_true", help="skip the 'on the floor?' question")
    parser.add_argument("--item", choices=["bottle", "cup"],
                        help="only drive to this kind (default: whatever the first look is surest of)")
    args = parser.parse_args()

    config = load_config()
    config["serial"]["port"] = find_esp32_port(config["serial"]["port"])
    setup_logging(config)
    s = ApproachSettings.from_config(config)
    if args.target_cm:
        s.target_cm = args.target_cm
    if args.max_steps:
        s.max_steps = args.max_steps
    if args.final_creep:
        s.final_creep_cm = args.final_creep

    if not args.yes and input("Robot ON THE FLOOR, cup/bottle in front, path clear? Type y: ").strip().lower() != "y":
        return 1

    power = PowerMonitor.from_config(config)
    power.check()

    def safe_to_move():
        if power.status().level == "critical":
            return f"Pi power critical ({power.status().describe()})"
        return None

    imu = find_imu(config)
    if imu is None:
        print("FAIL: no IMU found: turns toward the item need it.")
        return 1

    last = {"people": [], "items": []}
    # Ask the AI for weaker sightings too (down to 20 %): pick_item() only uses them to keep
    # following an item already seen at 40 %+ (vision.item_threshold), near where it was.
    vision = config.setdefault("vision", {})
    min_score = float(vision.get("item_threshold", 0.4))
    vision["item_threshold"] = min(min_score, 0.2)
    try:
        detector = PersonDetector.from_config(config)
        detector.open()
    except Exception as e:
        print(f"FAIL: could not start the camera or AI HAT: {e}")
        return 1

    zoom = tuple(vision["zoom_box"]) if vision.get("zoom_box") else None   # far items: 2nd look
    target = {"label": args.item, "last": None}   # label None: the first look picks the kind

    def look():
        people, items = detector.detect_all(skip=4, zoom=zoom)   # skip old queued pictures
        last["people"], last["items"] = people, items
        item, label = pick_item(items, target["label"], last=target["last"], min_score=min_score)
        if item is None and target["last"] is None:
            # Nothing seen yet and nothing sure enough: far away. Take more pictures and
            # accept a weak sighting that keeps showing up in the same place.
            looks = [items] + [detector.detect_all(skip=1, zoom=zoom)[1] for _ in range(9)]
            item = steady_weak_sighting(looks, label=target["label"])
            if item is not None:
                label = item.label
                print(f"Target: a far {label} the AI is only {item.score:.0%} sure of,"
                      " but it keeps showing up in the same place")
        if target["label"] is None and label is not None:
            print(f"Target: the {label}")
        target["label"] = label
        if item is not None:
            target["last"] = item
        return item

    result = "failed"
    try:
        with SerialLink.from_config(config) as link:
            time.sleep(1.2)
            power.start()
            print("Arm to park...")
            arm = Arm(link)
            if not arm.go(arm.poses["park"]):
                print(f"FAIL: the arm didn't reach park ({link.lock_reason() or link.last_error})")
                return 1
            ex = Explorer(link, ExploreSettings.from_config(config), safe_to_move=safe_to_move, imu=imu)
            print(f"Driving up to the cup/bottle, stopping at {s.target_cm:.0f} cm. Ctrl+C stops.")
            result = Approach(ex, look, s).run()
            link.stop()
            final = ex.distance()
            power.stop()
    except LinkError as e:
        print(f"FAIL: {e}")
        return 1
    except KeyboardInterrupt:
        print("\nStopped by you (wheels stop within 0.3 s).")
        return 1
    finally:
        if args.save and detector.last_frame is not None:
            import cv2
            cv2.imwrite(args.save, draw_people(detector.last_frame, last["people"], last["items"]))
            print(f"Saved {args.save}")
        detector.close()
        imu.close()

    print(f"\nResult: {result}. Ultrasonic now: {final:.0f} cm.")
    return 0 if result == "arrived" else 1


if __name__ == "__main__":
    sys.exit(main())
