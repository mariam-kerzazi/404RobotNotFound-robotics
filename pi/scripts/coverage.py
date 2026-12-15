#!/usr/bin/env python3
"""Clean an area in back-and-forth rows with the light bar on (robot/coverage.py).
!!! THE WHEELS MOVE !!!

Run on the Pi:  cd ~/404RobotNotFound-robotics/pi && ~/.venvs/robot404/bin/python scripts/coverage.py
In the simulator (laptop, nothing moves):  python scripts/sim_coverage.py
Options:        --max-rows 4      stop after this many rows (a short first test)
                --max-minutes 5   stop after this long
                --lane-cm 20      how far apart the rows are
                --on-item around  a cup/bottle in the path: drive around it (default), or
                          stop    end the run there (then run approach.py + sanitize.py)
                --no-camera       rows end only at walls (no AI; bags are NOT seen then)
                --pir-off         testing: a person near the robot doesn't stop it (10 min)
                --yes             don't ask "on the floor?"

Before running: robot ON THE FLOOR in the area to clean, walls or furniture around it (the
ultrasonic ends each row about 15 cm from them), arm in park. Ctrl+C stops it at any time.

What it does: arm to park, light bar on, measure left and right, go to the side with less
room and into the corner behind, then rows back and forth until there's no room for another
one. The light bar always goes off at the end. Saves logs/maps/coverage_<time>.png/.json.
"""
import argparse
import sys
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # so "import robot" works

from robot.approach import ApproachSettings, camera_distance
from robot.arm_control import Arm
from robot.config import PI_DIR, load_config
from robot.coverage import Coverage, CoverageSettings, in_path
from robot.explore import ExploreSettings, Explorer
from robot.imu import find_imu
from robot.logsetup import setup_logging
from robot.ports import find_esp32_port
from robot.power import PowerMonitor
from robot.serial_link import LinkError, SerialLink
from robot.vision import ObstacleSettings, is_cup_or_bottle, obstacle_in_path


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--max-rows", type=int)
    p.add_argument("--max-minutes", type=float)
    p.add_argument("--lane-cm", type=float)
    p.add_argument("--on-item", choices=["around", "stop"], default="around")
    p.add_argument("--no-camera", action="store_true")
    p.add_argument("--no-light", action="store_true", help="leave the light bar off (testing)")
    p.add_argument("--pir-off", action="store_true")
    p.add_argument("--yes", action="store_true")
    args = p.parse_args()

    config = load_config()
    config["serial"]["port"] = find_esp32_port(config["serial"]["port"])
    setup_logging(config)
    es = ExploreSettings.from_config(config)
    cs = CoverageSettings.from_config(config)
    if args.max_rows:
        cs.max_rows = args.max_rows
    if args.max_minutes:
        cs.max_minutes = args.max_minutes
    if args.lane_cm:
        cs.lane_cm = args.lane_cm
    if args.no_light:
        cs.light_level = 0
    a = ApproachSettings.from_config(config)
    obstacles = ObstacleSettings.from_config(config)

    if not args.yes and input("Robot ON THE FLOOR, area clear, arm in park? Type y: ").strip().lower() != "y":
        return 1

    power = PowerMonitor.from_config(config)
    power.check()

    def safe_to_move():
        if power.status().level == "critical":
            return f"Pi power critical ({power.status().describe()})"
        return None

    imu = find_imu(config)
    print("Turns: measured by the IMU" if imu else "Turns: TIMED (no IMU found)")

    detector = None
    if not args.no_camera:
        from robot.vision import PersonDetector
        config.setdefault("vision", {})["item_threshold"] = 0.4
        detector = PersonDetector.from_config(config)
        detector.open()

    def obstacle_ahead(items) -> bool:
        """A bag, chair, pet... close ahead? (The ultrasonic can't hear a bag.)"""
        big = obstacle_in_path(items, obstacles)
        if big is not None:
            print(f"  {big.label} close ahead ({big.score:.0%}): stopping as at a wall")
        return big is not None

    def see_obstacle():
        """Moves that don't look for items (lane hops, going around): obstacles only."""
        if detector is None:
            return False
        return obstacle_ahead(detector.detect_all(skip=1)[1])

    def on_row_step():
        """Called ~10 times a second on a row: a big obstacle, or a cup/bottle in the way, close ahead?"""
        if detector is None:
            return None
        _, items = detector.detect_all(skip=1)
        if obstacle_ahead(items):
            return "obstacle"
        for item in items:
            if not is_cup_or_bottle(item) or item.score < 0.4:
                continue
            cm = camera_distance(item, a)
            if in_path(item.offset, cm, a):
                print(f"  {item.label} in the path, ~{cm:.0f} cm ahead")
                return "item" if args.on_item == "around" else "found_item"
        return None

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out = PI_DIR / "logs" / "maps" / f"coverage_{stamp}"
    cov = None
    try:
        with SerialLink.from_config(config) as link:
            time.sleep(1.2)
            if args.pir_off:
                link.set_pir_lock(False)
                print("PIR lock OFF for testing (back on by itself after 10 min)")
            power.start()
            print("Arm to park...")
            arm = Arm(link)
            if not arm.go(arm.poses["park"]):
                print(f"FAIL: the arm didn't reach park ({link.lock_reason() or link.last_error})")
                return 1
            ex = Explorer(link, es, safe_to_move=safe_to_move, imu=imu)
            cov = Coverage(ex, cs, on_row_step=on_row_step, see_obstacle=see_obstacle)
            print(f"Cleaning: rows {cs.lane_cm:.0f} cm apart, at most {cs.max_rows} rows / "
                  f"{cs.max_minutes:g} min. Ctrl+C stops.")
            result = cov.run()
            power.stop()
    except LinkError as e:
        print(f"FAIL: {e}")
        return 1
    except KeyboardInterrupt:
        print("\nStopped by you (wheels stop within 0.3 s, light bar off).")
        result = "stopped"
    finally:
        if detector is not None:
            detector.close()

    if cov is None:
        return 1
    print(f"\nResult: {result}. Rows: {cov.rows_done}. Items seen: {cov.items_seen} {cov.items}")
    cov.ex.map.save_json(out.with_suffix(".json"))
    if cov.ex.map.save_png(out.with_suffix(".png")):
        print(f"Map: {out.with_suffix('.png')}")
    return 0 if result in ("done", "max_rows", "time", "found_item") else 1


if __name__ == "__main__":
    sys.exit(main())
