#!/usr/bin/env python3
"""Explore: scan around, pick the most open way, drive a short step, repeat. Saves a rough map.

!!! ON THE FLOOR, with room to move. Ctrl+C stops at any time. !!!
Calibrate first: python3 scripts/calibrate_motion.py (sets turn and drive speed in config.yaml).

Run on the Pi:   cd ~/404RobotNotFound-robotics/pi && python3 scripts/explore.py
Options:         --rounds 3       scan + step this many times (default 3)
                 --scan-only      just one scan on the spot, no driving forward

Stops by itself when: something is closer than stop_cm, the PIR lock trips,
the Pi's power gets critical, or there's no open direction.

Saves logs/maps/map_<time>.png (picture) and .json (the numbers).
The map is ROUGH: without an IMU or wheel encoders, positions are timed guesses.
"""
import argparse
import sys
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # so "import robot" works

from robot.config import PI_DIR, load_config
from robot.explore import ExploreSettings, Explorer, Stop
from robot.imu import find_imu
from robot.logsetup import setup_logging
from robot.ports import find_esp32_port
from robot.power import PowerMonitor
from robot.serial_link import LinkError, SerialLink


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--scan-only", action="store_true")
    args = parser.parse_args()

    config = load_config()
    config["serial"]["port"] = find_esp32_port(config["serial"]["port"])
    setup_logging(config)
    s = ExploreSettings.from_config(config)

    if input("Robot ON THE FLOOR with room to move? Type y: ").strip().lower() != "y":
        return 1

    power = PowerMonitor.from_config(config)
    power.check()

    def safe_to_move():
        if power.status().level == "critical":
            return f"Pi power critical ({power.status().describe()})"
        return None

    imu = find_imu(config)
    print("Turns: measured by the IMU" if imu else
          f"Turns: TIMED ({s.turn_deg_per_s:g} deg/s): no IMU found on the Pi's I2C")

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out = PI_DIR / "logs" / "maps" / f"map_{stamp}"
    try:
        with SerialLink.from_config(config) as link:
            time.sleep(1.2)
            power.start()
            ex = Explorer(link, s, safe_to_move=safe_to_move, imu=imu)
            if args.scan_only:
                try:
                    scan = ex.scan()
                except Stop as e:
                    # A safety stop (person, power, link): the wheels are already stopped.
                    print(f"STOPPED: {e}")
                    scan = []
                    result = "stopped"
                else:
                    result = "done"
                for angle, cm in scan:
                    bar = "#" * int(cm / 10)
                    print(f"  {angle:5.0f} deg {cm:5.0f} cm  {bar}")
            else:
                result = ex.run(args.rounds)
            power.stop()
    except LinkError as e:
        print(f"FAIL: {e}")
        return 1
    except KeyboardInterrupt:
        print("\nStopped by you (wheels stop within 0.3 s).")
        result = "stopped"
        ex = locals().get("ex")
        if ex is None:
            return 1

    ex.map.save_json(out.with_suffix(".json"))
    saved_png = ex.map.save_png(out.with_suffix(".png"))
    print(f"\nResult: {result}. Map saved: {out.with_suffix('.json')}"
          + (f" and {out.with_suffix('.png')}" if saved_png else " (no picture: OpenCV missing)"))
    return 0 if result in ("done", "boxed_in") else 1


if __name__ == "__main__":
    sys.exit(main())
