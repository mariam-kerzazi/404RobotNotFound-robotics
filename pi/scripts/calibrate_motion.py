#!/usr/bin/env python3
"""Measure how fast the robot turns and drives, for the explorer (no IMU, so we time things).

!!! ON THE FLOOR, with about 1.5 m of clear space. Ctrl+C stops at any time. !!!

Run on the Pi:  cd ~/404RobotNotFound-robotics/pi && python3 scripts/calibrate_motion.py

1. TURN: the robot spins left for 2 s. You tell it roughly how far it turned
   (a quarter turn = 90, half = 180, ...). Put a piece of tape on the floor in
   line with the robot's front to judge it.
2. DRIVE: point the robot at a wall or a box 80-150 cm away. It measures the
   distance, drives forward for 1.5 s, measures again, and works out its speed.

It prints the two numbers to put in config.yaml under explore:
(turn_deg_per_s and drive_cm_per_s). It doesn't change any files itself.
"""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # so "import robot" works

from robot.config import load_config
from robot.explore import ExploreSettings, Explorer
from robot.logsetup import setup_logging
from robot.ports import find_esp32_port
from robot.serial_link import LinkError, SerialLink


def main() -> int:
    config = load_config()
    config["serial"]["port"] = find_esp32_port(config["serial"]["port"])
    setup_logging(config)
    s = ExploreSettings.from_config(config)

    if input("Robot ON THE FLOOR with ~1.5 m clear around it? Type y: ").strip().lower() != "y":
        return 1
    try:
        with SerialLink.from_config(config) as link:
            time.sleep(1.2)
            if link.is_locked():
                print(f"The ESP32 is locked ({link.lock_reason()}). Wait for the PIR to be quiet for 30 s "
                      "(or for testing: robot console 'pir off').")
                return 1
            ex = Explorer(link, s)

            print(f"\n1. TURN: spinning left at {s.turn_speed} for 2 s...")
            link.move_for(0, 0, s.turn_speed, 2.0)
            deg = float(input("   About how many degrees did it turn? (90 = quarter turn): "))
            turn_rate = deg / 2.0

            input("\n2. DRIVE: point it straight at a wall/box 80-150 cm away, then press Enter...")
            before = ex.distance(samples=7)
            print(f"   distance before: {before:.0f} cm")
            if not 60 <= before <= 250:
                print("   That's not 80-150 cm (or no echo). Move it and run this again.")
                return 1
            link.move_for(s.drive_speed, 0, 0, 1.5)
            time.sleep(0.5)
            after = ex.distance(samples=7)
            print(f"   distance after:  {after:.0f} cm")
            drive_rate = (before - after) / 1.5

            print("\nPut these in config.yaml under explore:")
            print(f"  turn_deg_per_s: {turn_rate:.0f}     # at turn_speed {s.turn_speed}")
            print(f"  drive_cm_per_s: {drive_rate:.0f}     # at drive_speed {s.drive_speed}")
            if drive_rate <= 5:
                print("  (It hardly moved: the wheels may need more power. Try drive_speed 0.8.)")
    except LinkError as e:
        print(f"FAIL: {e}")
        return 1
    except KeyboardInterrupt:
        print("\nStopped.")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
