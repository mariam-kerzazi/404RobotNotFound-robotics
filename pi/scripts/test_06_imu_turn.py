#!/usr/bin/env python3
"""Step 6: the IMU measures turns.  (Wheels do NOT move: you turn the robot by hand.)

Needs the Dexter BNO055 on the Pi's I2C: pin 1 3.3V, 3 SDA, 5 SCL, 6 GND.

Run on the Pi:  cd ~/404RobotNotFound-robotics/pi && ~/.venvs/robot404/bin/python scripts/test_06_imu_turn.py

What happens:
  1. Finds the IMU (chip ID 0xA0 at address 0x28) and shows its tilt.
  2. You turn the robot LEFT (counter-clockwise, seen from above) about a quarter turn.
     It should say about +90.
  3. You turn it back to where it started. It should say about 0.
  4. You turn it RIGHT about a quarter turn. It should say about -90.

PASS if each answer is within 15 degrees.
"""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # so "import robot" works

from robot.config import load_config
from robot.imu import BNO055, IMUError

TOLERANCE = 15.0


def step(imu, start, text, expected):
    input(f"\n{text}\nPress Enter when it's there and still: ")
    time.sleep(0.3)
    turned = imu.turned_since(start)
    ok = abs(turned - expected) <= TOLERANCE
    print(f"  turned {turned:+6.1f} deg (expected about {expected:+.0f})  {'OK' if ok else 'FAIL'}")
    return ok


def main() -> int:
    imu = BNO055.from_config(load_config())
    try:
        imu.start()
    except (IMUError, ImportError) as e:
        print(f"FAIL: {e}")
        return 1

    time.sleep(1.0)  # the chip needs a moment after start() before its readings are real
    heading, roll, pitch = imu.read_euler()
    print(f"OK: IMU found. Tilt: roll {roll:.1f}, pitch {pitch:.1f} (near 0 = mounted flat)")
    if abs(roll) > 10 or abs(pitch) > 10:
        print("  Note: it isn't flat. Turns are still measured, but less exactly.")

    input("\nPut the robot on the floor or a table, lined up with a straight edge or tape.\n"
          "Keep it still. Press Enter: ")
    time.sleep(1.0)
    print(f"  calibration (system/gyro/accel, 3 = best): {imu.calibration()}")
    start = imu.yaw()

    ok = True
    ok &= step(imu, start, "Turn it LEFT (counter-clockwise) about a quarter turn.", +90)
    ok &= step(imu, start, "Turn it back to where it started.", 0)
    ok &= step(imu, start, "Turn it RIGHT (clockwise) about a quarter turn.", -90)
    imu.close()

    print("\nPASS" if ok else "\nFAIL: tell Claude the numbers above")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
