#!/usr/bin/env python3
"""Sanitize a cup/bottle in front of the robot: the arm traces the upside-down U with its LED
on (robot/sanitize.py).  !!! THE ARM MOVES !!!  (the wheels don't)

Run on the Pi:  cd ~/404RobotNotFound-robotics/pi && ~/.venvs/robot404/bin/python scripts/sanitize.py
In the simulator (laptop, nothing moves):  python scripts/sanitize.py --sim
Options:        --passes 2        there and back again
                --dwell 1.5       seconds at each pose
                --yes             don't ask "ready?" (for scripted runs)
                --pir-off         testing: a person near the robot doesn't stop it (10 min)

Before running: the robot stopped in front of the bottle (scripts/approach.py
--target-cm 7 --final-creep 12), the arm in PARK, hands clear of the arm.
Ctrl+C stops it: the arm stops where it is, the arm LED goes off.
"""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # so "import robot" works

import robot.sanitize as sanitize
from robot.arm_control import Arm
from robot.config import load_config
from robot.sanitize import SanitizeSettings, Sanitizer


def run_sim(settings: SanitizeSettings, say=print):
    """The same run on the fake robot. Returns (result, fake robot)."""
    from sim import world
    from sim.robot import SimClock, SimRobot
    clock = SimClock()
    bot = SimRobot(world.open_room(), clock)
    arm = Arm(bot)
    bot.arm = list(arm.poses["park"])           # it starts in park, like after an approach
    bot.light(255)                               # the light bar was on (cleaning)
    old = sanitize.time
    sanitize.time = clock
    try:
        result = Sanitizer(arm, bot, settings, say=say).run()
    finally:
        sanitize.time = old
    return result, bot


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--sim", action="store_true", help="run on the fake robot (laptop)")
    p.add_argument("--passes", type=int)
    p.add_argument("--dwell", type=float)
    p.add_argument("--yes", action="store_true")
    p.add_argument("--pir-off", action="store_true")
    a = p.parse_args()

    config = load_config()
    settings = SanitizeSettings.from_config(config)
    if a.passes:
        settings.passes = a.passes
    if a.dwell is not None:
        settings.dwell_s = a.dwell

    if a.sim:
        result, bot = run_sim(settings)
        print(f"Result: {result}   simulated time: {bot.clock.t:.0f} s")
        for t, angles, led, bar in bot.arm_log:
            print(f"  {t:5.1f} s  {list(angles)}  arm LED {led:3d}  light bar {bar:3d}")
        return 0 if result == "done" else 1

    from robot.ports import find_esp32_port
    from robot.serial_link import LinkError, SerialLink
    config["serial"]["port"] = find_esp32_port(config["serial"]["port"])
    if not a.yes:
        answer = input("Robot stopped at the bottle, arm in PARK, hands clear? [y/N] ")
        if answer.strip().lower() != "y":
            print("Not started.")
            return 1
    try:
        with SerialLink.from_config(config) as link:
            time.sleep(1.2)
            if a.pir_off:
                link.set_pir_lock(False)
                time.sleep(1)      # let the ESP32 answer, or a person seen just now still stops the run
                print("PIR lock OFF for testing (back on by itself after 10 min)")
            arm = Arm(link)
            sanitizer = Sanitizer(arm, link, settings)
            if link.arm_angles() is None:
                # A new connection doesn't know the angles: we said it's in park.
                sanitizer.at = list(arm.poses["park"])
            try:
                result = sanitizer.run()
            except KeyboardInterrupt:
                link.arm_stop()
                link.arm_light(0)
                print("\nStopped by you: the arm stopped where it is, arm LED off.")
                return 1
    except LinkError as e:
        print(f"FAIL: {e}")
        return 1
    print(f"Result: {result}")
    return 0 if result == "done" else 1


if __name__ == "__main__":
    sys.exit(main())
