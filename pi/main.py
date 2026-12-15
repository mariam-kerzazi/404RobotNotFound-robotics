#!/usr/bin/env python3
"""Robot console: try out what the robot can do, by typing commands.

Run on the laptop (ESP32 on USB):   cd pi && python main.py
Run on the Pi:                      cd ~/404RobotNotFound-robotics/pi && python3 main.py
In VS Code: Run and Debug -> "Robot: main program" (or press F5).

The ESP32 port is found automatically. Use --port COM5 to choose it yourself.

Safety (all enforced by the ESP32 itself, not just this program):
- PIR sees motion -> wheels stop, both lights (UV stand-ins) go off and the arm freezes,
  locked until 30 s of no motion.
- Wheels stop by themselves if MOVE isn't repeated every 300 ms.
- Leaving this program (quit, Ctrl+C or an error) stops the wheels and turns both lights off.
- Pi power is checked every 5 s. Low = warning. Critical (under-voltage right now) = wheels
  stopped and both lights off, because the Pi may shut off any moment.

Later this file becomes the robot's self-driving program; for now it's a hands-on console.
"""
import argparse
import logging
import sys
import time

from robot.arm_control import JOINTS, Arm, joint_index
from robot.config import load_config
from robot.logsetup import setup_logging
from robot.ports import find_esp32_port
from robot.power import PowerMonitor, PowerStatus
from robot.serial_link import LinkError, SerialLink

HELP = """
Commands:
  status              everything the robot knows right now (just Enter does this too)
  on | off            light strip under the robot full on / off
  light <0-255>       light strip at a brightness
  ping                round-trip time to the ESP32
  power               the Pi's power supply (voltage, under-voltage)
  pir off | pir on    TESTING ONLY: stop/start the PIR locking the robot
                      (it turns itself back on after 10 min and when the ESP32 restarts)
  watch [seconds]     live status every 0.5 s (default 10 s; Ctrl+C stops early)
  look [seconds]      people in front: camera + AI HAT (Pi only, default 5 s)
  drive <dir> [sec]   wheels, dir = forward back left right turnleft turnright (default 1 s)
                      needs the 18650 batteries; wheels off the ground the first time!
  stop                stop the wheels
Arm (moves smoothly; a person (PIR) freezes it and turns its light off):
  arm                 joint angles and saved poses
  joint <j> <angle>   move one joint, j = base shoulder upper wrist claw (or 0-4)
  nudge <j> <+-deg>   move one joint a little, e.g. nudge shoulder -5 (for teaching)
  pose <name>         go to a saved pose, e.g. pose rest
  pose save <name>    remember where the arm is now, e.g. pose save reach
  armlight on|off|N   the arm's "sanitize" light (separate from the strip)
  sanitize            the U around the bottle (robot/sanitize.py); bottle ~7 cm in front
  armstop | limp      freeze the arm | let the servos go limp (arm may sag)
  help                this list
  quit                lights off, wheels stopped, exit
""".strip()

# (vx forward, vy left, wz counter-clockwise) for each drive direction
DIRECTIONS = {
    "forward": (1, 0, 0), "back": (-1, 0, 0),
    "left": (0, 1, 0), "right": (0, -1, 0),
    "turnleft": (0, 0, 1), "turnright": (0, 0, -1),
}


class Console:
    def __init__(self, link: SerialLink, speed: float):
        self.link = link
        self.speed = speed
        self.light_level = 0
        self.drive_confirmed = False
        self.config = None       # set by main(); used to start the camera for "look"
        self.eyes = None         # PersonDetector, started on the first "look"
        self.arm = Arm(link)
        self.power = None        # PowerMonitor, set by main()

    # ---------------------------------------------------------------- display

    def status_line(self) -> str:
        cm, age = self.link.distance()
        dist = "no reading" if cm is None else ("no echo" if cm == -1 else f"{cm} cm")
        pir = {None: "?", -1: "warming up", 0: "quiet", 1: "MOTION"}[self.link.pir()]
        reason = self.link.lock_reason()
        lock = "unknown (treat as locked)" if reason is None else (f"LOCKED ({reason})" if reason else "unlocked")
        line = f"distance {dist:>9} | PIR {pir:<10} | {lock:<17} | lights {self.light_level}"
        if self.link.pir_lock_on() is False:
            line += f" | PIR LOCK OFF ({self.link.pir_lock_back_in_s()} s left)"
        if self.power is not None and self.power.status().level != "unknown":
            line += f" | power {self.power.status().describe()}"
        return line

    def show_status(self) -> None:
        link = self.link
        print(f"  ESP32      {'connected' if link.is_alive() else 'NOT ANSWERING'}"
              f" on {link.port}, firmware {link.firmware_version or '(no READY seen)'}")
        print(f"  now        {self.status_line()}")
        print(f"  watchdog   stopped the wheels {link.watchdog_count} time(s)")
        if link.restart_count:
            print(f"  restarts   ESP32 rebooted {link.restart_count} time(s) while connected (power dip?)")
        if link.last_error:
            print(f"  last error {link.last_error}")
        if link.is_locked():
            print("  (while locked the ESP32 refuses lights and driving; it unlocks after 30 s with no motion)")
        if self.power is not None and self.power.status().level in ("low", "critical"):
            print(f"  POWER      {self.power.status().describe()}")

    def show_power(self) -> None:
        if self.power is None or self.power.status().level == "unknown":
            print("  power      can't read it here (only on the Pi)")
            return
        s = self.power.check()
        print(f"  power      {s.describe()}")
        if s.level == "low":
            print("             (laptop USB or a weak battery: fine for code, not for driving or the AI HAT)")
        elif s.level == "critical":
            print("             (stop and shut down soon: sudo shutdown -h now)")

    def on_power_change(self, s: PowerStatus) -> None:
        """Called from the power monitor's thread when the level changes."""
        if s.level == "critical":
            try:
                self.link.stop()
                self.link.light(0)
                self.link.arm_light(0)
            except LinkError:
                pass
            print(f"\n  !!! POWER CRITICAL: {s.describe()}. Wheels stopped, lights off."
                  "\n  !!! Charge/swap the Pi's battery. Shut down: sudo shutdown -h now", flush=True)
        elif s.level == "low":
            print(f"\n  ! Power low: {s.describe()}", flush=True)
        else:
            print(f"\n  power OK: {s.describe()}", flush=True)

    def watch(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        try:
            while time.monotonic() < end:
                print("  " + self.status_line())
                time.sleep(0.5)
        except KeyboardInterrupt:
            print()

    def look(self, seconds: float) -> None:
        if self.eyes is None:
            try:
                from robot.vision import PersonDetector
                eyes = PersonDetector.from_config(self.config)
                print(f"  starting the {eyes.camera_name} camera and the AI HAT...")
                eyes.open()
                self.eyes = eyes
            except ImportError:
                print("  look only works on the Pi (camera + AI HAT libraries)")
                return
            except Exception as e:
                print(f"  can't start the camera / AI HAT: {e}")
                return
        end = time.monotonic() + seconds
        try:
            while time.monotonic() < end:
                view = self.eyes.look()
                if view.present:
                    side = "left" if view.offset < -0.33 else ("right" if view.offset > 0.33 else "ahead")
                    print(f"  PERSON x{view.count}, {side}, fills {view.height:.0%} of the picture"
                          f"{', NEAR' if view.near else ''} ({view.score:.0%} sure)")
                else:
                    print("  nobody")
                time.sleep(0.5)
        except KeyboardInterrupt:
            print()

    def close(self) -> None:
        if self.eyes is not None:
            self.eyes.close()
            self.eyes = None

    # ---------------------------------------------------------------- actions

    def set_lights(self, level: int) -> None:
        self.link.last_error = None
        self.link.light(level)
        time.sleep(0.2)  # give the ESP32 time to answer
        if self.link.last_error:
            print(f"  refused: {self.link.last_error}")
            self.light_level = 0
        else:
            self.light_level = level
            print(f"  lights {level}")

    def drive(self, direction: str, seconds: float) -> None:
        if direction not in DIRECTIONS:
            print(f"  unknown direction; use one of: {' '.join(DIRECTIONS)}")
            return
        if not 0 < seconds <= 3:
            print("  keep it between 0 and 3 seconds")
            return
        if self.link.is_locked():
            print(f"  locked ({self.link.lock_reason()}): the ESP32 won't drive yet")
            return
        if self.power is not None and self.power.status().level == "critical":
            print(f"  not driving: Pi power is critical ({self.power.status().describe()})")
            return
        if not self.drive_confirmed:
            answer = input("  Wheels off the ground (or floor clear)? Type y: ")
            if answer.strip().lower() != "y":
                print("  cancelled")
                return
            self.drive_confirmed = True
        vx, vy, wz = (self.speed * v for v in DIRECTIONS[direction])
        self.link.last_error = None
        print(f"  {direction} at {self.speed:.2f} for {seconds:.1f} s (Ctrl+C stops)")
        self.link.move_for(vx, vy, wz, seconds)
        if self.link.last_error:
            print(f"  ESP32 said: {self.link.last_error}")

    def show_arm(self) -> None:
        a = self.link.arm_angles()
        if a is None:
            print("  arm hasn't moved yet (limp; starts from the rest pose on the first move)")
        else:
            print("  arm   " + "  ".join(f"{n} {v}" for n, v in zip(JOINTS, a)))
        print("  poses " + ", ".join(f"{n} {p}" for n, p in self.arm.poses.items()))

    def arm_result(self, ok: bool) -> None:
        if ok:
            a = self.link.arm_angles()
            print("  arm   " + "  ".join(f"{n} {v}" for n, v in zip(JOINTS, a or [])))
        elif self.link.is_locked():
            print(f"  arm stopped: locked ({self.link.lock_reason()}); it unlocks after 30 s with no motion")
        else:
            print(f"  arm move failed: {self.link.last_error or 'no answer'}")

    def arm_command(self, cmd: str, args) -> None:
        if cmd == "arm":
            self.show_arm()
        elif cmd == "joint" and len(args) == 2:
            self.arm_result(self.arm.joint(joint_index(args[0]), float(args[1])))
        elif cmd == "nudge" and len(args) == 2:
            self.arm_result(self.arm.nudge(joint_index(args[0]), float(args[1])))
        elif cmd == "pose" and len(args) == 2 and args[0] == "save":
            angles = self.arm.save(args[1])
            print(f"  saved pose {args[1]}: {angles}")
        elif cmd == "pose" and len(args) == 1:
            self.arm_result(self.arm.pose(args[0], ms=1500))
        elif cmd == "armlight" and len(args) == 1:
            level = {"on": 255, "off": 0}.get(args[0])
            level = int(args[0]) if level is None else level
            self.link.last_error = None
            self.link.arm_light(level)
            time.sleep(0.2)
            print(f"  refused: {self.link.last_error}" if self.link.last_error else f"  arm light {level}")
        elif cmd == "sanitize":
            from robot.sanitize import Sanitizer, SanitizeSettings
            settings = SanitizeSettings.from_config(self.config or {})
            result = Sanitizer(self.arm, self.link, settings, say=lambda s: print("  " + s)).run()
            print({
                "done": "  sanitized, arm back in park",
                "person": "  STOPPED: person detected. Light off, arm frozen. Waits 30 s with no motion.",
                "no_pose": "  missing arm poses: arm_poses.yaml needs park and the 5 U poses",
                "stopped": "  stopped",
                "refused": f"  stopped: {self.link.last_error or self.link.lock_reason() or 'arm did not finish'}",
            }.get(result, "  " + result))
        elif cmd == "armstop":
            self.link.arm_stop()
            print("  arm frozen")
        elif cmd == "limp":
            self.link.arm_limp()
            print("  servos limp (the arm may sag)")
        else:
            print("  don't know that one; type help")

    # ---------------------------------------------------------------- loop

    def run(self) -> None:
        print(HELP)
        print()
        self.show_status()
        while True:
            try:
                words = input("\nrobot> ").strip().lower().split()
            except EOFError:
                return
            cmd, args = (words[0], words[1:]) if words else ("status", [])
            try:
                if cmd in ("quit", "exit", "q"):
                    return
                elif cmd == "status":
                    self.show_status()
                elif cmd == "help":
                    print(HELP)
                elif cmd == "on":
                    self.set_lights(255)
                elif cmd == "off":
                    self.set_lights(0)
                elif cmd == "light" and len(args) == 1:
                    self.set_lights(int(args[0]))
                elif cmd == "pir" and args in (["off"], ["on"]):
                    self.link.set_pir_lock(args[0] == "on")
                    time.sleep(1.2)  # the ESP32 reports PIRLOCK once a second
                    if self.link.pir_lock_on() is False:
                        print("  !!! PIR LOCK OFF (testing): a person behind the robot will NOT stop it.")
                        print(f"  !!! Back on by itself in {self.link.pir_lock_back_in_s()} s, or type: pir on")
                    elif self.link.pir_lock_on():
                        print("  PIR lock ON: motion stops the robot again (needs 30 s of quiet to unlock)")
                    else:
                        print("  no answer about the PIR lock: is the ESP32 firmware 0.5.0 or newer?")
                elif cmd == "power":
                    self.show_power()
                elif cmd == "ping":
                    rtt = self.link.ping()
                    print(f"  PONG in {rtt * 1000:.1f} ms" if rtt is not None else "  no answer")
                elif cmd == "look":
                    self.look(float(args[0]) if args else 5)
                elif cmd == "watch":
                    self.watch(float(args[0]) if args else 10)
                elif cmd == "drive" and args:
                    self.drive(args[0], float(args[1]) if len(args) > 1 else 1.0)
                elif cmd == "stop":
                    self.link.stop()
                    print("  stopped")
                elif cmd in ("arm", "joint", "nudge", "pose", "armlight", "sanitize", "armstop", "limp"):
                    self.arm_command(cmd, args)
                else:
                    print("  don't know that one; type help")
            except ValueError as e:
                print(f"  bad value: {e}")
            except LinkError as e:
                print(f"  link problem: {e} (wheels stop by themselves)")
            except KeyboardInterrupt:
                self.link.stop()
                self.link.arm_stop()
                self.link.arm_light(0)
                print("\n  stopped wheels and arm, arm light off (Ctrl+C again at the prompt to quit)")


def main() -> int:
    config = load_config()
    parser = argparse.ArgumentParser(description="Robot console")
    parser.add_argument("--port", help="serial port, e.g. COM5 or /dev/ttyUSB0 (default: find it)")
    parser.add_argument("--verbose", action="store_true", help="show every log message on screen")
    args = parser.parse_args()

    setup_logging(config)
    if not args.verbose:
        # Keep the console readable: details still go to logs/robot.log.
        logging.getLogger().handlers[1].setLevel(logging.WARNING)

    port = args.port or find_esp32_port(config["serial"]["port"])
    if not port:
        print("Can't find the ESP32. Is its USB cable plugged in? (Or give --port.)")
        return 1
    config["serial"]["port"] = port

    print(f"Connecting to the ESP32 on {port}...")
    try:
        with SerialLink.from_config(config) as link:
            time.sleep(1.2)  # let the first PIR / LOCK / DIST messages arrive
            console = Console(link, speed=config["drive"]["test_speed"])
            console.config = config
            console.power = PowerMonitor.from_config(config, on_change=console.on_power_change)
            console.power.start()
            try:
                console.run()
            finally:
                console.power.stop()
                console.close()
                try:
                    link.light(0)      # both UV stand-ins off whenever we leave
                    link.arm_light(0)
                except LinkError:
                    pass
    except LinkError as e:
        print(f"ESP32 problem: {e}")
        print("Is another program using the port (Arduino serial monitor, a test script)?")
        return 1
    except KeyboardInterrupt:
        pass
    print("Bye: wheels stopped, both lights off.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
