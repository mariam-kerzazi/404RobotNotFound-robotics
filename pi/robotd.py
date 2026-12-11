#!/usr/bin/env python3
"""The robot program: serves the live feed for the monitor panel.

Plan: .plans/robot-monitor-spec.md. Built one step at a time:
  step 1:    fake mode, for building the panel on the laptop
  step 3:    the real robot: ESP32 link, power, IMU, and the STOP / PIR-off commands
  step 4:    camera + AI (video, boxes, "run detection"): robot/service/camera_feed.py
  step 5:    cleaning missions ("Start cleaning"): robot/mission.py in its own thread
  step 6:    systemd (not yet)

    python robotd.py                        # on the Pi (it owns the ESP32's serial port)
    python robotd.py --fake                 # on the laptop: http://127.0.0.1:8080/state
    python robotd.py --make-token           # make the token that commands need

Only one program can use the ESP32's serial port, and only one the webcam: stop robotd.py
before running a test script or main.py, and the other way round (--no-camera leaves the
webcam free but keeps the serial port).

Then start the panel with:  python panel/panel.py --fake
"""
import argparse
import logging
import secrets
import sys
import time
from pathlib import Path

from robot.config import PI_DIR, load_config

log = logging.getLogger("robotd")

TOKEN_FILE = PI_DIR / "secrets" / "panel_token"
PANEL_TOKENS = PI_DIR.parent / "panel" / "secrets" / "robot_tokens.yaml"


def read_token(path: Path = TOKEN_FILE):
    try:
        return path.read_text(encoding="utf-8").strip() or None
    except OSError:
        return None


def make_token(robot: str) -> int:
    token = secrets.token_urlsafe(24)
    TOKEN_FILE.parent.mkdir(parents=True, exist_ok=True)
    TOKEN_FILE.write_text(token + "\n", encoding="utf-8")
    print(f"Wrote the robot's token to {TOKEN_FILE}")
    if PANEL_TOKENS.parent.parent.is_dir():   # the panel is here too (laptop): give it the token
        import yaml
        tokens = {}
        if PANEL_TOKENS.exists():
            tokens = yaml.safe_load(PANEL_TOKENS.read_text(encoding="utf-8")) or {}
        tokens[robot] = token
        PANEL_TOKENS.parent.mkdir(parents=True, exist_ok=True)
        PANEL_TOKENS.write_text(yaml.safe_dump(tokens), encoding="utf-8")
        print(f"Wrote it to {PANEL_TOKENS} as well (for {robot}).")
    print("Both folders are git-ignored. For the real robot, put the same token in the laptop's\n"
          f"panel/secrets/robot_tokens.yaml as:   {robot}: <token>")
    return 0


def make_real_robot(config: dict, name: str, history_dir: Path, camera: bool = True):
    from robot.imu import find_imu
    from robot.ports import find_esp32_port
    from robot.service.real import RealRobot, git_version

    from robot.service.camera_feed import CameraFeed

    config["serial"]["port"] = find_esp32_port(config["serial"]["port"])
    make_camera = (lambda on_vision: CameraFeed.from_config(config, on_vision=on_vision, robot_name=name))
    return RealRobot(config, name, history_dir, find_imu=lambda: find_imu(config),
                     version=git_version(PI_DIR.parent), make_camera=make_camera if camera else None)


def main(argv=None) -> int:
    config = load_config()
    mon = config.get("monitor", {})
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--fake", action="store_true", help="pretend robot (laptop, no hardware)")
    parser.add_argument("--host", help="address to listen on (default: config monitor.host, or 127.0.0.1 with --fake)")
    parser.add_argument("--port", type=int, default=mon.get("port", 8080))
    parser.add_argument("--name", default=mon.get("name", "robot1"))
    parser.add_argument("--make-token", action="store_true", help="make the token commands need, then quit")
    parser.add_argument("--no-person", action="store_true", help="--fake: nobody walks by")
    parser.add_argument("--still", action="store_true", help="--fake: the camera scene never moves")
    parser.add_argument("--no-camera", action="store_true",
                        help="real robot: leave the webcam free (for scripts like approach.py)")
    parser.add_argument("--no-auto-start", action="store_true",
                        help="don't start a mission by itself after boot (config monitor.auto_start)")
    args = parser.parse_args(argv)

    if args.make_token:
        return make_token(args.name)

    if args.fake:
        logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)-7s %(name)s: %(message)s")
    else:
        from robot.logsetup import setup_logging
        setup_logging(config)          # screen + logs/robot.log
    from robot.service.server import MonitorServer

    if args.fake:
        from robot.service.fake import FakeRobot
        history_dir = PI_DIR / mon.get("history_dir", "logs") / "fake"
        robot = FakeRobot(args.name, history_dir, person_every_s=None if args.no_person else 75.0,
                          still=args.still)
        host = args.host or "127.0.0.1"
        what = "Fake robot"
    else:
        robot = make_real_robot(config, args.name, PI_DIR / mon.get("history_dir", "logs"), camera=not args.no_camera)
        host = args.host or mon.get("host", "0.0.0.0")
        what = "Robot"
    token = read_token()
    server = MonitorServer(robot, host=host, port=args.port, token=token)   # fails fast if the port is taken
    robot.start()
    server.start()
    robot.hub.start(mon.get("state_every_s", 0.5))
    # Switched on -> cleans by itself (only after a real boot, never on a restart; PIR lock stays on).
    from robot.service.autostart import AutoStart, AutoStartSettings
    auto = AutoStart(robot, AutoStartSettings.from_config(config),
                     marker=PI_DIR / mon.get("history_dir", "logs") / "auto_start_boot.txt")
    if not (args.fake or args.no_auto_start):
        auto.start()
    print(f"{what} '{args.name}' feed: http://{host}:{server.port}/state   (Ctrl+C to stop)")
    if not token:
        print("No token yet, so only STOP works. Run:  python robotd.py --make-token")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        auto.stop()
        robot.hub.stop()
        server.close()
        robot.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
