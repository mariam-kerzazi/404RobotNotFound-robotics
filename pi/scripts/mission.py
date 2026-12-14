#!/usr/bin/env python3
"""The whole mission: clean in rows, and sanitize each cup/bottle found on the way.

  python scripts/mission.py --sim                 # on the laptop, in the simulator
  python3 scripts/mission.py --max-rows 3 --pir-off    # on the robot (on the floor!)

On the robot, robotd normally runs the mission (the panel's "Start cleaning"). This script
runs the same code without robotd, for floor tests. Stop robotd first: only one program
can use the ESP32. NOTE: the front camera's person stop (robot/front_guard.py) only works in
robotd, not here: here only the PIR behind the robot stops it for people.
"""
import argparse
import sys
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from robot.arm_control import Arm                      # noqa: E402
from robot.config import PI_DIR, load_config           # noqa: E402
from robot.explore import Explorer, ExploreSettings    # noqa: E402
from robot.logsetup import setup_logging               # noqa: E402
from robot.mission import MissionRunner                # noqa: E402


def run_sim(config: dict, room=None, say=print, on_event=None, sim_settings=None, before_run=None):
    """The mission on the fake robot. Returns (result, runner, fake robot)."""
    from robot import approach, coverage, explore, mission, sanitize
    from sim import world
    from sim.robot import SimClock, SimIMU, SimRobot, SimSettings

    # The fake camera sits in the middle of the front, looking straight ahead.
    a = config.setdefault("approach", {})
    a.update(camera_right_cm=0.0, camera_yaw_deg=0.0)
    es = ExploreSettings.from_config(config)
    sim = sim_settings or SimSettings(cm_per_s_at_full=es.drive_cm_per_s / es.drive_speed,
                                      deg_per_s_at_full=es.turn_deg_per_s / es.turn_speed)
    clock = SimClock()
    bot = SimRobot(room or world.open_room(), clock, sim)
    arm = Arm(bot)
    bot.arm = list(arm.poses["park"])
    modules = (approach, coverage, explore, mission, sanitize)
    old = [m.time for m in modules]
    for m in modules:
        m.time = clock                      # everything runs on simulated time
    try:
        ex = Explorer(bot, es, say=lambda *_: None, imu=SimIMU(bot))
        look = lambda: bot.camera_items(half_fov_deg=float(a.get("half_fov_deg", 26)),
                                        width_k=float(a.get("width_k", 8.26)),
                                        width_c=float(a.get("width_c", -21.3)))
        runner = MissionRunner(ex, look, arm, config, say=say, on_event=on_event)
        if before_run:
            before_run(bot, runner)
        result = runner.run()
    finally:
        for m, t in zip(modules, old):
            m.time = t
    return result, runner, bot


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--sim", action="store_true", help="run in the simulator (laptop)")
    p.add_argument("--max-rows", type=int)
    p.add_argument("--max-minutes", type=float)
    p.add_argument("--no-light", action="store_true", help="leave the light bar off (testing)")
    p.add_argument("--pir-off", action="store_true")
    p.add_argument("--yes", action="store_true")
    args = p.parse_args()

    config = load_config()
    cov = config.setdefault("coverage", {})
    if args.max_rows:
        cov["max_rows"] = args.max_rows
    if args.max_minutes:
        cov["max_minutes"] = args.max_minutes
    if args.no_light:
        cov["light_level"] = 0

    def show(kind, detail):
        if kind not in ("phase",):
            print(f"  [{kind}] {detail}")

    if args.sim:
        result, runner, bot = run_sim(config, say=lambda m: print(f"{bot_clock(bot_ref)} {m}"),
                                      on_event=show, before_run=lambda b, r: bot_ref.append(b))
        print(f"\nResult: {result}. Items sanitized: {runner.items_sanitized}. "
              f"Rows: {runner.cov.rows_done}. Bumps: {bot.bumps}.")
        return 0
    return run_real(args, config, show)


bot_ref = []


def bot_clock(ref) -> str:
    if not ref:
        return ""
    t = ref[0].clock.monotonic()
    return f"[{int(t // 60):02d}:{int(t % 60):02d}]"


def run_real(args, config: dict, show) -> int:
    from robot.imu import find_imu
    from robot.power import PowerMonitor
    from robot.serial_link import LinkError, SerialLink
    from robot.vision import PersonDetector

    setup_logging(config)
    if not args.yes and input("Robot ON THE FLOOR, area clear, arm in park? Type y: ").strip().lower() != "y":
        return 1

    power = PowerMonitor.from_config(config)
    power.check()

    def safe_to_move():
        if power.status().level == "critical":
            return f"Pi power critical ({power.status().describe()})"
        return None

    imu = find_imu(config)
    if imu is None:
        print("FAIL: no IMU found: the mission's turns need it.")
        return 1
    # Weak sightings (20 %+) let the approach keep following an item it already saw at 40 %+.
    vision = config.setdefault("vision", {})
    vision["item_threshold"] = min(float(vision.get("item_threshold", 0.4)), 0.2)
    try:
        detector = PersonDetector.from_config(config)
        detector.open()
    except Exception as e:
        print(f"FAIL: could not start the camera or AI HAT: {e}")
        return 1

    def look_items():
        _, items = detector.detect_all(skip=1)
        return items

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out = PI_DIR / "logs" / "maps" / f"mission_{stamp}"
    runner = None
    try:
        with SerialLink.from_config(config) as link:
            time.sleep(1.2)
            if args.pir_off:
                link.set_pir_lock(False)
                print("PIR lock OFF for testing (back on by itself after 10 min)")
            power.start()
            ex = Explorer(link, ExploreSettings.from_config(config), safe_to_move=safe_to_move, imu=imu)
            runner = MissionRunner(ex, look_items, Arm(link), config, on_event=show)
            print("Mission: cleaning rows, sanitizing cups/bottles on the way. Ctrl+C stops.")
            result = runner.run()
            power.stop()
    except LinkError as e:
        print(f"FAIL: {e}")
        return 1
    except KeyboardInterrupt:
        print("\nStopped by you (wheels stop within 0.3 s, lights off).")
        result = "stopped"
    finally:
        detector.close()

    if runner is None or runner.cov is None:
        return 1
    print(f"\nResult: {result}. Items sanitized: {runner.items_sanitized}. Rows: {runner.cov.rows_done}.")
    for k in runner.known:
        print(f"  {k.label} at x {k.x:.0f}, y {k.y:.0f}: {k.result}")
    runner.ex.map.save_json(out.with_suffix(".json"))
    if runner.ex.map.save_png(out.with_suffix(".png")):
        print(f"Map: {out.with_suffix('.png')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
