#!/usr/bin/env python3
"""Run the cleaning drive (robot/coverage.py: back-and-forth rows, light bar on) in the 2D
simulator, on the laptop. No robot needed.

Run:      cd pi && python scripts/sim_coverage.py
Options:  --room open|corridor     which room (default open: 3 x 4 m)
          --no-imu                 timed turns instead of the IMU
          --drive-scale 0.9        the robot really drives 10 % less than it thinks
          --turn-scale 0.9         timed turns really turn 10 % less (only with --no-imu)
          --noise 2                ultrasonic noise in cm
          --seed 1                 change the noise

Prints how much of the floor the robot really passed over, and saves
logs/sim/coverage_<room>.png (green = real path, orange = what the robot thinks).
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # so "import robot" and "import sim" work

import robot.coverage as coverage
import robot.explore as explore
from robot.config import PI_DIR, load_config
from sim import world
from sim.draw import save_png
from sim.robot import SimClock, SimIMU, SimRobot, SimSettings
from sim.score import coverage_percent


def run(room_name: str = "open", use_imu: bool = True, sim: SimSettings = None,
        config: dict = None, say=print, before_run=None):
    """Returns (result, robot, coverage). Used by the tests too.
    before_run(robot), if given, is called just before the drive starts (tests use it)."""
    config = config if config is not None else load_config()
    es = explore.ExploreSettings.from_config(config)
    cs = coverage.CoverageSettings.from_config(config)
    sim = sim or SimSettings(cm_per_s_at_full=es.drive_cm_per_s / es.drive_speed,
                             deg_per_s_at_full=es.turn_deg_per_s / es.turn_speed)
    room = world.home_corridor() if room_name == "corridor" else world.open_room()
    clock = SimClock()
    bot = SimRobot(room, clock, sim)
    old = explore.time, coverage.time
    explore.time = coverage.time = clock       # both now run on simulated time
    try:
        ex = explore.Explorer(bot, es, say=lambda *_: None, imu=SimIMU(bot) if use_imu else None)
        # The fake camera: a cup/bottle in the path close ahead. Coverage goes around it.
        cov = coverage.Coverage(ex, cs, say=say,
                                on_row_step=lambda: "item" if bot.item_ahead() else None)
        if before_run:
            before_run(bot)
        result = cov.run()
    finally:
        explore.time, coverage.time = old
    return result, bot, cov


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--room", choices=["open", "corridor"], default="open")
    p.add_argument("--no-imu", action="store_true")
    p.add_argument("--drive-scale", type=float, default=1.0)
    p.add_argument("--turn-scale", type=float, default=1.0)
    p.add_argument("--noise", type=float, default=0.0)
    p.add_argument("--seed", type=int, default=0)
    a = p.parse_args()

    config = load_config()
    es = explore.ExploreSettings.from_config(config)
    sim = SimSettings(cm_per_s_at_full=es.drive_cm_per_s / es.drive_speed,
                      deg_per_s_at_full=es.turn_deg_per_s / es.turn_speed,
                      drive_scale=a.drive_scale, turn_scale=a.turn_scale,
                      sonar_noise_cm=a.noise, seed=a.seed)
    result, bot, cov = run(a.room, not a.no_imu, sim, config)

    pct = coverage_percent(bot.room, bot.path)
    believed = [(q.x, q.y) for q in [explore.Pose()] + cov.ex.map.poses]
    print(f"result: {result}   rows: {cov.rows_done}   simulated time: {bot.clock.t / 60:.1f} min   "
          f"bumps: {bot.bumps}")
    print(f"floor really covered: {pct:.0f} %   light bar on while moving: "
          f"{bot.lit_moving_s:.0f} s, off while moving: {bot.dark_moving_s:.0f} s, at the end: {bot.light_level}")
    out = PI_DIR / "logs" / "sim" / f"coverage_{a.room}.png"
    if save_png(out, bot, believed, cov.ex.map.points, f"{a.room}: {result}, {pct:.0f} % covered"):
        print(f"picture: {out}")
    return 0 if bot.bumps == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
