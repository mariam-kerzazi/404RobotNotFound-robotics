#!/usr/bin/env python3
"""Run the REAL explorer (robot/explore.py) in the 2D simulator, on the laptop. No robot needed.

Run:      cd pi && python scripts/sim_explore.py
Options:  --room corridor|open    which room (default corridor = the home test spot)
          --rounds 3              scan + step this many times
          --no-imu                timed turns instead of the IMU
          --drive-scale 0.9       the robot really drives 10 % less than it thinks
          --turn-scale 0.9        timed turns really turn 10 % less (only with --no-imu)
          --noise 2               ultrasonic noise in cm
          --seed 1                change the noise

Saves logs/sim/explore_<room>.png: green = real path, orange = what the robot thinks.
Prints how often it bumped into something (it should be 0).
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # so "import robot" and "import sim" work

import robot.explore as explore
from robot.config import PI_DIR, load_config
from sim import world
from sim.draw import save_png
from sim.robot import SimClock, SimIMU, SimRobot, SimSettings


def run(room_name: str = "corridor", rounds: int = 3, use_imu: bool = True,
        sim: SimSettings = None, config: dict = None, say=print):
    """Returns (result, robot, explorer). Used by the tests too."""
    config = config if config is not None else load_config()
    s = explore.ExploreSettings.from_config(config)
    sim = sim or SimSettings(cm_per_s_at_full=s.drive_cm_per_s / s.drive_speed,
                             deg_per_s_at_full=s.turn_deg_per_s / s.turn_speed)
    room = world.home_corridor() if room_name == "corridor" else world.open_room()
    clock = SimClock()
    bot = SimRobot(room, clock, sim)
    old_time = explore.time
    explore.time = clock                       # the explorer now runs on simulated time
    try:
        ex = explore.Explorer(bot, s, say=say, imu=SimIMU(bot) if use_imu else None)
        result = ex.run(rounds)
    finally:
        explore.time = old_time
    return result, bot, ex


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--room", choices=["corridor", "open"], default="corridor")
    p.add_argument("--rounds", type=int, default=3)
    p.add_argument("--no-imu", action="store_true")
    p.add_argument("--drive-scale", type=float, default=1.0)
    p.add_argument("--turn-scale", type=float, default=1.0)
    p.add_argument("--noise", type=float, default=0.0)
    p.add_argument("--seed", type=int, default=0)
    a = p.parse_args()

    config = load_config()
    s = explore.ExploreSettings.from_config(config)
    sim = SimSettings(cm_per_s_at_full=s.drive_cm_per_s / s.drive_speed,
                      deg_per_s_at_full=s.turn_deg_per_s / s.turn_speed,
                      drive_scale=a.drive_scale, turn_scale=a.turn_scale,
                      sonar_noise_cm=a.noise, seed=a.seed)
    result, bot, ex = run(a.room, a.rounds, not a.no_imu, sim, config)

    believed = [(q.x, q.y) for q in [explore.Pose()] + ex.map.poses]
    off = ((bot.pose.x - ex.pose.x) ** 2 + (bot.pose.y - ex.pose.y) ** 2) ** 0.5
    print(f"result: {result}   simulated time: {bot.clock.t:.0f} s   bumps: {bot.bumps}")
    print(f"really at x {bot.pose.x:.0f}, y {bot.pose.y:.0f} cm, heading {bot.pose.heading:+.0f} deg; "
          f"thinks x {ex.pose.x:.0f}, y {ex.pose.y:.0f} ({off:.0f} cm off)")
    out = PI_DIR / "logs" / "sim" / f"explore_{a.room}.png"
    if save_png(out, bot, believed, ex.map.points, f"{a.room}: {result}, bumps {bot.bumps}"):
        print(f"picture: {out}")
    return 0 if bot.bumps == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
