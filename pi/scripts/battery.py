"""Battery percentage by counting energy (see robot/battery.py).

Run on the Pi:
  python scripts/battery.py status     # how full the pack is
  python scripts/battery.py full       # you just put in a charged pack
  python scripts/battery.py died       # the Pi ran out of power on this pack (measures it)
  python scripts/battery.py log        # keep counting until Ctrl+C (when nothing else runs)

robotd, approach, coverage and explore count by themselves while they run.
"""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from robot.battery import BatteryGauge, read_pmic_watts   # noqa: E402
from robot.config import load_config                       # noqa: E402
from robot.power import PowerMonitor                       # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=["status", "full", "died", "log"])
    args = ap.parse_args()
    config = load_config()
    gauge = BatteryGauge.from_config(config)

    if args.command == "full":
        gauge.mark_full()
        print("Marked full: counting from 0 Wh now.")
    elif args.command == "died":
        wh = gauge.mark_died()
        if wh:
            print(f"Measured this pack: {wh:.2f} Wh. Capacity is now {gauge.capacity_wh():.2f} Wh "
                  f"(middle of {len(gauge.load()['runs'])} run(s)).")
        else:
            print("Nothing measured: the pack wasn't marked full, or almost nothing was used.")
        print("Charge the pack, put it in, then run: python scripts/battery.py full")
    elif args.command == "log":
        monitor = PowerMonitor.from_config(config)
        print("Counting every", monitor.check_every_s, "s. Ctrl+C to stop.")
        try:
            while True:
                monitor.check()
                if monitor.battery:
                    print(time.strftime("%H:%M:%S"), monitor.battery.describe(), flush=True)
                time.sleep(monitor.check_every_s)
        except KeyboardInterrupt:
            pass
        return 0

    w = read_pmic_watts()
    print(gauge.report().describe())
    print(f"Pi power now: {w:.2f} W" if w is not None else "Pi power now: can't read (not a Pi 5?)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
