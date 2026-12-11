"""Battery percentage by counting energy (no extra hardware).

The Pi's power input is regulated: it stays at about 5.0-5.2 V until the pack is
almost empty, then drops in the last minute or two. So the voltage can say "about to
die", but not "40 % left". Instead we count energy:

    watts  = sum of volts x amps over the Pi 5's power rails (vcgencmd pmic_read_adc)
    wh_used = watts added up over time since the pack was marked full
    percent = 100 x (1 - wh_used / capacity_wh)

capacity_wh is learned: each time the Pi dies on a pack that was marked full, the
energy used on that pack is one measurement. The middle value (median) of those runs
is the capacity. The PMIC rails don't include USB devices and the HAT, so the watts
are lower than the pack really gives; the capacity is learned in the same units, so
that cancels out.

Everything lives in one small file, logs/battery.json. Every update reads the file,
adds the energy since the last update in the file, and writes it back. So two
programs that both update it (say, robotd and a script) never count the same seconds
twice.

Commands (scripts/battery.py): "full" when a charged pack goes in, "died" after the
Pi ran out of power, "status" to see the %.
"""
from __future__ import annotations

import json
import logging
import re
import statistics
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional

log = logging.getLogger(__name__)

MAX_STEP_S = 30.0       # readings closer than this are added up exactly
MIN_RUN_WH = 1.0        # a "run" shorter than this isn't a real capacity measurement
AVG_WEIGHT = 0.05       # how fast the average watts follow new readings


# --------------------------------------------------------------------------- reading

_RAIL = re.compile(r"^\s*(\S+)_([AV])\s+(?:current|volt)\(\d+\)=\s*([0-9.]+)\s*[AV]", re.M)


def parse_pmic_watts(text: str) -> Optional[float]:
    """Add up volts x amps for every rail that has both a _V and an _A line.

    '  VDD_CORE_A current(7)=2.1A' + '  VDD_CORE_V volt(15)=0.8V' -> 1.68 W
    EXT5V_V has no current line, so it isn't counted.
    """
    amps, volts = {}, {}
    for name, kind, value in _RAIL.findall(text):
        (amps if kind == "A" else volts)[name] = float(value)
    pairs = [amps[n] * volts[n] for n in amps if n in volts]
    return sum(pairs) if pairs else None


def read_pmic_watts() -> Optional[float]:
    from robot.power import _vcgencmd
    return parse_pmic_watts(_vcgencmd("pmic_read_adc"))


def read_boot_id() -> str:
    try:
        return Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    except OSError:
        return "no-boot-id"


def read_uptime_s() -> float:
    try:
        return float(Path("/proc/uptime").read_text().split()[0])
    except (OSError, ValueError, IndexError):
        return 0.0


# --------------------------------------------------------------------------- gauge

@dataclass
class BatteryReport:
    percent: Optional[float]       # None = not known yet (no full mark, or no capacity learned)
    wh_used: Optional[float]       # since the full mark; None = no full mark
    capacity_wh: Optional[float]   # learned (median of runs) or from config
    runs: int                      # how many full-to-dead runs were measured
    watts: Optional[float]         # last reading
    minutes_left: Optional[float]  # at the recent average watts
    note: str = ""

    def describe(self) -> str:
        if self.wh_used is None:
            return "battery: unknown (run 'scripts/battery.py full' after putting in a charged pack)"
        used = f"{self.wh_used:.2f} Wh used"
        if self.percent is None:
            return f"battery: {used}, % unknown until the first full-to-dead run ({self.note})"
        left = f", about {self.minutes_left:.0f} min left" if self.minutes_left is not None else ""
        return (f"battery: {self.percent:.0f} % ({used} of {self.capacity_wh:.2f} Wh, "
                f"{self.runs} run(s) measured{left})")

    def as_dict(self) -> dict:
        return {"battery_pct": None if self.percent is None else round(self.percent, 1),
                "battery_wh_used": None if self.wh_used is None else round(self.wh_used, 3),
                "battery_capacity_wh": None if self.capacity_wh is None else round(self.capacity_wh, 3),
                "battery_runs": self.runs,
                "pi_watts": None if self.watts is None else round(self.watts, 2),
                "battery_minutes_left": None if self.minutes_left is None else round(self.minutes_left)}


class BatteryGauge:
    def __init__(self, path: Path, capacity_wh: Optional[float] = None,
                 clock: Callable[[], float] = time.time,
                 boot_id: Callable[[], str] = read_boot_id,
                 uptime_s: Callable[[], float] = read_uptime_s):
        self.path = path
        self.config_capacity_wh = capacity_wh   # used only until a run has been measured
        self._clock = clock
        self._boot_id = boot_id
        self._uptime_s = uptime_s

    @classmethod
    def from_config(cls, config: dict, **kwargs) -> "BatteryGauge":
        from robot.config import PI_DIR
        p = config.get("battery", {})
        return cls(PI_DIR / p.get("file", "logs/battery.json"),
                   capacity_wh=p.get("capacity_wh"), **kwargs)

    # ---- the file

    def load(self) -> dict:
        try:
            state = json.loads(self.path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            state = {}
        state.setdefault("full_at", None)    # time the pack was marked full, None = unknown
        state.setdefault("wh_used", 0.0)
        state.setdefault("wh_estimated", 0.0)  # part of wh_used guessed from the average (gaps)
        state.setdefault("last_t", None)
        state.setdefault("last_w", None)
        state.setdefault("avg_w", None)
        state.setdefault("last_level", None)
        state.setdefault("boot_id", None)
        state.setdefault("runs", [])          # list of {"wh": .., "minutes": .., "ended": ..}
        return state

    def save(self, state: dict) -> None:
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.path.with_suffix(".tmp")
            tmp.write_text(json.dumps(state, indent=1), encoding="utf-8")
            tmp.replace(self.path)
        except OSError as e:
            log.debug("Can't write %s: %s", self.path, e)

    # ---- commands

    def mark_full(self) -> None:
        """A charged pack just went in: start counting from zero."""
        state = self.load()
        now = self._clock()
        state.update(full_at=now, wh_used=0.0, wh_estimated=0.0, last_t=now,
                     last_level=None, boot_id=self._boot_id())
        self.save(state)

    def mark_died(self, ended: Optional[float] = None) -> Optional[float]:
        """The Pi ran out of power: what was used since the full mark is one capacity run.

        Returns the measured Wh, or None if there was nothing to measure.
        """
        state = self.load()
        wh = self._end_run(state, ended)
        self.save(state)
        return wh

    def _end_run(self, state: dict, ended: Optional[float]) -> Optional[float]:
        if state["full_at"] is None:
            return None
        wh = state["wh_used"]
        ended = ended or state["last_t"] or self._clock()
        minutes = (ended - state["full_at"]) / 60
        state["full_at"] = None            # unknown until the next "full"
        if wh < MIN_RUN_WH:
            return None
        state["runs"].append({"wh": round(wh, 3),
                              "minutes": round(minutes, 1),
                              "estimated_wh": round(state["wh_estimated"], 3),
                              "ended": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(ended))})
        return wh

    # ---- counting

    def update(self, watts: Optional[float], level: Optional[str] = None) -> BatteryReport:
        """Add the energy since the last update (by any program) and save."""
        state = self.load()
        now = self._clock()
        boot = self._boot_id()

        if state["boot_id"] is not None and boot != state["boot_id"]:
            # The Pi restarted since the last update. If power was low or critical
            # when we last heard from it, it most likely died: count it as a run.
            if state["last_level"] in ("low", "critical"):
                wh = self._end_run(state, state["last_t"])
                if wh:
                    log.info("Pi restarted after low power: pack measured at %.2f Wh", wh)
            elif state["full_at"] is not None and state["avg_w"]:
                # We don't know when the old boot ended. Count this boot from its start,
                # at the average watts; the end of the old boot is lost (small).
                self._add(state, state["avg_w"] * min(self._uptime_s(), now - (state["last_t"] or now)),
                          estimated=True)
            state["last_t"] = now
        elif state["last_t"] is not None and state["full_at"] is not None:
            dt = now - state["last_t"]
            if 0 < dt <= MAX_STEP_S and watts is not None:
                last_w = state["last_w"] if state["last_w"] is not None else watts
                self._add(state, (watts + last_w) / 2 * dt)          # trapezoid
            elif dt > MAX_STEP_S and state["avg_w"]:
                # Same boot, but nothing was counting (no program running): guess.
                self._add(state, state["avg_w"] * dt, estimated=True)

        if watts is not None:
            state["last_w"] = watts
            state["avg_w"] = watts if state["avg_w"] is None else \
                state["avg_w"] + AVG_WEIGHT * (watts - state["avg_w"])
        state["last_t"] = now
        state["boot_id"] = boot
        if level is not None:
            state["last_level"] = level
        self.save(state)
        return self.report(state)

    @staticmethod
    def _add(state: dict, joules: float, estimated: bool = False) -> None:
        wh = max(0.0, joules) / 3600.0
        state["wh_used"] += wh
        if estimated:
            state["wh_estimated"] += wh

    # ---- the answer

    def capacity_wh(self, state: Optional[dict] = None) -> Optional[float]:
        state = state if state is not None else self.load()
        runs = [r["wh"] for r in state["runs"] if r.get("wh")]
        if runs:
            return statistics.median(runs)
        return self.config_capacity_wh

    def report(self, state: Optional[dict] = None) -> BatteryReport:
        state = state if state is not None else self.load()
        cap = self.capacity_wh(state)
        runs = len(state["runs"])
        if state["full_at"] is None:
            return BatteryReport(None, None, cap, runs, state["last_w"], None, "no full mark")
        used = state["wh_used"]
        note = ""
        if state["wh_estimated"] > 0.2 * max(used, 1e-9):
            note = "part of it estimated: nothing was counting for a while"
        if not cap:
            return BatteryReport(None, used, None, runs, state["last_w"], None,
                                 note or "no capacity learned yet")
        left_wh = max(0.0, cap - used)
        pct = 100.0 * left_wh / cap
        minutes = left_wh / state["avg_w"] * 60 if state["avg_w"] else None
        return BatteryReport(pct, used, cap, runs, state["last_w"], minutes, note)
