"""Mission log and event list, kept on the robot for the panel (spec section 4.3).

    logs/events.jsonl    {"t": ..., "robot": "robot1", "kind": "lock", "detail": "person"}
    logs/missions.jsonl  one line per finished mission

Each file rolls over at about 1 MB: events.jsonl -> events.jsonl.1 -> ... (3 old ones kept).
folder=None keeps everything in memory only (tests, or no SD card space).
"""
import json
import logging
import threading
import time
from collections import deque
from pathlib import Path
from typing import Callable, List, Optional

log = logging.getLogger(__name__)

EVENT_KINDS = {
    "boot", "mission_start", "phase", "phase_skipped", "mission_end", "person_seen",
    "lock", "unlock", "pir_off", "pir_on", "item_found", "power_level",
    "link_lost", "link_back", "detect", "stop", "error",
    # missions on the real robot (robot/service/real_mission.py)
    "item_approached", "item_sanitized", "item_given_up", "mission_paused", "mission_resumed",
    "mission_stop", "mission_error",
}


def _tail_lines(path: Path, max_lines: int) -> List[str]:
    try:
        with open(path, encoding="utf-8") as f:
            return list(deque(f, maxlen=max_lines))
    except OSError:
        return []


class JsonlFile:
    def __init__(self, path: Optional[Path], max_bytes: int = 1_000_000, keep: int = 3):
        self.path = path
        self.max_bytes = max_bytes
        self.keep = keep

    def append(self, record: dict) -> None:
        if self.path is None:
            return
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            if self.path.exists() and self.path.stat().st_size >= self.max_bytes:
                self._roll()
            with open(self.path, "a", encoding="utf-8") as f:
                f.write(json.dumps(record, separators=(",", ":")) + "\n")
        except OSError as e:   # a full SD card must never stop the robot
            log.warning("Can't write %s: %s", self.path, e)

    def _roll(self) -> None:
        oldest = self.path.with_name(f"{self.path.name}.{self.keep}")
        if oldest.exists():
            oldest.unlink()
        for i in range(self.keep - 1, 0, -1):
            older = self.path.with_name(f"{self.path.name}.{i}")
            if older.exists():
                older.rename(self.path.with_name(f"{self.path.name}.{i + 1}"))
        self.path.rename(self.path.with_name(f"{self.path.name}.1"))

    def read_last(self, n: int) -> List[dict]:
        if self.path is None:
            return []
        out = []
        for line in _tail_lines(self.path, n):
            try:
                out.append(json.loads(line))
            except ValueError:
                continue   # half-written line after a power cut
        return out


class History:
    def __init__(self, robot: str, folder: Optional[Path] = None,
                 max_bytes: int = 1_000_000, keep: int = 3,
                 clock: Callable[[], float] = time.time,
                 on_event: Optional[Callable[[dict], None]] = None):
        self.robot = robot
        self._clock = clock
        self.on_event = on_event      # e.g. send it on the live feed
        self._events_file = JsonlFile(folder / "events.jsonl" if folder else None, max_bytes, keep)
        self._missions_file = JsonlFile(folder / "missions.jsonl" if folder else None, max_bytes, keep)
        self._lock = threading.Lock()
        self._events = deque(self._events_file.read_last(500), maxlen=500)
        self._missions = deque(self._missions_file.read_last(100), maxlen=100)

    def event(self, kind: str, detail: str = "") -> dict:
        if kind not in EVENT_KINDS:
            raise ValueError(f"unknown event kind {kind!r}")
        record = {"t": round(self._clock(), 3), "robot": self.robot, "kind": kind, "detail": detail}
        with self._lock:
            self._events.append(record)
            self._events_file.append(record)
        if self.on_event:
            self.on_event(record)
        return record

    def events(self, since: Optional[float] = None, limit: int = 200) -> List[dict]:
        """Newest last."""
        with self._lock:
            items = [e for e in self._events if since is None or e["t"] > since]
        return items[-limit:]

    def add_mission(self, record: dict) -> None:
        with self._lock:
            self._missions.append(record)
            self._missions_file.append(record)

    def missions(self, limit: int = 20) -> List[dict]:
        """Newest first."""
        with self._lock:
            items = list(self._missions)
        return list(reversed(items))[:limit]
