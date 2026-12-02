"""Build and read the text lines exchanged with the ESP32.

This file has no hardware code, so it can be tested on any laptop.
The full protocol is described in docs/protocol.md.
"""
import math
from dataclasses import dataclass
from typing import Optional, Tuple

MAX_LINE_LEN = 64


# ---------------------------------------------------------------------------
# Pi -> ESP32
# ---------------------------------------------------------------------------

def _unit(value: float, name: str) -> str:
    """Format a speed between -1 and 1 as text like '0.30'."""
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{name} must be a real number, got {value}")
    value = max(-1.0, min(1.0, value))  # clamp to the allowed range
    return f"{round(value, 2) + 0.0:.2f}"  # "+ 0.0" turns -0.0 into 0.0


def encode_move(vx: float, vy: float, wz: float) -> bytes:
    """vx forward, vy left, wz counter-clockwise; each -1.0..1.0."""
    return f"MOVE {_unit(vx, 'vx')} {_unit(vy, 'vy')} {_unit(wz, 'wz')}\n".encode("ascii")


def encode_stop() -> bytes:
    return b"STOP\n"


def encode_ping() -> bytes:
    return b"PING\n"


ARM_JOINTS = ("base", "shoulder", "upper", "wrist", "claw")  # joint 0..4, same order as the ESP32


def _level(level: int) -> int:
    level = int(level)
    if not 0 <= level <= 255:
        raise ValueError(f"light level must be 0..255, got {level}")
    return level


def _angle(angle: float) -> str:
    angle = float(angle)
    if not math.isfinite(angle) or not 0 <= angle <= 180:
        raise ValueError(f"angle must be 0..180, got {angle}")
    return f"{round(angle)}"


def _ms(ms: int) -> str:
    ms = int(ms)
    if not 0 <= ms <= 20000:
        raise ValueError(f"move time must be 0..20000 ms, got {ms}")
    return f" {ms}" if ms else ""


def encode_light(level: int) -> bytes:
    """Light strip (under the robot) brightness 0..255. 0 = off."""
    return f"LIGHT {_level(level)}\n".encode("ascii")


def encode_arm_light(level: int) -> bytes:
    """Arm light (the "sanitize" LED) brightness 0..255. 0 = off."""
    return f"ARMLIGHT {_level(level)}\n".encode("ascii")


def encode_arm(angles, ms: int = 0) -> bytes:
    """Smoothly move all 5 joints (base, shoulder, upper, wrist, claw) to these angles.

    ms = how long the move should take; 0 = as fast as the ESP32's speed cap allows.
    """
    angles = list(angles)
    if len(angles) != len(ARM_JOINTS):
        raise ValueError(f"need {len(ARM_JOINTS)} angles, got {len(angles)}")
    return ("ARM " + " ".join(_angle(a) for a in angles) + _ms(ms) + "\n").encode("ascii")


def encode_servo(joint: int, angle: float, ms: int = 0) -> bytes:
    """Smoothly move one joint (0 base .. 4 claw)."""
    joint = int(joint)
    if not 0 <= joint < len(ARM_JOINTS):
        raise ValueError(f"joint must be 0..{len(ARM_JOINTS) - 1}, got {joint}")
    return f"SERVO {joint} {_angle(angle)}{_ms(ms)}\n".encode("ascii")


def encode_pir_lock(enabled: bool) -> bytes:
    """FOR TESTING: False = the PIR stops locking (the ESP32 turns it back on after 10 min)."""
    return b"PIRLOCK 1\n" if enabled else b"PIRLOCK 0\n"


def encode_arm_stop() -> bytes:
    """Freeze the arm where it is (it keeps holding)."""
    return b"ARMSTOP\n"


def encode_arm_limp() -> bytes:
    """Stop powering the servos: the arm goes limp and may sag."""
    return b"ARMLIMP\n"


# ---------------------------------------------------------------------------
# ESP32 -> Pi
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Message:
    """One parsed line from the ESP32.

    kind is one of: READY, PONG, ACK, ERR, DIST, WDT, PIR, LOCK, PIRLOCK, ARMDONE, UNKNOWN
    ARMDONE puts the 5 joint angles in `angles`.
    """
    kind: str
    value: Optional[int] = None  # DIST: cm (-1 = no echo), PIR: -1/0/1, LOCK: 0/1
    text: str = ""               # READY: version, ACK: command, ERR: code + detail,
                                 # LOCK: reason ("warmup"/"person"), UNKNOWN: whole line
    angles: Optional[Tuple[int, ...]] = None  # ARMDONE: base, shoulder, upper, wrist, claw


def parse_line(line: str) -> Message:
    line = line.strip()
    head, _, rest = line.partition(" ")

    if head in ("PONG", "WDT") and not rest:
        return Message(head)
    if head in ("READY", "ACK", "ERR"):
        return Message(head, text=rest)
    if head == "DIST":
        try:
            return Message("DIST", value=int(rest))
        except ValueError:
            pass
    if head == "PIR" and rest in ("-1", "0", "1"):
        return Message("PIR", value=int(rest))
    if head == "LOCK":
        flag, _, reason = rest.partition(" ")
        if flag == "0" and not reason:
            return Message("LOCK", value=0)
        if flag == "1" and reason:
            return Message("LOCK", value=1, text=reason)
    if head == "PIRLOCK":
        parts = rest.split()
        if parts == ["1"]:
            return Message("PIRLOCK", value=1)
        if len(parts) == 2 and parts[0] == "0" and parts[1].isdigit():
            return Message("PIRLOCK", value=0, text=parts[1])  # text = seconds until it's back on
    if head == "ARMDONE":
        parts = rest.split()
        if len(parts) == len(ARM_JOINTS) and all(p.lstrip("-").isdigit() for p in parts):
            return Message("ARMDONE", angles=tuple(int(p) for p in parts))
    return Message("UNKNOWN", text=line)
