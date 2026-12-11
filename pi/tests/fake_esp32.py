"""A pretend ESP32 for testing the Pi code on a laptop, with no hardware.

It looks like a pyserial port (write / readline / close) and answers the
same way the real firmware does.
"""
import math
import queue
import threading
import time

PIR_OFF_S = 600   # like the firmware: the PIR lock turns itself back on after 10 minutes


class FakeEsp32:
    def __init__(self, send_ready=True, answer=True, distance_cm=50, lock_reason=""):
        self.answer = answer            # set False to simulate a dead / unplugged ESP32
        self.distance_cm = distance_cm
        self.lock_reason = lock_reason  # "" = unlocked, or "warmup" / "person"
        self.light_level = 0            # strip
        self.arm_light_level = 0
        self.pir_lock_on = True
        self.pir = 0
        self._pir_on_at = None          # monotonic time the PIR lock turns itself back on
        self._last_state = time.monotonic()
        self.arm = [90, 90, 90, 90, 90]  # joint angles; moves finish instantly here
        self.received = []              # every line the Pi sent, in order
        self.closed = False
        self._out = queue.Queue()
        self._lock = threading.Lock()
        if send_ready:
            self._reply("READY robot_body fake")
        self._send_state()

    # --- pyserial-like interface used by SerialLink ---

    def write(self, data: bytes) -> int:
        line = data.decode("ascii").strip()
        with self._lock:
            self.received.append(line)
        if not self.answer:
            return len(data)
        words = line.split(" ")
        cmd = words[0]
        if cmd == "PING":
            self._reply("PONG")
        elif cmd in ("MOVE", "ARM", "SERVO") and self.lock_reason:
            self._reply(f"ERR locked {self.lock_reason}")
        elif cmd in ("LIGHT", "ARMLIGHT"):
            level = int(words[1])
            attr = "light_level" if cmd == "LIGHT" else "arm_light_level"
            if level > 0 and self.lock_reason:
                setattr(self, attr, 0)
                self._reply(f"ERR locked {self.lock_reason}")
            else:
                setattr(self, attr, level)
                self._reply(f"ACK {cmd}")
        elif cmd == "ARM":
            self.arm = [int(a) for a in words[1:6]]
            self._reply("ACK ARM")
            self._reply("ARMDONE " + " ".join(str(a) for a in self.arm))
        elif cmd == "SERVO":
            self.arm[int(words[1])] = int(words[2])
            self._reply("ACK SERVO")
            self._reply("ARMDONE " + " ".join(str(a) for a in self.arm))
        elif cmd == "PIRLOCK":
            self.pir_lock_on = words[1] == "1"
            self._pir_on_at = None if self.pir_lock_on else time.monotonic() + PIR_OFF_S
            if not self.pir_lock_on:
                self.lock_reason = ""
            self._reply("ACK PIRLOCK")
            self._send_state(self.pir)
        elif cmd in ("MOVE", "STOP", "ARMSTOP", "ARMLIMP"):
            self._reply(f"ACK {cmd}")
        else:
            self._reply(f"ERR unknown_cmd {cmd}")
        return len(data)

    def readline(self) -> bytes:
        try:
            return self._out.get(timeout=0.05)
        except queue.Empty:
            if not self.answer or self.closed:
                return b""
            # Like the real ESP32: PIR / LOCK / PIRLOCK once a second, distance in between.
            now = time.monotonic()
            if self._pir_on_at is not None and now >= self._pir_on_at:
                self.pir_lock_on, self._pir_on_at = True, None   # 10 minutes are up
            if now - self._last_state >= 1.0:
                self._send_state(self.pir)
            return f"DIST {self.distance_cm}\n".encode("ascii")

    def close(self) -> None:
        self.closed = True

    # --- helpers ---

    def see_person(self):
        """Simulate the PIR firing: lock, lights off, report it.
        With the PIR lock switched off (testing), the motion is only reported."""
        self.pir = 1
        if self.pir_lock_on:
            self.lock_reason = "person"
            self.light_level = 0
            self.arm_light_level = 0
        self._send_state(pir=1)

    def clear(self):
        """Simulate 30 s without motion: unlocked."""
        self.pir = 0
        self.lock_reason = ""
        self._send_state(pir=0)

    def _send_state(self, pir=0):
        self._last_state = time.monotonic()
        self._reply(f"PIR {pir}")
        self._reply(f"LOCK 1 {self.lock_reason}" if self.lock_reason else "LOCK 0")
        if self.pir_lock_on:
            self._reply("PIRLOCK 1")
        else:
            left = PIR_OFF_S if self._pir_on_at is None else self._pir_on_at - time.monotonic()
            self._reply(f"PIRLOCK 0 {max(0, math.ceil(left))}")

    def _reply(self, line: str) -> None:
        self._out.put((line + "\n").encode("ascii"))

    def sent(self, prefix: str):
        with self._lock:
            return [l for l in self.received if l.startswith(prefix)]
