"""Dexter BNO055 IMU on the Pi's own I2C (pins 1 3.3V, 3 SDA, 5 SCL, 6 GND).

We only use it to measure turns: "how far have I turned since I started?".
It runs in the BNO055's IMU mode (gyro + accelerometer, no compass), because
indoors the motors and metal throw a compass off. In this mode the heading
starts at 0 wherever the robot points when the IMU is switched on.

Angles here are like the explorer's: counter-clockwise (turning left) is positive.

    imu = BNO055.from_config(config)
    imu.start()
    start = imu.yaw()
    ...turn...
    print(imu.turned_since(start))   # e.g. +90.0 after a quarter turn left
"""
import os
import struct
import time
from typing import Optional, Tuple

CHIP_ID = 0xA0          # what a BNO055 answers in register 0x00

REG_CHIP_ID = 0x00
REG_EULER = 0x1A        # heading, roll, pitch: 3 x int16, 1/16 degree each
REG_CALIB = 0x35
REG_MODE = 0x3D

MODE_CONFIG = 0x00
MODE_IMU = 0x08         # gyro + accelerometer fusion, no compass

I2C_SLAVE = 0x0703      # Linux ioctl: "talk to this address"


READ_TRIES = 6          # one reading, then 5 more tries...
READ_RETRY_S = 0.1      # ...0.1 s apart: about half a second before "IMU stopped answering"


class IMUError(Exception):
    pass


def wrap(deg: float) -> float:
    """Any angle -> -180 .. +180."""
    return (deg + 180.0) % 360.0 - 180.0


class LinuxI2C:
    """Tiny I2C bus on /dev/i2c-N. No extra packages needed."""

    def __init__(self, bus: int = 1):
        import fcntl  # Linux only: imported here so the laptop can still load this file
        self._fcntl = fcntl
        self.path = f"/dev/i2c-{bus}"
        self.fd = None
        self.address = None

    def open(self, address: int) -> None:
        try:
            self.fd = os.open(self.path, os.O_RDWR)
            self._fcntl.ioctl(self.fd, I2C_SLAVE, address)
        except OSError as e:
            raise IMUError(f"can't open {self.path}: {e.strerror}") from e
        self.address = address

    def write(self, reg: int, value: int) -> None:
        os.write(self.fd, bytes([reg, value]))

    def read(self, reg: int, n: int) -> bytes:
        os.write(self.fd, bytes([reg]))
        return os.read(self.fd, n)

    def close(self) -> None:
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None


class BNO055:
    def __init__(self, bus=None, address: int = 0x28, bus_number: int = 1):
        self.bus = bus  # anything with open(address), read(reg, n), write(reg, value), close()
        self.address = address
        self.bus_number = bus_number
        self.resets = 0                # times the chip restarted on its own and was switched back
        self._maybe_reset = False      # a reading failed: check the mode at the next good one

    @classmethod
    def from_config(cls, config: dict, **kwargs) -> "BNO055":
        c = config.get("imu", {})
        return cls(address=int(c.get("address", 0x28)), bus_number=int(c.get("bus", 1)), **kwargs)

    def start(self) -> None:
        """Check it's really a BNO055, then switch to IMU mode. Raises IMUError if not."""
        if self.bus is None:
            self.bus = LinuxI2C(self.bus_number)
        self.bus.open(self.address)
        try:
            chip = self.bus.read(REG_CHIP_ID, 1)[0]
        except OSError as e:
            raise IMUError(f"no IMU answers at 0x{self.address:02X} ({e.strerror}): "
                           "check the 4 wires") from e
        if chip != CHIP_ID:
            raise IMUError(f"0x{self.address:02X} answered with chip ID 0x{chip:02X}, "
                           f"not a BNO055 (0x{CHIP_ID:02X})")
        self.bus.write(REG_MODE, MODE_CONFIG)
        time.sleep(0.03)                      # datasheet: 19 ms to enter config mode
        self.bus.write(REG_MODE, MODE_IMU)
        time.sleep(0.02)                      # datasheet: 7 ms to leave it

    def read_euler(self) -> Tuple[float, float, float]:
        """(heading, roll, pitch) in degrees, as the chip gives them.
        The chip's heading grows clockwise (turning right)."""
        # A loose wire can drop one reading ("Remote I/O error") and answer again 0.3 s later
        # (floor test 2026-12-11 ended a mission that way). So try again for about half a
        # second before giving up: a real disconnect still stops the robot.
        last_error = None
        for attempt in range(READ_TRIES):
            try:
                h, r, p = struct.unpack("<hhh", self.bus.read(REG_EULER, 6))
            except OSError as e:
                last_error = e
                self._maybe_reset = True
                if attempt < READ_TRIES - 1:
                    time.sleep(READ_RETRY_S)
                continue
            # Floor test 2026-12-11: after a dropout the chip had restarted in config mode and
            # then read a heading of exactly 0 forever, so every turn "turned 0" (wheels stuck?).
            # After any dropout, or a reading of exactly 0/0/0 (what config mode gives), check.
            if self._maybe_reset or (h == 0 and r == 0 and p == 0):
                self._maybe_reset = False
                self._fix_mode()
            return h / 16.0, r / 16.0, p / 16.0
        raise IMUError(f"IMU stopped answering ({last_error.strerror}): "
                       "check the 4 wires") from last_error

    def _fix_mode(self) -> None:
        """If the chip has restarted (it starts in config mode: no heading), switch it back to
        IMU mode and raise IMUError: its heading starts again from 0, so a turn in progress
        can't trust it. The next reading after this is good again."""
        try:
            mode = self.bus.read(REG_MODE, 1)[0]
        except OSError:
            self._maybe_reset = True          # look again at the next reading
            return
        if mode == MODE_IMU:
            return
        self.resets += 1
        try:
            self.bus.write(REG_MODE, MODE_CONFIG)
            time.sleep(0.03)
            self.bus.write(REG_MODE, MODE_IMU)
            time.sleep(0.02)
        except OSError as e:
            raise IMUError(f"IMU restarted and didn't take IMU mode again ({e.strerror})") from e
        raise IMUError("IMU had restarted (loose wire?): switched it back on, heading starts again from 0")

    def yaw(self) -> float:
        """Which way the robot points, in degrees, counter-clockwise positive, -180 .. +180."""
        heading, _, _ = self.read_euler()
        return wrap(-heading)

    def turned_since(self, start_yaw: float) -> float:
        """How far it has turned since start_yaw: + = left, - = right (-180 .. +180)."""
        return wrap(self.yaw() - start_yaw)

    def calibration(self) -> Tuple[int, int, int]:
        """(system, gyro, accelerometer), each 0 (not yet) .. 3 (fully calibrated)."""
        c = self.bus.read(REG_CALIB, 1)[0]
        return (c >> 6) & 3, (c >> 4) & 3, (c >> 2) & 3

    def close(self) -> None:
        if self.bus is not None:
            self.bus.close()


def find_imu(config: dict) -> Optional[BNO055]:
    """Start the IMU if it's there; None if not (then the explorer times its turns)."""
    imu = BNO055.from_config(config)
    try:
        imu.start()
        return imu
    except (IMUError, ImportError):
        imu.close()
        return None
