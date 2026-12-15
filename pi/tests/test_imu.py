"""Tests for the BNO055 IMU code, with a pretend I2C bus. No Pi needed."""
import struct

import pytest

from robot.imu import BNO055, IMUError, MODE_IMU, REG_MODE, wrap


class FakeBus:
    """Pretends to be a BNO055 on I2C."""

    def __init__(self, chip_id=0xA0, heading=0.0, answers=True):
        self.chip_id = chip_id
        self.heading = heading      # chip's heading, clockwise, degrees
        self.answers = answers
        self.writes = []

    def open(self, address):
        self.address = address

    def write(self, reg, value):
        self.writes.append((reg, value))

    def read(self, reg, n):
        if not self.answers:
            raise OSError(121, "Remote I/O error")
        if reg == 0x00:
            return bytes([self.chip_id])
        if reg == 0x1A:
            return struct.pack("<hhh", round(self.heading * 16), 5 * 16, -2 * 16)
        if reg == 0x35:
            return bytes([0b00110000])   # gyro 3, others 0
        if reg == 0x3D:                  # mode: the last one written (config mode at power-on)
            modes = [v for r, v in self.writes if r == 0x3D]
            return bytes([modes[-1] if modes else 0x00])
        raise AssertionError(f"unexpected register 0x{reg:02X}")

    def close(self):
        pass


def started(bus):
    imu = BNO055(bus=bus)
    imu.start()
    return imu


def test_wrap():
    assert wrap(0) == 0
    assert wrap(190) == -170
    assert wrap(-190) == 170
    assert wrap(360) == 0
    assert wrap(450) == 90


def test_start_switches_to_imu_mode():
    bus = FakeBus()
    started(bus)
    assert bus.writes[-1] == (REG_MODE, MODE_IMU)


def test_start_refuses_wrong_chip():
    with pytest.raises(IMUError, match="not a BNO055"):
        started(FakeBus(chip_id=0x12))


def test_start_says_check_wires_when_nothing_answers():
    with pytest.raises(IMUError, match="check the 4 wires"):
        started(FakeBus(answers=False))


def test_euler_in_degrees():
    imu = started(FakeBus(heading=12.5))
    assert imu.read_euler() == (12.5, 5.0, -2.0)


def test_turning_left_is_positive():
    bus = FakeBus(heading=0.0)
    imu = started(bus)
    start = imu.yaw()
    bus.heading = 270.0             # chip heading grows clockwise: 270 cw = 90 left
    assert imu.turned_since(start) == pytest.approx(90.0)
    bus.heading = 30.0              # 30 to the right
    assert imu.turned_since(start) == pytest.approx(-30.0)


def test_turn_across_zero():
    bus = FakeBus(heading=350.0)
    imu = started(bus)
    start = imu.yaw()
    bus.heading = 20.0              # 30 degrees to the right, across 0/360
    assert imu.turned_since(start) == pytest.approx(-30.0)


def test_calibration():
    assert started(FakeBus()).calibration() == (0, 3, 0)


def test_from_config():
    imu = BNO055.from_config({"imu": {"bus": 1, "address": 0x28}})
    assert imu.address == 0x28 and imu.bus_number == 1
    assert BNO055.from_config({}).address == 0x28


class FlakyBus(FakeBus):
    """Drops the next `drops` heading reads with "Remote I/O error", then answers."""

    def __init__(self, drops, **kw):
        super().__init__(**kw)
        self.drops = drops

    def read(self, reg, n):
        if reg == 0x1A and self.drops > 0:
            self.drops -= 1
            raise OSError(121, "Remote I/O error")
        return super().read(reg, n)


def test_one_dropped_reading_is_retried(monkeypatch):
    monkeypatch.setattr("robot.imu.time.sleep", lambda s: None)
    imu = started(FlakyBus(drops=2, heading=30.0))
    assert imu.read_euler() == (30.0, 5.0, -2.0)


def test_imu_gone_for_good_still_stops(monkeypatch):
    monkeypatch.setattr("robot.imu.time.sleep", lambda s: None)
    imu = started(FlakyBus(drops=100))
    with pytest.raises(IMUError, match="check the 4 wires"):
        imu.read_euler()


def test_a_chip_that_restarted_is_switched_back_and_says_so(monkeypatch):
    """Floor test 2026-12-11: after a dropout the chip restarted in config mode and read a
    heading of 0 forever; every turn then 'turned 0'. Now it's noticed and fixed."""
    monkeypatch.setattr("robot.imu.time.sleep", lambda s: None)
    bus = FlakyBus(drops=1, heading=0.0)
    imu = started(bus)
    bus.writes.append((0x3D, 0x00))     # the chip restarted: back in config mode
    with pytest.raises(IMUError, match="restarted"):
        imu.read_euler()
    assert bus.writes[-1] == (0x3D, MODE_IMU)
    assert imu.resets == 1
    assert imu.read_euler()[0] == 0.0   # and the next reading is fine


def test_a_normal_dropout_does_not_count_as_a_restart(monkeypatch):
    monkeypatch.setattr("robot.imu.time.sleep", lambda s: None)
    imu = started(FlakyBus(drops=1, heading=30.0))
    assert imu.read_euler()[0] == 30.0
    assert imu.resets == 0
