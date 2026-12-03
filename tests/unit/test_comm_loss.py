import struct
import threading
import time

import can
import pytest

import comm_loss_test as comm
import rmd_can
from rmd_session import Limits


class ProtectedMotor:
    """Virtual motor in speed mode with the 0xB3 communication-loss protection.

    With a protection time the motor stops (and locks the brake) when no frame arrives for that long;
    the next speed command restarts it. Without one it keeps its last speed.
    """

    def __init__(self, channel: str, timeout_s: float | None = None) -> None:
        self.bus = can.Bus(interface="virtual", channel=channel)
        self.timeout_s = timeout_s
        self.speed_dps = 0.0
        self.angle_deg = 0.0
        self.brake_released = True
        self.protected = False
        self._last_move = time.perf_counter()
        self._last_frame = self._last_move
        self._last_command = -1.0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run)
        self._thread.start()

    def _advance(self, now: float) -> None:
        end = now
        if self.timeout_s is not None and self.speed_dps:
            end = min(now, self._last_frame + self.timeout_s)
            if now > self._last_frame + self.timeout_s:
                self.angle_deg += self.speed_dps * max(0.0, end - self._last_move)
                self.speed_dps, self.brake_released, self._last_move = 0.0, False, now
                return
        self.angle_deg += self.speed_dps * (end - self._last_move)
        self._last_move = now

    def _run(self) -> None:
        while not self._stop.is_set():
            msg = self.bus.recv(0.02)
            if msg is None or msg.arbitration_id != 0x141:
                continue
            if msg.timestamp - self._last_command < 0.002:
                continue
            self._last_command = msg.timestamp
            now = time.perf_counter()
            if self.timeout_s is not None and now > self._last_frame + self.timeout_s:
                self.protected = True  # quiet for longer than the protection time
            self._advance(now)
            self._last_frame = now
            data = bytes(msg.data)
            if data[0] == rmd_can.CMD_SPEED:
                self.speed_dps = struct.unpack_from("<i", data, 4)[0] / 100
                self.brake_released = True
                self.protected = False
                reply = bytes([rmd_can.CMD_SPEED, 25]) + struct.pack("<hhh", 0, round(self.speed_dps), round(self.angle_deg))
            elif data[0] == rmd_can.CMD_READ_STATUS2:
                reply = bytes([rmd_can.CMD_READ_STATUS2, 25]) + struct.pack("<hhh", 0, round(self.speed_dps), round(self.angle_deg))
                self.protected = False  # continuous communication again
            elif data[0] == rmd_can.CMD_READ_ANGLE:
                angle = 0.0 if self.protected else self.angle_deg  # like the real motor: zeroed while protected
                reply = bytes([rmd_can.CMD_READ_ANGLE, 0, 0, 0]) + struct.pack("<i", round(angle * 100))
            elif data[0] == rmd_can.CMD_READ_STATUS1:
                voltage = 0 if self.protected else 204
                reply = bytes([rmd_can.CMD_READ_STATUS1, 25, 0, int(self.brake_released)]) + struct.pack("<HH", voltage, 0)
            elif data[0] == rmd_can.CMD_COMM_TIMEOUT:
                ms = struct.unpack_from("<I", data, 4)[0]
                self.timeout_s = ms / 1000 if ms else None
                reply = bytes([rmd_can.CMD_COMM_TIMEOUT]) + bytes(7)
            elif data[0] == rmd_can.CMD_SHUTDOWN:
                self.speed_dps = 0.0
                reply = data
            else:
                continue
            self.bus.send(can.Message(arbitration_id=0x241, data=reply, is_extended_id=False))

    def close(self) -> None:
        self._stop.set()
        self._thread.join()
        self.bus.shutdown()


def _gap_test(channel: str, timeout_s: float | None) -> comm.GapResult:
    host = can.Bus(interface="virtual", channel=channel)
    motor = ProtectedMotor(channel, timeout_s)
    try:
        return comm.run_gap_test(host, 1, 100.0, 0.5, Limits(max_speed_dps=400.0), [], run_s=0.4, resume_s=0.3)
    finally:
        motor.close()
        host.shutdown()


def test_motor_without_protection_is_reported_as_running_on() -> None:
    result = _gap_test("gap_off", None)
    assert result.answered and result.resumed
    assert comm.run_on_s(result) == pytest.approx(result.elapsed_s, rel=0.1)
    assert "NO PROTECTION" in comm.interpret(result)


def test_protection_time_is_recovered_from_the_shaft_displacement() -> None:
    result = _gap_test("gap_on", 0.15)
    assert comm.run_on_s(result) == pytest.approx(0.15, abs=0.05)
    assert result.brake_released_after is False
    assert result.resumed  # the next speed commands restart the motor
    assert "PROTECTION FIRED" in comm.interpret(result)


def test_set_writes_the_time_and_validates_it() -> None:
    host = can.Bus(interface="virtual", channel="gap_set")
    motor = ProtectedMotor("gap_set")
    try:
        assert comm.set_comm_timeout(host, 1, 150) == bytes([rmd_can.CMD_COMM_TIMEOUT]) + bytes(7)
        assert motor.timeout_s == pytest.approx(0.15)
        with pytest.raises(ValueError):
            comm.set_comm_timeout(host, 1, 5)
        assert motor.timeout_s == pytest.approx(0.15)  # nothing was sent for the invalid value
    finally:
        motor.close()
        host.shutdown()


def test_displacement_is_taken_modulo_one_turn_in_the_commanded_direction() -> None:
    # Hardware: angle 222.59 before the gap and -120.37 after it; the shaft really moved +17 deg
    assert comm.forward_displacement_deg(-120.37 - 222.59, 90.0) == pytest.approx(17.04, abs=0.01)
    assert comm.forward_displacement_deg(272.0, 90.0) == pytest.approx(272.0)
    assert comm.forward_displacement_deg(-17.0, -90.0) == pytest.approx(-17.0)
    assert comm.forward_displacement_deg(343.0, -90.0) == pytest.approx(-17.0)


def test_test_refuses_unsafe_speed_and_gap() -> None:
    with pytest.raises(ValueError):
        comm.run_gap_test(None, 1, 1000.0, 1.0, Limits(), [])
    with pytest.raises(ValueError):
        comm.run_gap_test(None, 1, 90.0, 60.0, Limits(), [])
    with pytest.raises(ValueError):
        comm.run_gap_test(None, 1, 200.0, 5.0, Limits(), [])  # 1000+ deg of travel cannot be resolved
