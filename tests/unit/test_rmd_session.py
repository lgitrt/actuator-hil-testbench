import struct
import threading

import can
import pytest

import rmd_can
import rmd_session as session


def _status1(released: int) -> bytes:
    return bytes([rmd_can.CMD_READ_STATUS1, 25, 0, released]) + struct.pack("<HH", 200, 0)


def test_brake_release_is_polled_until_the_flag_changes() -> None:
    stop = threading.Event()
    host = can.Bus(interface="virtual", channel="session_brake")
    motor = can.Bus(interface="virtual", channel="session_brake")
    status_requests = []

    def emulate() -> None:
        while not stop.is_set():
            msg = motor.recv(0.02)
            if msg is not None and msg.arbitration_id == 0x141 and msg.data[0] == rmd_can.CMD_READ_STATUS1:
                status_requests.append(1)
                reply = _status1(1 if len(status_requests) > 3 else 0)
                motor.send(can.Message(arbitration_id=0x241, data=reply, is_extended_id=False))

    thread = threading.Thread(target=emulate)
    thread.start()
    try:
        session.wait_for_brake_release(host, 1, session.Limits(), timeout_s=2.0)
        assert len(status_requests) == 4
    finally:
        stop.set()
        thread.join()
        host.shutdown()
        motor.shutdown()


def test_brake_release_times_out_when_the_flag_never_changes() -> None:
    stop = threading.Event()
    host = can.Bus(interface="virtual", channel="session_brake_locked")
    motor = can.Bus(interface="virtual", channel="session_brake_locked")

    def emulate() -> None:
        while not stop.is_set():
            msg = motor.recv(0.02)
            if msg is not None and msg.arbitration_id == 0x141 and msg.data[0] == rmd_can.CMD_READ_STATUS1:
                motor.send(can.Message(arbitration_id=0x241, data=_status1(0), is_extended_id=False))

    thread = threading.Thread(target=emulate)
    thread.start()
    try:
        with pytest.raises(session.TestAbort):
            session.wait_for_brake_release(host, 1, session.Limits(), timeout_s=0.3)
    finally:
        stop.set()
        thread.join()
        host.shutdown()
        motor.shutdown()


def test_brake_release_is_resent_when_the_first_command_is_dropped() -> None:
    stop = threading.Event()
    host = can.Bus(interface="virtual", channel="session_brake_retry")
    motor = can.Bus(interface="virtual", channel="session_brake_retry")
    state = {"released": 0, "release_commands": 0}

    def emulate() -> None:
        while not stop.is_set():
            msg = motor.recv(0.02)
            if msg is None or msg.arbitration_id != 0x141:
                continue
            command = msg.data[0]
            if command == rmd_can.CMD_BRAKE_RELEASE:
                state["release_commands"] += 1
                if state["release_commands"] == 1:
                    continue  # dropped, like a command that arrives too soon after another
                state["released"] = 1
                reply = bytes(msg.data)
            elif command == rmd_can.CMD_READ_STATUS1:
                reply = _status1(state["released"])
            else:
                continue
            motor.send(can.Message(arbitration_id=0x241, data=reply, is_extended_id=False))

    thread = threading.Thread(target=emulate)
    thread.start()
    try:
        session.release_brake(host, 1, session.Limits(), timeout_s=1.0)
        assert state["release_commands"] == 2
    finally:
        stop.set()
        thread.join()
        host.shutdown()
        motor.shutdown()


class EchoMotor:
    """Answers setpoint commands with a status 2 reply (speed fixed) and acknowledges shutdown."""

    def __init__(self, channel: str, speed_dps: int = 0, answer: bool = True) -> None:
        self.bus = can.Bus(interface="virtual", channel=channel)
        self.speed_dps, self.answer = speed_dps, answer
        self.received: list[bytes] = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            msg = self.bus.recv(0.02)
            if msg is None or msg.arbitration_id != 0x141:
                continue
            data = bytes(msg.data)
            self.received.append(data)
            if data[0] in (rmd_can.CMD_TORQUE, rmd_can.CMD_SPEED, rmd_can.CMD_POSITION) and self.answer:
                reply = bytes([data[0], 25]) + struct.pack("<hhh", 0, self.speed_dps, 0)
            elif data[0] == rmd_can.CMD_READ_ANGLE:
                reply = bytes([rmd_can.CMD_READ_ANGLE, 0, 0, 0]) + struct.pack("<i", 0)
            elif data[0] == rmd_can.CMD_SHUTDOWN:
                reply = data
            else:
                continue
            self.bus.send(can.Message(arbitration_id=0x241, data=reply, is_extended_id=False))

    def close(self) -> None:
        self._stop.set()
        self._thread.join()
        self.bus.shutdown()


def test_shutdown_is_acknowledged_by_the_motor() -> None:
    host = can.Bus(interface="virtual", channel="session_shutdown")
    motor = EchoMotor("session_shutdown")
    try:
        assert session.shutdown(host, 1) is True
    finally:
        motor.close()
        host.shutdown()


@pytest.mark.parametrize(
    ("mode", "setpoint", "command"),
    [("current", 0.3, rmd_can.CMD_TORQUE), ("speed", 90.0, rmd_can.CMD_SPEED), ("position", 45.0, rmd_can.CMD_POSITION)],
)
def test_stream_sends_the_command_of_its_mode_and_logs_commands_and_replies(mode: str, setpoint: float, command: int) -> None:
    host = can.Bus(interface="virtual", channel=f"session_stream_{mode}")
    motor = EchoMotor(f"session_stream_{mode}")
    rows: list[dict] = []
    try:
        stream = session.Stream(host, 1, session.Limits(), rows)
        stream.mode, stream.max_speed_dps = mode, 200.0
        stream.run_phase("run", 0.1, lambda t: setpoint, 0.01)
    finally:
        motor.close()
        host.shutdown()
    assert {r["kind"] for r in rows} >= {"cmd", "reply", "angle"}
    assert any(frame[0] == command for frame in motor.received)
    if mode == "position":
        assert next(f for f in motor.received if f[0] == command)[2:4] == (200).to_bytes(2, "little")


def test_stream_aborts_on_overspeed_and_on_missing_replies() -> None:
    host = can.Bus(interface="virtual", channel="session_stream_fast")
    motor = EchoMotor("session_stream_fast", speed_dps=1000)
    try:
        stream = session.Stream(host, 1, session.Limits(max_speed_dps=360.0), [])
        with pytest.raises(session.TestAbort):
            stream.run_phase("run", 0.5, lambda t: 0.3, 0.01)
    finally:
        motor.close()
        host.shutdown()

    host = can.Bus(interface="virtual", channel="session_stream_silent")
    motor = EchoMotor("session_stream_silent", answer=False)
    try:
        stream = session.Stream(host, 1, session.Limits(max_reply_gap_s=0.02), [])
        with pytest.raises(session.TestAbort):
            stream.run_phase("run", 0.5, lambda t: 0.3, 0.01)
    finally:
        motor.close()
        host.shutdown()
