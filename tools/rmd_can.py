"""MyActuator RMD-L (MC200 driver) CAN protocol helpers and a read-only bring-up tool.

Protocol reference: data_sheets/rmd_l7015/Motor Motion Protocol V4.2-250208.pdf
CAN 1 Mbit/s, standard 11-bit data frames, DLC 8. Request ID = 0x140 + motor ID,
reply ID = 0x240 + motor ID, motor ID 1..32.

The command line only sends read commands (angle, status 1, status 2, controller parameters),
which do not move the motor. Commands that change the motor state (torque, speed, position,
shutdown, stop, protection time) can be encoded here for the test harness, but the command
line never sends them.
"""

from __future__ import annotations

import argparse
import struct
import sys
import time
from dataclasses import dataclass
from typing import Any

REQUEST_BASE_ID = 0x140
REPLY_BASE_ID = 0x240
MOTOR_ID_RANGE = range(1, 33)

CMD_READ_PID = 0x30
CMD_READ_ACCEL = 0x42
CMD_READ_ANGLE = 0x92
CMD_READ_STATUS1 = 0x9A
CMD_READ_STATUS2 = 0x9C
CMD_BRAKE_RELEASE = 0x77
CMD_BRAKE_LOCK = 0x78
CMD_SHUTDOWN = 0x80
CMD_STOP = 0x81
CMD_TORQUE = 0xA1
CMD_SPEED = 0xA2
CMD_POSITION = 0xA4
CMD_COMM_TIMEOUT = 0xB3

READ_ONLY_COMMANDS = frozenset(
    {CMD_READ_PID, CMD_READ_ACCEL, CMD_READ_ANGLE, CMD_READ_STATUS1, CMD_READ_STATUS2}
)

# Parameter indices of the read commands 0x30 (float gains) and 0x42 (int32 acceleration in deg/s^2).
PID_PARAMETERS = {
    0x01: "current_kp",
    0x02: "current_ki",
    0x04: "speed_kp",
    0x05: "speed_ki",
    0x07: "position_kp",
    0x08: "position_ki",
    0x09: "position_kd",
}
ACCEL_PARAMETERS = {
    0x00: "position_accel_dps2",
    0x01: "position_decel_dps2",
    0x02: "speed_accel_dps2",
    0x03: "speed_decel_dps2",
}

ERROR_FLAGS = {
    0x0002: "motor stall",
    0x0004: "low voltage",
    0x0008: "over voltage",
    0x0010: "over current",
    0x0040: "power overrun",
    0x0080: "calibration parameter writing error",
    0x0100: "speeding",
    0x1000: "motor over temperature",
    0x2000: "encoder calibration error",
}

Frame = tuple[int, bytes]


@dataclass(frozen=True)
class Status1:
    """Reply to 0x9A: temperature, brake state, supply voltage, error flags."""

    temperature_c: int
    brake_released: bool
    voltage_v: float
    error_flags: int

    @property
    def errors(self) -> list[str]:
        return [name for bit, name in ERROR_FLAGS.items() if self.error_flags & bit]


@dataclass(frozen=True)
class Status2:
    """Reply to 0x9C and to the torque command 0xA1 (angle is in whole degrees)."""

    temperature_c: int
    iq_a: float
    speed_dps: int
    angle_deg: int


@dataclass(frozen=True)
class Parameter:
    """Reply to 0x30 (a float PID gain) or 0x42 (an int32 acceleration in deg/s^2)."""

    command: int
    index: int
    value: float


@dataclass(frozen=True)
class Echo:
    """Reply that repeats the command frame (brake, shutdown, stop, protection time)."""

    command: int
    payload: bytes


ECHO_COMMANDS = frozenset(
    {CMD_BRAKE_RELEASE, CMD_BRAKE_LOCK, CMD_SHUTDOWN, CMD_STOP, CMD_COMM_TIMEOUT}
)


def _check_motor_id(motor_id: int) -> None:
    if motor_id not in MOTOR_ID_RANGE:
        raise ValueError(f"motor ID must be 1..32, got {motor_id}")


def _frame(motor_id: int, data: bytes) -> Frame:
    _check_motor_id(motor_id)
    return REQUEST_BASE_ID + motor_id, data.ljust(8, b"\x00")


def read_request(motor_id: int, command: int, index: int = 0) -> Frame:
    """Build a read request. Only commands that do not change the motor state are allowed.

    index selects the parameter for the parameter reads 0x30 and 0x42 and is ignored otherwise.
    """
    if command not in READ_ONLY_COMMANDS:
        raise ValueError(f"0x{command:02X} is not a read-only command")
    if not 0 <= index <= 0xFF:
        raise ValueError("parameter index must fit in one byte")
    return _frame(motor_id, bytes([command, index if command in (CMD_READ_PID, CMD_READ_ACCEL) else 0]))


def torque_command(motor_id: int, iq_a: float) -> Frame:
    """Torque closed-loop command 0xA1: q-axis current in 0.01 A/LSB (int16)."""
    raw = round(iq_a * 100)
    if not -32768 <= raw <= 32767:
        raise ValueError(f"iq {iq_a} A is outside the int16 range at 0.01 A/LSB")
    return _frame(motor_id, bytes([CMD_TORQUE, 0, 0, 0]) + struct.pack("<h", raw))


def speed_command(motor_id: int, speed_dps: float) -> Frame:
    """Speed closed-loop command 0xA2: output shaft speed in 0.01 deg/s per LSB (int32).

    The motor limits its torque current and acceleration with settings stored in the
    driver, which this tool cannot read.
    """
    raw = round(speed_dps * 100)
    if not -(2**31) <= raw < 2**31:
        raise ValueError(f"speed {speed_dps} dps is outside the int32 range at 0.01 dps/LSB")
    return _frame(motor_id, bytes([CMD_SPEED, 0, 0, 0]) + struct.pack("<i", raw))


def position_command(motor_id: int, angle_deg: float, max_speed_dps: float) -> Frame:
    """Absolute position closed-loop command 0xA4: multi-turn angle in 0.01 deg/LSB (int32), speed limit in deg/s (uint16).

    A speed limit of 0 leaves the speed completely to the position controller.
    """
    raw = round(angle_deg * 100)
    if not -(2**31) <= raw < 2**31:
        raise ValueError(f"angle {angle_deg} deg is outside the int32 range at 0.01 deg/LSB")
    if not 0 <= max_speed_dps <= 0xFFFF:
        raise ValueError(f"speed limit {max_speed_dps} deg/s is outside 0..65535")
    return _frame(motor_id, bytes([CMD_POSITION, 0]) + struct.pack("<Hi", round(max_speed_dps), raw))


def shutdown_command(motor_id: int) -> Frame:
    """Motor shutdown 0x80: turns the motor output off."""
    return _frame(motor_id, bytes([CMD_SHUTDOWN]))


def stop_command(motor_id: int) -> Frame:
    """Motor stop 0x81."""
    return _frame(motor_id, bytes([CMD_STOP]))


def brake_release_command(motor_id: int) -> Frame:
    """System brake release 0x77 (the torque command does not release the brake itself)."""
    return _frame(motor_id, bytes([CMD_BRAKE_RELEASE]))


def brake_lock_command(motor_id: int) -> Frame:
    """System brake lock 0x78."""
    return _frame(motor_id, bytes([CMD_BRAKE_LOCK]))


def comm_timeout_command(motor_id: int, timeout_ms: int) -> Frame:
    """Communication interruption protection time 0xB3 (stored in ROM; 0 disables it)."""
    if not 0 <= timeout_ms <= 0xFFFFFFFF:
        raise ValueError("timeout must fit in uint32")
    return _frame(motor_id, bytes([CMD_COMM_TIMEOUT, 0, 0, 0]) + struct.pack("<I", timeout_ms))


def _expect(data: bytes, command: int) -> None:
    if len(data) != 8:
        raise ValueError(f"expected 8 data bytes, got {len(data)}")
    if data[0] != command:
        raise ValueError(f"expected command 0x{command:02X}, got 0x{data[0]:02X}")


def decode_status1(data: bytes) -> Status1:
    _expect(data, CMD_READ_STATUS1)
    voltage_raw, flags = struct.unpack_from("<HH", data, 4)
    return Status1(
        temperature_c=struct.unpack_from("<b", data, 1)[0],
        brake_released=data[3] == 1,
        voltage_v=voltage_raw * 0.1,
        error_flags=flags,
    )


def decode_status2(data: bytes) -> Status2:
    """Decode the reply of 0x9C, 0xA1, 0xA2 or 0xA4 (same layout; the angle is in whole degrees)."""
    command = data[0] if len(data) == 8 and data[0] in (CMD_TORQUE, CMD_SPEED, CMD_POSITION) else CMD_READ_STATUS2
    _expect(data, command)
    iq_raw, speed, angle = struct.unpack_from("<hhh", data, 2)
    return Status2(
        temperature_c=struct.unpack_from("<b", data, 1)[0],
        iq_a=iq_raw * 0.01,
        speed_dps=speed,
        angle_deg=angle,
    )


def decode_angle(data: bytes) -> float:
    """Multi-turn angle of the output shaft in degrees (0.01 deg/LSB)."""
    _expect(data, CMD_READ_ANGLE)
    return struct.unpack_from("<i", data, 4)[0] * 0.01


def decode_parameter(data: bytes) -> Parameter:
    """Decode the reply of 0x30 (float) or 0x42 (int32); the value is in bytes 4..7."""
    if len(data) != 8 or data[0] not in (CMD_READ_PID, CMD_READ_ACCEL):
        raise ValueError("not a parameter reply")
    fmt = "<f" if data[0] == CMD_READ_PID else "<i"
    return Parameter(data[0], data[1], struct.unpack_from(fmt, data, 4)[0])


def decode_reply(motor_id: int, arbitration_id: int, data: bytes) -> Any:
    """Decode a reply from the given motor to a read request or a torque command."""
    _check_motor_id(motor_id)
    if arbitration_id != REPLY_BASE_ID + motor_id:
        raise ValueError(f"reply ID 0x{arbitration_id:03X} does not belong to motor {motor_id}")
    if len(data) != 8:
        raise ValueError(f"expected 8 data bytes, got {len(data)}")
    command = data[0]
    if command == CMD_READ_STATUS1:
        return decode_status1(data)
    if command in (CMD_READ_STATUS2, CMD_TORQUE, CMD_SPEED, CMD_POSITION):
        return decode_status2(data)
    if command == CMD_READ_ANGLE:
        return decode_angle(data)
    if command in (CMD_READ_PID, CMD_READ_ACCEL):
        return decode_parameter(data)
    if command in ECHO_COMMANDS:
        return Echo(command, data)
    raise ValueError(f"no decoder for command 0x{command:02X}")


def send_frame(bus: Any, frame: Frame) -> None:
    """Send one standard data frame built by one of the *_command or read_request helpers."""
    import can

    bus.send(can.Message(arbitration_id=frame[0], data=frame[1], is_extended_id=False))


def query(bus: Any, motor_id: int, command: int, timeout_s: float = 0.1, index: int = 0) -> Any | None:
    """Send one read request and return the decoded reply, or None on timeout."""
    import can

    arbitration_id, data = read_request(motor_id, command, index)
    bus.send(can.Message(arbitration_id=arbitration_id, data=data, is_extended_id=False))
    deadline = time.monotonic() + timeout_s
    while (remaining := deadline - time.monotonic()) > 0:
        msg = bus.recv(remaining)
        if msg is None:
            return None
        if (
            msg.arbitration_id == REPLY_BASE_ID + motor_id
            and len(msg.data) == 8
            and msg.data[0] == command
            and (command not in (CMD_READ_PID, CMD_READ_ACCEL) or msg.data[1] == index)
        ):
            return decode_reply(motor_id, msg.arbitration_id, bytes(msg.data))
    return None


def read_parameters(bus: Any, motor_id: int, timeout_s: float = 0.2, gap_s: float = 0.01) -> dict[str, float | None]:
    """Read the PID gains (0x30) and the acceleration limits (0x42). None marks a missing reply.

    The motor drops commands that follow another within about 3 ms, so the reads are spaced.
    """
    values: dict[str, float | None] = {}
    for command, names in ((CMD_READ_PID, PID_PARAMETERS), (CMD_READ_ACCEL, ACCEL_PARAMETERS)):
        for index, name in names.items():
            reply = query(bus, motor_id, command, timeout_s=timeout_s, index=index)
            values[name] = reply.value if isinstance(reply, Parameter) else None
            time.sleep(gap_s)
    return values


def scan(bus: Any, timeout_s: float = 0.05) -> dict[int, Status1]:
    """Read status 1 from every motor ID (1..32) and return the ones that reply."""
    found: dict[int, Status1] = {}
    for motor_id in MOTOR_ID_RANGE:
        reply = query(bus, motor_id, CMD_READ_STATUS1, timeout_s=timeout_s)
        if isinstance(reply, Status1):
            found[motor_id] = reply
    return found


def open_bus(interface: str, channel: str, bitrate: int, listen_only: bool = False) -> Any:
    """Open a python-can bus. On PEAK adapters, listen_only puts the adapter in passive mode."""
    import can

    kwargs: dict[str, Any] = {}
    if listen_only and interface == "pcan":
        kwargs["state"] = can.BusState.PASSIVE
    return can.Bus(interface=interface, channel=channel, bitrate=bitrate, **kwargs)


def measure_latency(bus: Any, motor_id: int, count: int = 200, timeout_s: float = 0.1) -> list[float]:
    """Round-trip times in seconds of repeated read-status-2 requests (replies only)."""
    round_trips: list[float] = []
    for _ in range(count):
        start = time.perf_counter()
        if query(bus, motor_id, CMD_READ_STATUS2, timeout_s=timeout_s) is not None:
            round_trips.append(time.perf_counter() - start)
    return round_trips


def _open_bus(args: argparse.Namespace, listen_only: bool) -> Any:
    return open_bus(args.interface, args.channel, args.bitrate, listen_only)


def _describe(msg: Any) -> str:
    text = f"{msg.timestamp:14.6f}  0x{msg.arbitration_id:03X}  {bytes(msg.data).hex(' ')}"
    motor_id = msg.arbitration_id - REPLY_BASE_ID
    if motor_id in MOTOR_ID_RANGE:
        try:
            text += f"  -> {decode_reply(motor_id, msg.arbitration_id, bytes(msg.data))}"
        except ValueError:
            pass
    return text


def cmd_listen(args: argparse.Namespace) -> int:
    bus = _open_bus(args, listen_only=True)
    print(f"Listening for {args.seconds} s on {args.interface}/{args.channel} (no frames are sent)")
    count = 0
    try:
        end = time.monotonic() + args.seconds
        while (remaining := end - time.monotonic()) > 0:
            msg = bus.recv(min(remaining, 0.5))
            if msg is not None:
                count += 1
                print(_describe(msg))
    finally:
        bus.shutdown()
    print(f"{count} frames received")
    return 0


def stream_status(bus: Any, motor_id: int, seconds: float, period_s: float = 0.02) -> int:
    """Send read-only status 2 requests at a steady rate for a while; returns the number of replies.

    Keeps the motor receiving frames, which matters when its communication-loss protection (0xB3) is set.
    """
    replies = 0
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        started = time.monotonic()
        if query(bus, motor_id, CMD_READ_STATUS2, timeout_s=period_s) is not None:
            replies += 1
        time.sleep(max(0.0, period_s - (time.monotonic() - started)))
    return replies


def cmd_status(args: argparse.Namespace) -> int:
    bus = _open_bus(args, listen_only=False)
    names = {
        CMD_READ_STATUS1: "status 1 (0x9A)",
        CMD_READ_STATUS2: "status 2 (0x9C)",
        CMD_READ_ANGLE: "angle (0x92)",
    }
    failed = False
    try:
        if args.warmup > 0:
            print(f"warm-up: {stream_status(bus, args.id, args.warmup)} status replies in {args.warmup:g} s")
        for command, name in names.items():
            reply = query(bus, args.id, command, timeout_s=args.timeout)
            if reply is None:
                print(f"{name}: no reply from motor {args.id} within {args.timeout} s")
                failed = True
            else:
                print(f"{name}: {reply}")
    finally:
        bus.shutdown()
    if failed:
        print(
            "Check supply, CAN_H/CAN_L, termination, bitrate (1 Mbit/s) and motor ID."
            " Do not send motion commands to diagnose a missing reply."
        )
    return 1 if failed else 0


def cmd_scan(args: argparse.Namespace) -> int:
    bus = _open_bus(args, listen_only=False)
    try:
        found = scan(bus, timeout_s=args.timeout)
    finally:
        bus.shutdown()
    for motor_id, status in found.items():
        print(f"motor ID {motor_id}: {status}")
    if not found:
        print("No motor replied. Check supply, CAN_H/CAN_L, termination and bitrate (1 Mbit/s).")
    return 0 if found else 1


def cmd_latency(args: argparse.Namespace) -> int:
    bus = _open_bus(args, listen_only=False)
    try:
        round_trips = measure_latency(bus, args.id, count=args.count)
    finally:
        bus.shutdown()
    if not round_trips:
        print("No replies received.")
        return 1
    ms = sorted(x * 1000 for x in round_trips)
    print(
        f"{len(ms)} of {args.count} requests answered; round trip ms: min {ms[0]:.2f}, "
        f"median {ms[len(ms) // 2]:.2f}, p99 {ms[int(0.99 * (len(ms) - 1))]:.2f}, max {ms[-1]:.2f}"
    )
    return 0


def cmd_params(args: argparse.Namespace) -> int:
    bus = _open_bus(args, listen_only=False)
    try:
        values = read_parameters(bus, args.id)
    finally:
        bus.shutdown()
    for name, value in values.items():
        print(f"{name:22s} {'no reply' if value is None else f'{value:g}'}")
    return 0 if all(v is not None for v in values.values()) else 1


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", default="pcan", help="python-can interface (default: pcan)")
    parser.add_argument("--channel", default="PCAN_USBBUS1", help="CAN channel (default: PCAN_USBBUS1)")
    parser.add_argument("--bitrate", type=int, default=1_000_000)
    sub = parser.add_subparsers(dest="command", required=True)

    listen = sub.add_parser("listen", help="passively log all frames; sends nothing")
    listen.add_argument("--seconds", type=float, default=10.0)
    listen.set_defaults(func=cmd_listen)

    status = sub.add_parser("status", help="read status and angle once; does not move the motor")
    status.add_argument("--id", type=int, default=1, help="motor ID 1..32 (default: 1)")
    status.add_argument("--timeout", type=float, default=0.2, help="reply timeout in s")
    status.add_argument("--warmup", type=float, default=0.0, help="first stream read-only requests for this many seconds (for the 0xB3 protection)")
    status.set_defaults(func=cmd_status)

    scan_parser = sub.add_parser("scan", help="read status from IDs 1..32 to find the motor ID; does not move the motor")
    scan_parser.add_argument("--timeout", type=float, default=0.05, help="reply timeout per ID in s")
    scan_parser.set_defaults(func=cmd_scan)

    latency = sub.add_parser("latency", help="time repeated status requests (read-only) to measure the CAN round trip")
    latency.add_argument("--id", type=int, default=1, help="motor ID 1..32 (default: 1)")
    latency.add_argument("--count", type=int, default=200)
    latency.set_defaults(func=cmd_latency)

    params = sub.add_parser("params", help="read the controller gains (0x30) and acceleration limits (0x42); does not move the motor")
    params.add_argument("--id", type=int, default=1, help="motor ID 1..32 (default: 1)")
    params.set_defaults(func=cmd_params)

    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
