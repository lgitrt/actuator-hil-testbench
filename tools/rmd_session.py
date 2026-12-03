"""Shared bench-session helpers for the motion tests: safety limits, brake and shutdown handling,
and the command/reply stream used by the friction, comm-loss and step tests.

The motor handles about one command per 3 ms and drops the others, so the stream sends one setpoint
and one angle request per 6 ms cycle, each in its own 3 ms slot.
"""

from __future__ import annotations

import csv
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import rmd_can

COMMAND_PERIOD_S = 0.003
CYCLE_PERIOD_S = 2 * COMMAND_PERIOD_S

TRACE_FIELDS = [
    "trial", "direction", "t_s", "phase", "kind", "iq_cmd_a", "speed_cmd_dps", "position_cmd_deg", "iq_a", "speed_dps",
    "angle_coarse_deg", "angle_fine_deg",
]


class TestAbort(Exception):
    """Raised when a safety limit is hit or the motor stops answering."""

    __test__ = False  # not a pytest test class


@dataclass(frozen=True)
class Limits:
    max_current_a: float = 1.0
    max_speed_dps: float = 1000.0
    max_temperature_c: int = 60
    max_reply_gap_s: float = 0.05


def write_rows(path: Path, fields: list[str], rows: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def wait_for_reply(bus: Any, motor_id: int, command: int, timeout_s: float) -> Any | None:
    deadline = time.perf_counter() + timeout_s
    while (remaining := deadline - time.perf_counter()) > 0:
        msg = bus.recv(remaining)
        if msg is None:
            return None
        if (
            msg.arbitration_id == rmd_can.REPLY_BASE_ID + motor_id
            and len(msg.data) == 8
            and msg.data[0] == command
        ):
            return rmd_can.decode_reply(motor_id, msg.arbitration_id, bytes(msg.data))
    return None


def shutdown(bus: Any, motor_id: int) -> bool:
    """Turn the motor output off (0x80). Sent twice in case a frame is lost.

    Returns True if the motor acknowledged the command.
    """
    acknowledged = False
    for _ in range(2):
        try:
            rmd_can.send_frame(bus, rmd_can.shutdown_command(motor_id))
            reply = wait_for_reply(bus, motor_id, rmd_can.CMD_SHUTDOWN, 0.05)
            acknowledged = acknowledged or isinstance(reply, rmd_can.Echo)
        except Exception as exc:  # noqa: BLE001 - last-resort path, keep trying
            print(f"warning: shutdown command failed: {exc}", file=sys.stderr)
    if not acknowledged:
        print("warning: the motor did not acknowledge the shutdown command", file=sys.stderr)
    return acknowledged


def check_status(bus: Any, motor_id: int, limits: Limits, warmup_s: float = 0.0) -> rmd_can.Status1:
    """Read status 1 and check errors, supply and temperature.

    With the communication-loss protection (0xB3) set, a motor that has been quiet for longer than the
    protection time reports a zeroed status 1 (0 V, 0 C). warmup_s streams read-only requests first so
    the motor is receiving frames again.
    """
    if warmup_s > 0:
        rmd_can.stream_status(bus, motor_id, warmup_s)
    status = rmd_can.query(bus, motor_id, rmd_can.CMD_READ_STATUS1, timeout_s=0.2)
    if not isinstance(status, rmd_can.Status1):
        raise TestAbort(f"no status reply from motor {motor_id}")
    if status.error_flags:
        raise TestAbort(f"motor reports errors: {', '.join(status.errors)}")
    if not 12.0 <= status.voltage_v <= 24.0:
        raise TestAbort(f"supply {status.voltage_v:.1f} V is outside 12-24 V")
    if status.temperature_c > limits.max_temperature_c:
        raise TestAbort(f"temperature {status.temperature_c} C is too high to start")
    return status


def release_brake(bus: Any, motor_id: int, limits: Limits, attempts: int = 3, timeout_s: float = 2.0) -> None:
    """Send the brake release command (0x77) and wait until the status shows it released.

    The command is never followed by another frame before its echo has arrived, and it is
    resent if no echo comes, because the motor drops commands that follow another too closely.
    """
    for _ in range(attempts):
        rmd_can.send_frame(bus, rmd_can.brake_release_command(motor_id))
        if isinstance(wait_for_reply(bus, motor_id, rmd_can.CMD_BRAKE_RELEASE, 0.2), rmd_can.Echo):
            break
    else:
        raise TestAbort("no reply to the brake release command")
    wait_for_brake_release(bus, motor_id, limits, timeout_s)


def lock_brake(bus: Any, motor_id: int) -> None:
    """Send the brake lock command (0x78) and wait briefly for its echo."""
    rmd_can.send_frame(bus, rmd_can.brake_lock_command(motor_id))
    wait_for_reply(bus, motor_id, rmd_can.CMD_BRAKE_LOCK, 0.2)


def wait_for_brake_release(bus: Any, motor_id: int, limits: Limits, timeout_s: float = 2.0) -> None:
    """Poll the status until the brake shows as released; the flag may lag the command."""
    deadline = time.perf_counter() + timeout_s
    while True:
        if check_status(bus, motor_id, limits).brake_released:
            return
        if time.perf_counter() > deadline:
            raise TestAbort(f"brake is still locked {timeout_s} s after the release command")
        time.sleep(0.05)


class Stream:
    """Sends setpoints and angle requests and collects the replies as trace rows.

    mode "current" sends 0xA1 (A), "speed" sends 0xA2 (deg/s) and "position" sends 0xA4 (deg,
    limited to max_speed_dps).
    """

    def __init__(self, bus: Any, motor_id: int, limits: Limits, rows: list[dict[str, Any]], trial: int = 0, direction: int = 1):
        self.bus = bus
        self.motor_id = motor_id
        self.limits = limits
        self.rows = rows
        self.trial = trial
        self.direction = direction
        self.t0 = time.perf_counter()
        self.phase = "baseline"
        self.last_reply = self.t0
        self.iq_a = 0.0
        self.speed_dps = 0
        self.angle_coarse_deg: int | None = None
        self.angle_fine_deg: float | None = None
        self.fine_angles: list[float] = []
        self.mode = "current"
        self.max_speed_dps = 0.0  # speed limit sent with position commands
        self.max_iq_a: float | None = None

    def _row(self, kind: str, **values: Any) -> None:
        self.rows.append(
            {
                "trial": self.trial,
                "direction": self.direction,
                "t_s": round(time.perf_counter() - self.t0, 6),
                "phase": self.phase,
                "kind": kind,
                "iq_cmd_a": "",
                "speed_cmd_dps": "",
                "position_cmd_deg": "",
                "iq_a": "",
                "speed_dps": "",
                "angle_coarse_deg": "",
                "angle_fine_deg": "",
                **values,
            }
        )

    def send_setpoint(self, value: float) -> None:
        """Send the setpoint for the mode: current in A, speed in deg/s or position in deg."""
        if self.mode == "speed":
            rmd_can.send_frame(self.bus, rmd_can.speed_command(self.motor_id, value))
            self._row("cmd", speed_cmd_dps=value)
        elif self.mode == "position":
            rmd_can.send_frame(self.bus, rmd_can.position_command(self.motor_id, value, self.max_speed_dps))
            self._row("cmd", position_cmd_deg=value)
        else:
            rmd_can.send_frame(self.bus, rmd_can.torque_command(self.motor_id, value))
            self._row("cmd", iq_cmd_a=value)

    def request_angle(self) -> None:
        rmd_can.send_frame(self.bus, rmd_can.read_request(self.motor_id, rmd_can.CMD_READ_ANGLE))

    def poll(self) -> None:
        while (msg := self.bus.recv(0)) is not None:
            if msg.arbitration_id != rmd_can.REPLY_BASE_ID + self.motor_id or len(msg.data) != 8:
                continue
            data = bytes(msg.data)
            if data[0] in (rmd_can.CMD_TORQUE, rmd_can.CMD_SPEED, rmd_can.CMD_POSITION):
                reply = rmd_can.decode_status2(data)
                self.last_reply = time.perf_counter()
                self.iq_a, self.speed_dps, self.angle_coarse_deg = reply.iq_a, reply.speed_dps, reply.angle_deg
                self._row("reply", iq_a=reply.iq_a, speed_dps=reply.speed_dps, angle_coarse_deg=reply.angle_deg)
                if abs(reply.speed_dps) > self.limits.max_speed_dps:
                    raise TestAbort(f"speed {reply.speed_dps} dps exceeds {self.limits.max_speed_dps} dps")
                if reply.temperature_c > self.limits.max_temperature_c:
                    raise TestAbort(f"temperature {reply.temperature_c} C is too high")
                if self.max_iq_a is not None and abs(reply.iq_a) > self.max_iq_a:
                    raise TestAbort(f"torque current {reply.iq_a} A exceeds {self.max_iq_a} A")
            elif data[0] == rmd_can.CMD_READ_ANGLE:
                self.angle_fine_deg = rmd_can.decode_angle(data)
                self.fine_angles.append(self.angle_fine_deg)
                self._row("angle", angle_fine_deg=self.angle_fine_deg)

    def run_phase(self, name: str, duration_s: float, setpoint_fn: Any, period_s: float, stop_fn: Any = None) -> float:
        """Run one phase; returns the time spent. setpoint_fn(t) gives the setpoint for the mode."""
        self.phase = name
        self.fine_angles = []
        start = time.perf_counter()
        sent = 0
        angle_sent = 0
        while (now := time.perf_counter()) - start < duration_s:
            if now >= start + sent * period_s:
                self.send_setpoint(setpoint_fn(now - start))
                sent += 1
            if now >= start + (angle_sent + 0.5) * period_s:
                self.request_angle()
                angle_sent += 1
            self.poll()
            if now - self.last_reply > self.limits.max_reply_gap_s:
                raise TestAbort(f"no reply for {self.limits.max_reply_gap_s} s")
            if stop_fn is not None and stop_fn():
                break
        return time.perf_counter() - start
