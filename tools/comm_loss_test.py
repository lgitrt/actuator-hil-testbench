"""Communication-loss protection of the RMD actuator (protocol command 0xB3).

`set` writes the protection time. The manual says it is stored in ROM (it survives a power cycle),
that 0 disables the protection, and that the motor then keeps executing its last command when the
communication stops. There is no command to read the value back.

`test` finds out what the motor really does: it spins the free shaft slowly with the speed command
(0xA2), then stops sending anything for a gap. Afterwards it reads the shaft angle. If the motor kept
running, the shaft advanced by speed * gap; if the protection fired it advanced by only about
speed * (protection time). It also reports whether the motor accepts commands again afterwards.

Safety: the motor must be clamped with a free shaft. The speed and the gap are limited, and the tool
always sends the shutdown command (0x80) at the end.
"""

from __future__ import annotations

import argparse
import sys
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

import rmd_can
from rmd_session import (
    COMMAND_PERIOD_S,
    CYCLE_PERIOD_S,
    TRACE_FIELDS,
    Limits,
    Stream,
    TestAbort,
    check_status,
    lock_brake,
    release_brake,
    shutdown,
    wait_for_reply,
    write_rows,
)

MAX_SPEED_DPS = 300.0
MAX_GAP_S = 10.0
WAKE_S = 0.2  # read-only requests after the gap, before reading the angle and status 1
MAX_TRAVEL_DEG = 340.0  # largest travel the test may see; the reported angle can be shifted by 360 deg after a protection event
MIN_TIMEOUT_MS = 20  # a few command periods of 3 ms, otherwise normal jitter trips it
MAX_TIMEOUT_MS = 60_000


@dataclass(frozen=True)
class GapResult:
    speed_dps: float
    elapsed_s: float  # last angle reply before the gap to the angle read after it
    displacement_deg: float
    answered: bool  # the motor answered after the gap
    brake_released_after: bool | None
    resumed: bool | None  # the motor followed a new speed command after the gap
    speed_after_dps: float | None = None  # speed once the motor was receiving read requests again


def forward_displacement_deg(raw_deg: float, speed_dps: float) -> float:
    """Displacement in the direction of the commanded speed, modulo one turn.

    After a protection event the motor reports the multi-turn angle shifted by a whole turn, so the raw
    difference is only trustworthy modulo 360 deg. run_gap_test limits the travel to less than a turn.
    """
    sign = 1.0 if speed_dps > 0 else -1.0
    return sign * ((sign * raw_deg) % 360.0)


def run_on_s(result: GapResult) -> float:
    """Time the shaft kept moving at the commanded speed after the last command."""
    return abs(result.displacement_deg) / abs(result.speed_dps)


def interpret(result: GapResult) -> str:
    if not result.answered:
        return "the motor did not answer after the gap (a restart or power cycle may be needed)"
    run = run_on_s(result)
    if run >= 0.8 * result.elapsed_s:
        text = (
            f"NO PROTECTION: the shaft kept moving for the whole {result.elapsed_s:.2f} s without commands "
            f"(moved {result.displacement_deg:.0f} deg, {run:.2f} s at {result.speed_dps:.0f} deg/s)"
        )
    else:
        text = (
            f"PROTECTION FIRED: the shaft moved {result.displacement_deg:.1f} deg, i.e. it stopped about {run:.2f} s "
            f"after the last command ({result.elapsed_s:.2f} s without commands)"
        )
    if result.speed_after_dps is not None and abs(result.speed_after_dps) > 0.2 * abs(result.speed_dps) and run < 0.8 * result.elapsed_s:
        text += f"; the motor resumed {result.speed_after_dps:.0f} deg/s by itself when read requests returned"
    return text


def recent_speed_dps(rows: list[dict[str, Any]], phase: str, window_s: float = 0.2) -> float | None:
    """Mean speed of the replies in the last window_s of a phase; single replies are noisy by about 20 deg/s."""
    replies = [r for r in rows if r["kind"] == "reply" and r["phase"] == phase]
    if not replies:
        return None
    end = replies[-1]["t_s"]
    recent = [r["speed_dps"] for r in replies if r["t_s"] > end - window_s]
    return sum(recent) / len(recent)


def run_gap_test(
    bus: Any,
    motor_id: int,
    speed_dps: float,
    gap_s: float,
    limits: Limits,
    rows: list[dict[str, Any]],
    run_s: float = 1.5,
    resume_s: float = 0.6,
) -> GapResult:
    if not 0 < abs(speed_dps) <= MAX_SPEED_DPS:
        raise ValueError(f"speed must be within 0..{MAX_SPEED_DPS:g} deg/s")
    if not 0 < gap_s <= MAX_GAP_S:
        raise ValueError(f"gap must be within 0..{MAX_GAP_S:g} s")
    if abs(speed_dps) * (gap_s + 2 * WAKE_S) > MAX_TRAVEL_DEG:
        raise ValueError(f"speed * gap would exceed {MAX_TRAVEL_DEG:g} deg, which the one-turn angle wrap cannot resolve")
    stream = Stream(bus, motor_id, limits, rows, 0, 1 if speed_dps > 0 else -1)
    stream.mode = "speed"
    stream.run_phase("run", run_s, lambda t: speed_dps, CYCLE_PERIOD_S)
    time.sleep(0.02)
    stream.poll()  # collect the replies to the last requests so they are not mistaken for replies after the gap
    spun = recent_speed_dps(rows, "run")
    if spun is None or abs(spun) < 0.8 * abs(speed_dps) or not stream.fine_angles:
        raise TestAbort(f"the motor did not reach {speed_dps:g} deg/s (mean speed {spun} deg/s)")
    angle_before = stream.fine_angles[-1]
    last_angle_row = next(r for r in reversed(rows) if r["kind"] == "angle")
    t_before = stream.t0 + last_angle_row["t_s"]

    stream.phase = "gap"
    time.sleep(gap_s)

    stream.phase = "after"
    stream.last_reply = time.perf_counter()
    # A motor in the protected state answers with zeroed angle and status 1. Read-only requests wake it up;
    # their speed shows whether it resumes the old speed command by itself when communication returns.
    awake = None
    end = time.perf_counter() + WAKE_S
    while time.perf_counter() < end:
        reply = rmd_can.query(bus, motor_id, rmd_can.CMD_READ_STATUS2, timeout_s=0.02)
        awake = reply if isinstance(reply, rmd_can.Status2) else awake
        time.sleep(0.01)
    if awake is None:
        return GapResult(speed_dps, gap_s, 0.0, False, None, None)
    speed_after = float(awake.speed_dps)
    time.sleep(COMMAND_PERIOD_S)  # the motor drops a command that follows another within about 3 ms
    angle_reply = rmd_can.query(bus, motor_id, rmd_can.CMD_READ_ANGLE, timeout_s=0.1)
    t_after = time.perf_counter()
    if not isinstance(angle_reply, float):
        return GapResult(speed_dps, gap_s, 0.0, False, None, None)
    angle_after = angle_reply
    displacement = forward_displacement_deg(angle_after - angle_before, speed_dps)
    time.sleep(COMMAND_PERIOD_S)
    status = rmd_can.query(bus, motor_id, rmd_can.CMD_READ_STATUS1, timeout_s=0.2)
    brake_released = status.brake_released if isinstance(status, rmd_can.Status1) else None
    time.sleep(COMMAND_PERIOD_S)
    stream.phase = "resume"
    stream.last_reply = time.perf_counter()
    try:
        stream.run_phase("resume", resume_s, lambda t: speed_dps, CYCLE_PERIOD_S)
        resumed_speed = recent_speed_dps(rows, "resume")
        resumed = resumed_speed is not None and abs(resumed_speed) >= 0.8 * abs(speed_dps)
    except TestAbort:
        resumed = False
    return GapResult(
        speed_dps, t_after - t_before, displacement, True, brake_released, resumed, speed_after
    )


def set_comm_timeout(bus: Any, motor_id: int, timeout_ms: int) -> bytes | None:
    """Write the protection time (ROM). Returns the reply payload, or None if the motor did not answer."""
    if timeout_ms != 0 and not MIN_TIMEOUT_MS <= timeout_ms <= MAX_TIMEOUT_MS:
        raise ValueError(f"timeout must be 0 (off) or {MIN_TIMEOUT_MS}..{MAX_TIMEOUT_MS} ms")
    rmd_can.send_frame(bus, rmd_can.comm_timeout_command(motor_id, timeout_ms))
    reply = wait_for_reply(bus, motor_id, rmd_can.CMD_COMM_TIMEOUT, 0.5)
    return reply.payload if isinstance(reply, rmd_can.Echo) else None


def _open(args: argparse.Namespace) -> Any:
    return rmd_can.open_bus(args.interface, args.channel, args.bitrate)


def cmd_set(args: argparse.Namespace) -> int:
    if args.ms != 0 and not MIN_TIMEOUT_MS <= args.ms <= MAX_TIMEOUT_MS:
        print(f"timeout must be 0 (off) or {MIN_TIMEOUT_MS}..{MAX_TIMEOUT_MS} ms")
        return 1
    state = "OFF (the motor keeps its last command when the communication stops)" if args.ms == 0 else f"{args.ms} ms"
    print(f"Plan: set the communication-loss protection to {state}")
    if args.dry_run:
        return 0
    if not args.yes and input("This writes to the motor's ROM and cannot be read back. Continue? [y/N] ").lower() != "y":
        print("Aborted.")
        return 1
    bus = _open(args)
    try:
        print(f"Status: {check_status(bus, args.id, Limits(), warmup_s=1.0)}")
        payload = set_comm_timeout(bus, args.id, args.ms)
    except TestAbort as exc:
        print(f"ABORTED: {exc}")
        return 2
    finally:
        bus.shutdown()
    if payload is None:
        print("The motor did not acknowledge the command; the value may not be stored.")
        return 2
    print(f"Acknowledged (reply {payload.hex(' ')}). Check it with: python tools/comm_loss_test.py test")
    return 0


def cmd_test(args: argparse.Namespace) -> int:
    limits = Limits(max_speed_dps=2 * abs(args.speed) + 50.0)
    stem = args.output_prefix or Path("measurements") / f"comm_loss_{datetime.now():%Y%m%d_%H%M%S}"
    print(
        f"Plan: spin at {args.speed:g} deg/s, send nothing for {args.gap_s:g} s, read the angle, "
        f"then try to resume; output {stem}_trace.csv"
    )
    if args.dry_run:
        return 0
    if not args.yes and input("Is the motor clamped with a free shaft, hands clear, and nothing else on the bus? [y/N] ").lower() != "y":
        print("Aborted.")
        return 1
    bus = _open(args)
    rows: list[dict[str, Any]] = []
    released_brake = False
    return_code = 0
    try:
        status = check_status(bus, args.id, limits, warmup_s=1.0)
        print(f"Status: {status}")
        if not status.brake_released:
            if not args.release_brake:
                print("Brake is locked. Run again with --release-brake if this motor needs it (protocol 0x77).")
                return 1
            released_brake = True
            release_brake(bus, args.id, limits)
        result = run_gap_test(bus, args.id, args.speed, args.gap_s, limits, rows)
        print(interpret(result))
        print(f"brake released after the gap: {result.brake_released_after}; accepted new speed commands: {result.resumed}")
    except TestAbort as exc:
        print(f"ABORTED: {exc}")
        return_code = 2
    except KeyboardInterrupt:
        print("Interrupted; motor shut down.")
        return_code = 2
    finally:
        shutdown(bus, args.id)
        if released_brake:
            lock_brake(bus, args.id)
        bus.shutdown()
        if rows:
            write_rows(Path(f"{stem}_trace.csv"), TRACE_FIELDS, rows)
            print(f"Wrote {stem}_trace.csv")
    return return_code


def _add_bus_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--interface", default="pcan")
    parser.add_argument("--channel", default="PCAN_USBBUS1")
    parser.add_argument("--bitrate", type=int, default=1_000_000)
    parser.add_argument("--id", type=int, default=1)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--yes", action="store_true")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    setter = sub.add_parser("set", help="write the protection time in ms (0 = off), stored in ROM")
    _add_bus_arguments(setter)
    setter.add_argument("--ms", type=int, required=True)
    setter.set_defaults(func=cmd_set)

    test = sub.add_parser("test", help="spin the shaft, stop all commands for a gap and see what the motor does")
    _add_bus_arguments(test)
    test.add_argument("--speed", type=float, default=90.0, help=f"deg/s, at most {MAX_SPEED_DPS:g}")
    test.add_argument("--gap-s", type=float, default=3.0, help=f"seconds without any command, at most {MAX_GAP_S:g}")
    test.add_argument("--release-brake", action="store_true")
    test.add_argument("--output-prefix", type=Path, help="default: measurements/comm_loss_<time>")
    test.set_defaults(func=cmd_test)

    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
