"""Step-response tests of the actuator in its three control modes, logged for the simulation comparison.

current   0xA1 torque-current pulses (+A then -A, so the shaft stays near its start)
speed     0xA2 speed steps 0 -> +S -> -S -> 0
position  0xA4 position steps 0 -> +A -> -A -> 0 relative to the start angle, with a speed limit

Each run writes one tidy CSV (default measurements/step_<mode>.csv) with the commands, the telemetry
replies and the fine angle, in time since the start of the run and relative to the start angle. The first
row (kind "start") holds the absolute start angle, which the simulation needs for the cogging torque.
simulation/compare_with_hardware.m replays the same commands in the Simulink model and plots both.

Safety: the motor must be clamped with a free shaft. Currents, speeds and the angle excursion are
limited, and the tool aborts on a missing reply, over-speed, over-current or over-temperature and
always sends the shutdown command (0x80) at the end.
"""

from __future__ import annotations

import argparse
import statistics
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import rmd_can
from rmd_session import (
    CYCLE_PERIOD_S,
    Limits,
    Stream,
    TestAbort,
    check_status,
    lock_brake,
    release_brake,
    shutdown,
    write_rows,
)

MODES = ("current", "speed", "position")
DEFAULT_AMPLITUDES = {"current": [0.2, 0.4], "speed": [300.0], "position": [45.0]}
MAX_AMPLITUDE = {"current": 1.0, "speed": 600.0, "position": 180.0}  # A, deg/s, deg
CSV_FIELDS = ["t_s", "kind", "setpoint", "iq_a", "speed_dps", "angle_deg"]
SETPOINT_FIELD = {"current": "iq_cmd_a", "speed": "speed_cmd_dps", "position": "position_cmd_deg"}


@dataclass(frozen=True)
class Segment:
    duration_s: float
    setpoint: float  # A, deg/s or deg relative to the start angle


def build_plan(mode: str, amplitudes: list[float]) -> list[Segment]:
    """Setpoint segments of the test. Amplitudes are limited per mode (A, deg/s, deg)."""
    for amplitude in amplitudes:
        if not 0 < abs(amplitude) <= MAX_AMPLITUDE[mode]:
            raise ValueError(f"{mode} amplitude {amplitude} is outside 0..{MAX_AMPLITUDE[mode]:g}")
    if mode == "current":
        plan = [Segment(0.3, 0.0)]
        for amplitude in amplitudes:
            plan += [Segment(0.03, amplitude), Segment(0.03, -amplitude), Segment(0.3, 0.0)]
    elif mode == "speed":
        plan = [Segment(0.3, 0.0)]
        for amplitude in amplitudes:
            plan += [Segment(1.0, amplitude), Segment(1.6, -amplitude), Segment(1.0, 0.0)]
    elif mode == "position":
        plan = [Segment(0.5, 0.0)]
        for amplitude in amplitudes:
            plan += [Segment(1.5, amplitude), Segment(1.5, -amplitude), Segment(1.5, 0.0)]
    else:
        raise ValueError(f"unknown mode {mode!r}")
    return plan


def setpoint_at(plan: list[Segment], t: float) -> float:
    for segment in plan:
        if t < segment.duration_s:
            return segment.setpoint
        t -= segment.duration_s
    return plan[-1].setpoint


def check_excursion(angle_deg: float, start_deg: float, limit_deg: float) -> None:
    if abs(angle_deg - start_deg) > limit_deg:
        raise TestAbort(f"shaft moved {angle_deg - start_deg:+.0f} deg from the start, limit {limit_deg:.0f} deg")


def tidy_rows(rows: list[dict[str, Any]], mode: str, start_angle_deg: float) -> list[dict[str, Any]]:
    """Rows of the run phase in time since its first command, angles relative to the start angle."""
    run = [r for r in rows if r["phase"] == "run"]
    if not run:
        return []
    t0 = run[0]["t_s"]
    tidy: list[dict[str, Any]] = [
        {"t_s": 0.0, "kind": "start", "setpoint": "", "iq_a": "", "speed_dps": "", "angle_deg": round(start_angle_deg, 4)}
    ]
    for r in run:
        row: dict[str, Any] = {"t_s": round(r["t_s"] - t0, 6), "kind": r["kind"], "setpoint": "", "iq_a": "", "speed_dps": "", "angle_deg": ""}
        if r["kind"] == "cmd":
            setpoint = r[SETPOINT_FIELD[mode]]
            row["setpoint"] = setpoint - start_angle_deg if mode == "position" else setpoint
        elif r["kind"] == "reply":
            row["iq_a"], row["speed_dps"] = r["iq_a"], r["speed_dps"]
        else:
            row["angle_deg"] = round(r["angle_fine_deg"] - start_angle_deg, 4)
        tidy.append(row)
    return tidy


def run_mode(
    bus: Any,
    motor_id: int,
    mode: str,
    amplitudes: list[float],
    max_speed_dps: float,
    max_iq_a: float,
    rows: list[dict[str, Any]],
    info: dict[str, float],
) -> None:
    """Run one mode and append the trace rows; info["start"] receives the start angle in degrees."""
    plan = build_plan(mode, amplitudes)
    peak = max(abs(a) for a in amplitudes)
    if mode == "current":
        speed_limit = 1000.0
    elif mode == "speed":
        speed_limit = 1.5 * peak + 100.0
    else:
        speed_limit = 2 * max_speed_dps + 100.0
    stream = Stream(bus, motor_id, Limits(max_speed_dps=speed_limit), rows)
    stream.max_iq_a = max_iq_a
    stream.run_phase("baseline", 0.3, lambda t: 0.0, CYCLE_PERIOD_S)
    if len(stream.fine_angles) < 3:
        raise TestAbort("no angle replies at rest")
    start = statistics.median(stream.fine_angles)
    info["start"] = start
    stream.mode, stream.max_speed_dps = mode, max_speed_dps
    offset = start if mode == "position" else 0.0
    excursion_limit = 1.5 * peak + 30.0 if mode == "position" else None

    def stop() -> bool:
        if excursion_limit is not None and stream.angle_fine_deg is not None:
            check_excursion(stream.angle_fine_deg, start, excursion_limit)
        return False

    total = sum(s.duration_s for s in plan)
    stream.run_phase("run", total, lambda t: setpoint_at(plan, t) + offset, CYCLE_PERIOD_S, stop_fn=stop)


def summarize(rows: list[dict[str, Any]]) -> str:
    replies = [r for r in rows if r["kind"] == "reply"]
    angles = [r["angle_deg"] for r in rows if r["kind"] == "angle"]
    if not replies or not angles:
        return "no data"
    return (
        f"{len(replies)} replies, peak |iq| {max(abs(r['iq_a']) for r in replies):.2f} A, "
        f"peak |speed| {max(abs(r['speed_dps']) for r in replies):.0f} deg/s, "
        f"angle {min(angles):+.1f} .. {max(angles):+.1f} deg, final {angles[-1]:+.1f} deg"
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=[*MODES, "all"])
    parser.add_argument("--interface", default="pcan")
    parser.add_argument("--channel", default="PCAN_USBBUS1")
    parser.add_argument("--bitrate", type=int, default=1_000_000)
    parser.add_argument("--id", type=int, default=1)
    parser.add_argument("--amplitude", type=float, nargs="+", help="A (current), deg/s (speed) or deg (position); default per mode")
    parser.add_argument("--max-speed", type=float, default=360.0, help="speed limit of the position mode in deg/s")
    parser.add_argument("--max-iq", type=float, default=3.0, help="abort above this torque current in A")
    parser.add_argument("--release-brake", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--yes", action="store_true")
    parser.add_argument("--output", type=Path, help="CSV path (default: measurements/step_<mode>.csv; ignored for 'all')")
    args = parser.parse_args(argv)

    modes = list(MODES) if args.mode == "all" else [args.mode]
    amplitudes = {m: args.amplitude or DEFAULT_AMPLITUDES[m] for m in modes}
    for mode in modes:
        plan = build_plan(mode, amplitudes[mode])
        print(f"{mode}: amplitudes {amplitudes[mode]}, {sum(s.duration_s for s in plan):.1f} s")
    if args.dry_run:
        return 0
    if not args.yes and input("Is the motor clamped with a free shaft, hands clear, and nothing else on the bus? [y/N] ").lower() != "y":
        print("Aborted.")
        return 1

    limits = Limits()
    bus = rmd_can.open_bus(args.interface, args.channel, args.bitrate)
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
        for mode in modes:
            rows: list[dict[str, Any]] = []
            path = args.output if args.output and len(modes) == 1 else Path("measurements") / f"step_{mode}.csv"
            info = {"start": 0.0}
            try:
                run_mode(bus, args.id, mode, amplitudes[mode], args.max_speed, args.max_iq, rows, info)
            finally:
                tidy = tidy_rows(rows, mode, info["start"])
                if tidy:
                    write_rows(path, CSV_FIELDS, tidy)
                    print(f"{mode}: wrote {path}; {summarize(tidy)}")
            time.sleep(1.0)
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
    return return_code


if __name__ == "__main__":
    sys.exit(main())
