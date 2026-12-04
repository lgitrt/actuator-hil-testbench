"""Step-response metrics for the hardware tests.

A series is a list of (time_s, value) pairs. The functions are pure so they can be unit-tested without a
motor; tests/hil uses them on the rows recorded by step_test.run_mode.
"""

from __future__ import annotations

from typing import Any

Series = list[tuple[float, float]]


def series(rows: list[dict[str, Any]], kind: str, field: str) -> Series:
    """The (t_s, field) pairs of the tidy step_test rows of one kind ("reply", "angle" or "cmd")."""
    return [(float(r["t_s"]), float(r[field])) for r in rows if r["kind"] == kind and r[field] != ""]


def command_time(commands: Series, setpoint: float) -> float | None:
    """Time of the first command with this setpoint (position setpoints are offset by the start angle), or None."""
    return next((t for t, value in commands if abs(value - setpoint) < 1e-6), None)


def window(data: Series, start_s: float, end_s: float) -> Series:
    return [(t, v) for t, v in data if start_s <= t < end_s]


def mean(data: Series) -> float:
    if not data:
        raise ValueError("no samples in the window")
    return sum(v for _, v in data) / len(data)


def rise_time_s(data: Series, command_s: float, target: float, fraction: float) -> float | None:
    """Time from the command until the value first reaches fraction * target (same sign as target)."""
    sign = 1.0 if target > 0 else -1.0
    for t, v in data:
        if t >= command_s and sign * v >= fraction * abs(target):
            return t - command_s
    return None


def overshoot_pct(data: Series, target: float) -> float:
    """Largest excess over the target in percent of the target (0 if the value never exceeds it)."""
    sign = 1.0 if target > 0 else -1.0
    peak = max(sign * v for _, v in data)
    return max(0.0, (peak - abs(target)) / abs(target) * 100.0)


def smooth(data: Series, samples: int) -> Series:
    """Moving average over the last `samples` values; removes the telemetry noise before a settling test."""
    out: Series = []
    for i, (t, _) in enumerate(data):
        chunk = data[max(0, i - samples + 1) : i + 1]
        out.append((t, sum(v for _, v in chunk) / len(chunk)))
    return out


def settling_time_s(data: Series, command_s: float, target: float, tolerance: float) -> float | None:
    """Time from the command until the value stays within target +/- tolerance until the end of the data.

    None if the last sample is still outside the band.
    """
    after = [(t, v) for t, v in data if t >= command_s]
    if not after or abs(after[-1][1] - target) > tolerance:
        return None
    last_outside = next((t for t, v in reversed(after) if abs(v - target) > tolerance), None)
    if last_outside is None:
        return after[0][0] - command_s
    later = next(t for t, _ in after if t > last_outside)
    return later - command_s


def time_below_s(data: Series, start_s: float, limit: float) -> float | None:
    """Time from start_s until |value| is below the limit and stays below it; None if it never does."""
    after = [(t, v) for t, v in data if t >= start_s]
    if not after or abs(after[-1][1]) >= limit:
        return None
    last_above = next((t for t, v in reversed(after) if abs(v) >= limit), None)
    if last_above is None:
        return after[0][0] - start_s
    later = next(t for t, _ in after if t > last_above)
    return later - start_s
