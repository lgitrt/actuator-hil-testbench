"""Friction identification for the RMD-L-7015, one step at a time.

Step 1, breakaway (static friction): ramp the q-axis current slowly until the shaft moves.
The current at the start of motion is the breakaway current, in A. Multiply by Kt (derived from the back-EMF,
see simulation/actuator_params.m) to get a torque. At rest this is dominated by
the cogging torque of the motor, so it cannot separate static friction from cogging.

Step 2, sweep: hold constant speeds in both directions with the motor's own speed loop
(0xA2) and log the torque current iq and the shaft angle. The mean iq against speed gives
the Coulomb part (intercept) and the viscous part (slope); the iq against shaft angle at low
speed gives the cogging map, and its spectrum gives the cogging period. The motor limits the
acceleration of its speed setpoint to about 500 deg/s^2, so the sweep ramps at 450 deg/s^2.

`curve` merges sweeps into the friction table and fits (constant-speed segments, plus the slow
acceleration ramps above the highest speed that was held).

Safety: the motor must be clamped with a free shaft. Currents and speeds are limited, the
tools abort on a missing reply, over-speed, over-current or over-temperature, and always send
the shutdown command (0x80) at the end.
"""

from __future__ import annotations

import argparse
import bisect
import csv
import math
import statistics
import sys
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
    write_rows,
)


@dataclass(frozen=True)
class BreakawayConfig:
    rate_a_per_s: float = 0.2
    max_current_a: float = 0.6
    move_deg: float = 0.1
    # Speed that also counts as motion; 0 disables it. The speed in the 0xA1 reply flickers
    # by +/-5 to 10 dps at standstill (one encoder count per 5 kHz speed-loop step is about
    # 7 dps), and the rotor already reaches 30-40 dps near the cogging peak, so the angle
    # normally decides and the speed limit --max-speed aborts the test if needed.
    move_speed_dps: float = 0.0
    baseline_s: float = 0.3
    hold_s: float = 0.3
    rest_s: float = 0.5
    period_s: float = CYCLE_PERIOD_S


@dataclass(frozen=True)
class TrialResult:
    trial: int
    direction: int
    status: str  # "moved" or "no_motion"
    i_break_cmd_a: float | None
    i_break_iq_a: float | None
    angle_start_deg: float
    angle_break_deg: float | None
    angle_end_deg: float


def run_breakaway_trial(
    bus: Any,
    motor_id: int,
    trial: int,
    direction: int,
    cfg: BreakawayConfig,
    limits: Limits,
    rows: list[dict[str, Any]],
) -> TrialResult:
    stream = Stream(bus, motor_id, limits, rows, trial, direction)
    stream.run_phase("baseline", cfg.baseline_s, lambda t: 0.0, cfg.period_s)
    if len(stream.fine_angles) < 3:
        raise TestAbort(
            f"only {len(stream.fine_angles)} angle replies at rest "
            f"(the motor drops commands that arrive within {COMMAND_PERIOD_S * 1000:g} ms of another)"
        )
    baseline = statistics.median(stream.fine_angles)

    state: dict[str, Any] = {"cmd": 0.0, "break_cmd": None, "break_iq": None, "break_angle": None}

    def ramp(t: float) -> float:
        state["cmd"] = direction * min(cfg.rate_a_per_s * t, cfg.max_current_a)
        return float(state["cmd"])

    def moved() -> bool:
        angle_moved = stream.angle_fine_deg is not None and abs(stream.angle_fine_deg - baseline) >= cfg.move_deg
        speed_moved = cfg.move_speed_dps > 0 and abs(stream.speed_dps) >= cfg.move_speed_dps
        if angle_moved or speed_moved:
            state["break_cmd"] = state["cmd"]
            state["break_iq"] = stream.iq_a
            state["break_angle"] = stream.angle_fine_deg
            return True
        return False

    ramp_time = cfg.max_current_a / cfg.rate_a_per_s + 0.3
    stream.run_phase("ramp", ramp_time, ramp, cfg.period_s, stop_fn=moved)
    stream.run_phase("hold", cfg.hold_s, lambda t: 0.0, cfg.period_s)
    stream.run_phase("rest", cfg.rest_s, lambda t: 0.0, cfg.period_s)
    end_angle = stream.angle_fine_deg if stream.angle_fine_deg is not None else baseline
    moved_flag = state["break_cmd"] is not None
    return TrialResult(
        trial=trial,
        direction=direction,
        status="moved" if moved_flag else "no_motion",
        i_break_cmd_a=state["break_cmd"],
        i_break_iq_a=state["break_iq"],
        angle_start_deg=baseline,
        angle_break_deg=state["break_angle"],
        angle_end_deg=end_angle,
    )


@dataclass(frozen=True)
class SweepConfig:
    speeds_dps: tuple[float, ...] = (20.0, 50.0, 100.0, 200.0, 300.0)
    revs: float = 1.0  # at least this many shaft revolutions of steady data per segment
    min_s: float = 3.0
    settle_s: float = 1.0  # excluded from the statistics
    accel_dps2: float = 300.0  # our own setpoint ramp, to avoid a kick from the speed loop
    baseline_s: float = 0.2
    rest_s: float = 0.5
    period_s: float = CYCLE_PERIOD_S


def sweep_plan(cfg: SweepConfig) -> list[float]:
    """Signed speed of each segment: every speed forward, then backward."""
    return [speed * direction for speed in cfg.speeds_dps for direction in (1, -1)]


def steady_duration_s(speed_dps: float, cfg: SweepConfig) -> float:
    return max(cfg.min_s, cfg.revs * 360.0 / abs(speed_dps)) + cfg.settle_s


def run_sweep_segment(
    bus: Any,
    motor_id: int,
    segment: int,
    speed_dps: float,
    cfg: SweepConfig,
    limits: Limits,
    max_iq_a: float,
    rows: list[dict[str, Any]],
) -> None:
    stream = Stream(bus, motor_id, limits, rows, segment, 1 if speed_dps > 0 else -1)
    stream.mode = "speed"
    stream.max_iq_a = max_iq_a
    sign, target = math.copysign(1.0, speed_dps), abs(speed_dps)
    ramp_s = target / cfg.accel_dps2
    period = cfg.period_s
    stream.run_phase("baseline", cfg.baseline_s, lambda t: 0.0, period)
    stream.run_phase("ramp_up", ramp_s, lambda t: sign * min(cfg.accel_dps2 * t, target), period)
    stream.run_phase("steady", steady_duration_s(speed_dps, cfg), lambda t: sign * target, period)
    stream.run_phase("ramp_down", ramp_s, lambda t: sign * max(target - cfg.accel_dps2 * t, 0.0), period)
    stream.run_phase("rest", cfg.rest_s, lambda t: 0.0, period)


@dataclass(frozen=True)
class SegmentStats:
    segment: int
    speed_cmd_dps: float
    speed_mean_dps: float
    iq_mean_a: float
    iq_std_a: float
    samples: int
    speed_std_dps: float = 0.0


def _num(value: Any) -> float:
    return float(value)


def _series(rows: list[dict[str, Any]], segment: int, phase: str, kind: str, field: str, after_s: float = 0.0):
    """(time, value) pairs of one trace field, from one segment and phase, after a start offset."""
    selected = [r for r in rows if int(r["trial"]) == segment and r["phase"] == phase and r["kind"] == kind]
    if not selected:
        return [], []
    t0 = _num(selected[0]["t_s"])
    pairs = [(_num(r["t_s"]), _num(r[field])) for r in selected if r[field] != "" and _num(r["t_s"]) - t0 >= after_s]
    return [p[0] for p in pairs], [p[1] for p in pairs]


def segment_stats(rows: list[dict[str, Any]], settle_s: float) -> list[SegmentStats]:
    stats = []
    for segment in sorted({int(r["trial"]) for r in rows}):
        _, iq = _series(rows, segment, "steady", "reply", "iq_a", settle_s)
        _, speed = _series(rows, segment, "steady", "reply", "speed_dps", settle_s)
        _, cmd = _series(rows, segment, "steady", "cmd", "speed_cmd_dps")
        if len(iq) < 5 or not cmd:
            continue
        stats.append(
            SegmentStats(
                segment,
                cmd[-1],
                statistics.mean(speed),
                statistics.mean(iq),
                statistics.pstdev(iq),
                len(iq),
                statistics.pstdev(speed),
            )
        )
    return stats


def is_steady(stats: SegmentStats) -> bool:
    """True if the shaft really held the commanded speed during the steady phase.

    The motor's speed loop limits the acceleration (about 500 deg/s^2 here), so a high-speed
    segment can still be accelerating when the steady phase ends.
    """
    return (
        stats.speed_std_dps <= max(15.0, 0.1 * abs(stats.speed_mean_dps))
        and abs(stats.speed_mean_dps - stats.speed_cmd_dps) <= 0.1 * abs(stats.speed_cmd_dps) + 10.0
    )


def steady_segments(stats: list[SegmentStats]) -> list[SegmentStats]:
    return [s for s in stats if is_steady(s)]


def ramp_points(
    rows: list[dict[str, Any]],
    bin_dps: float = 100.0,
    kt_over_j: float = 1100.0,
    above_dps: float = 0.0,
    min_alpha_dps2: float = 150.0,
    max_alpha_dps2: float = 1500.0,
    smooth_samples: int = 50,
    min_samples: int = 30,
) -> list[SegmentStats]:
    """Friction points from the slow acceleration and deceleration ramps.

    The motor's speed loop accelerates at only about 500 deg/s^2, so the iq during a ramp is
    the friction current plus a small acceleration part, alpha / (Kt/J). Subtracting that part
    and folding forward and backward motion together (friction is odd in the speed) gives iq
    against speed, binned by the absolute speed. Samples with almost no acceleration are
    skipped, because those come from standstill, reversals and the end of other segments.
    Only bins above above_dps are returned, so they can be added to measured steady points.
    """
    import numpy as np

    bins: dict[int, list[tuple[float, float]]] = {}
    for segment in sorted({int(r["trial"]) for r in rows}):
        replies = [r for r in rows if int(r["trial"]) == segment and r["kind"] == "reply"]
        if len(replies) < 3 * smooth_samples:
            continue
        t = np.array([_num(r["t_s"]) for r in replies])
        speed = np.array([_num(r["speed_dps"]) for r in replies])
        iq = np.array([_num(r["iq_a"]) for r in replies])
        smooth = np.convolve(speed, np.ones(smooth_samples) / smooth_samples, mode="same")
        alpha = np.gradient(smooth, t)  # deg/s^2, signed
        friction = np.sign(smooth) * (iq - np.deg2rad(alpha) / kt_over_j)
        for i in range(smooth_samples, len(t) - smooth_samples):
            if abs(smooth[i]) < 15.0 or not min_alpha_dps2 <= abs(alpha[i]) <= max_alpha_dps2:
                continue
            bins.setdefault(int(abs(smooth[i]) // bin_dps), []).append((abs(smooth[i]), float(friction[i])))
    points = []
    for index in sorted(bins):
        samples = bins[index]
        if len(samples) < min_samples or index * bin_dps < above_dps:
            continue
        speeds = [s[0] for s in samples]
        values = [s[1] for s in samples]
        points.append(
            SegmentStats(-1 - index, (index + 0.5) * bin_dps, statistics.mean(speeds), statistics.mean(values),
                         statistics.pstdev(values), len(samples))
        )
    return points


@dataclass(frozen=True)
class FrictionFit:
    """iq = coulomb * sign(speed) + viscous * speed + quadratic * speed * |speed| (speed in deg/s)."""

    coulomb_a: float
    viscous_a_per_dps: float
    quadratic_a_per_dps2: float
    rms_a: float
    segments_used: int


def fit_friction_model(
    stats: list[SegmentStats], quadratic: bool = False, max_abs_speed_dps: float | None = None
) -> FrictionFit:
    """Least-squares fit of the friction curve to the segment means.

    With max_abs_speed_dps only the segments up to that speed are used, which shows how well a
    fit to the low-speed data extrapolates.
    """
    import numpy as np

    used = [
        s for s in stats
        if abs(s.speed_mean_dps) > 5.0 and (max_abs_speed_dps is None or abs(s.speed_mean_dps) <= max_abs_speed_dps)
    ]
    terms = 3 if quadratic else 2
    if len(used) < terms:
        raise ValueError(f"need at least {terms} segments with speed above 5 dps")
    columns = [[np.sign(s.speed_mean_dps), s.speed_mean_dps] + ([s.speed_mean_dps * abs(s.speed_mean_dps)] if quadratic else []) for s in used]
    a = np.array(columns)
    y = np.array([s.iq_mean_a for s in used])
    solution, *_ = np.linalg.lstsq(a, y, rcond=None)
    rms = float(np.sqrt(np.mean((a @ solution - y) ** 2)))
    return FrictionFit(
        float(solution[0]), float(solution[1]), float(solution[2]) if quadratic else 0.0, rms, len(used)
    )


def fit_friction(stats: list[SegmentStats]) -> tuple[float, float, float]:
    """Fit iq = coulomb * sign(speed) + viscous * speed. Returns (coulomb A, viscous A per dps, rms A)."""
    fit = fit_friction_model(stats)
    return fit.coulomb_a, fit.viscous_a_per_dps, fit.rms_a


def load_traces(prefixes: list[Path]) -> list[dict[str, Any]]:
    """Read several sweep traces and give each file its own segment numbers."""
    rows: list[dict[str, Any]] = []
    offset = 0
    for prefix in prefixes:
        with Path(f"{prefix}_trace.csv").open(encoding="utf-8") as handle:
            part = list(csv.DictReader(handle))
        for row in part:
            row["trial"] = int(row["trial"]) + offset
        rows += part
        offset = max(int(r["trial"]) for r in part) + 1
    return rows


def friction_table(stats: list[SegmentStats]) -> list[tuple[float, float, float]]:
    """Odd-symmetric friction table: (|speed| deg/s, mean |iq| A, spread A), merging forward and backward."""
    by_speed: dict[float, list[SegmentStats]] = {}
    for s in stats:
        by_speed.setdefault(abs(s.speed_cmd_dps), []).append(s)
    table = []
    for speed in sorted(by_speed):
        group = by_speed[speed]
        speeds = [abs(s.speed_mean_dps) for s in group]
        table.append(
            (
                statistics.mean(speeds),
                statistics.mean(abs(s.iq_mean_a) for s in group),
                statistics.mean(s.iq_std_a for s in group),
            )
        )
    return table


def write_friction_table(path: Path, table: list[tuple[float, float, float]], kt_nm_per_a: float) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["speed_dps", "speed_radps", "iq_a", "iq_ripple_std_a", "torque_nm_at_kt"])
        for speed, iq, spread in table:
            writer.writerow(
                [f"{speed:.2f}", f"{math.radians(speed):.5f}", f"{iq:.5f}", f"{spread:.5f}", f"{iq * kt_nm_per_a:.6f}"]
            )


def summarize_curve(stats: list[SegmentStats], kt_nm_per_a: float) -> str:
    lines = ["friction curve (odd symmetric, forward and backward averaged):", "  speed[dps]  speed[rad/s]  iq[A]  torque[N*m] at Kt"]
    for speed, iq, _ in friction_table(stats):
        lines.append(f"  {speed:10.1f}  {math.radians(speed):12.3f}  {iq:.4f}  {iq * kt_nm_per_a:.5f}")
    for label, kwargs in (
        ("linear fit to all speeds", {}),
        ("linear + quadratic fit to all speeds", {"quadratic": True}),
        ("linear fit to speeds up to 300 dps only", {"max_abs_speed_dps": 300.0}),
    ):
        try:
            fit = fit_friction_model(stats, **kwargs)
            lines.append(
                f"{label}: Coulomb {fit.coulomb_a:.4f} A, viscous {fit.viscous_a_per_dps:.3e} A per dps"
                + (f", quadratic {fit.quadratic_a_per_dps2:.3e} A per dps^2" if kwargs.get("quadratic") else "")
                + f", rms {fit.rms_a * 1000:.1f} mA ({fit.segments_used} segments)"
            )
        except ValueError as exc:
            lines.append(f"{label}: not possible ({exc})")
    return "\n".join(lines)


def plot_curve(stats: list[SegmentStats], png_path: Path, kt_nm_per_a: float) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    table = friction_table(stats)
    speeds = np.array([t[0] for t in table])
    grid = np.linspace(0, speeds.max() * 1.05, 300)
    fig, ax = plt.subplots(figsize=(9, 5.5))
    for label, group, marker in (
        ("steady segments (mean, bars: ripple std)", [s for s in stats if s.segment >= 0], "o"),
        ("acceleration ramps (corrected for acceleration)", [s for s in stats if s.segment < 0], "s"),
    ):
        part = friction_table(group)
        if part:
            ax.errorbar(
                [t[0] for t in part], [t[1] for t in part], yerr=[t[2] for t in part], fmt=marker, capsize=2, ms=4,
                alpha=0.8, label=label,
            )
    for label, kwargs, style in (
        ("linear fit, all speeds", {}, "-"),
        ("linear + quadratic fit, all speeds", {"quadratic": True}, "-"),
        ("linear fit to <= 300 dps, extrapolated", {"max_abs_speed_dps": 300.0}, "--"),
    ):
        try:
            fit = fit_friction_model(stats, **kwargs)
        except ValueError:
            continue
        ax.plot(
            grid,
            fit.coulomb_a + fit.viscous_a_per_dps * grid + fit.quadratic_a_per_dps2 * grid * grid,
            style,
            label=f"{label} (rms {fit.rms_a * 1000:.1f} mA)",
        )
    ax.set_xlabel("speed [deg/s]")
    ax.set_ylabel("friction torque current iq [A]")
    ax.set_title("Friction curve")
    right = ax.secondary_yaxis("right", functions=(lambda y: y * kt_nm_per_a, lambda t: t / kt_nm_per_a))
    right.set_ylabel(f"torque [N*m] with Kt = {kt_nm_per_a:g} N*m/A (not measured)")
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    png_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(png_path, dpi=130)
    plt.close(fig)


def cogging_map(rows: list[dict[str, Any]], settle_s: float, bin_deg: float = 0.25) -> dict[str, Any] | None:
    """iq against shaft angle at the lowest speed, forward and backward.

    The forward iq is cogging + friction and the backward iq is cogging - friction, so half
    the sum is the cogging profile and half the difference is the friction at that speed.
    """
    import numpy as np

    stats = segment_stats(rows, settle_s)
    forward = [s for s in stats if s.speed_cmd_dps > 0]
    backward = [s for s in stats if s.speed_cmd_dps < 0]
    if not forward or not backward:
        return None
    low = min(abs(s.speed_cmd_dps) for s in stats)
    bins = int(round(360.0 / bin_deg))
    profiles = []
    for group in (forward, backward):
        segment = next(s.segment for s in group if abs(s.speed_cmd_dps) == low)
        t_iq, iq = _series(rows, segment, "steady", "reply", "iq_a", settle_s)
        t_angle, angle = _series(rows, segment, "steady", "angle", "angle_fine_deg", settle_s)
        if len(t_angle) < 10 or not t_iq:
            return None
        angle_at_iq = np.interp(t_iq, t_angle, angle) % 360.0
        index = np.minimum((angle_at_iq / bin_deg).astype(int), bins - 1)
        total = np.bincount(index, weights=np.array(iq), minlength=bins)
        count = np.bincount(index, minlength=bins)
        profile = np.full(bins, np.nan)
        profile[count > 0] = total[count > 0] / count[count > 0]
        profiles.append(profile)
    forward_profile, backward_profile = profiles
    cogging = (forward_profile + backward_profile) / 2
    friction = (forward_profile - backward_profile) / 2
    centers = (np.arange(bins) + 0.5) * bin_deg
    valid = ~np.isnan(cogging)
    result: dict[str, Any] = {
        "low_speed_dps": low,
        "angle_deg": centers,
        "cogging_a": cogging,
        "friction_a": friction,
        "coverage": float(valid.mean()),
        "harmonics": [],
    }
    if valid.mean() >= 0.8:
        filled = np.interp(centers, centers[valid], cogging[valid], period=360.0)
        spectrum = np.abs(np.fft.rfft(filled - filled.mean())) / len(filled) * 2
        order = np.argsort(spectrum[1:])[::-1][:3] + 1
        result["harmonics"] = [(int(k), float(spectrum[k])) for k in order]
        result["spectrum"] = spectrum
    return result


DEFAULT_HARMONICS = (14, 28, 42, 56, 168)  # per mechanical revolution; 14 is the pole-pair count, 168 the cogging


@dataclass(frozen=True)
class HarmonicFit:
    """Harmonics of iq against shaft angle in one constant-speed segment.

    iq = mean + sum over h of amplitude_h * cos(h * theta - phase_h), theta the shaft angle in rad.
    """

    segment: int
    speed_cmd_dps: float
    revolutions: float
    spacing_deg: float  # median angle step between iq samples
    mean_a: float
    amplitudes_a: dict[int, float]
    phases_deg: dict[int, float]
    reliable: dict[int, bool]  # False if the sampling is too coarse to resolve that harmonic
    residual_std_a: float


def fit_harmonics(
    rows: list[dict[str, Any]], settle_s: float, harmonics: tuple[int, ...] = DEFAULT_HARMONICS
) -> list[HarmonicFit]:
    """Least-squares fit of the given harmonics to iq against shaft angle, per segment.

    This works directly on the samples, so it does not need the angle bins to be filled. A
    harmonic h is marked unreliable if the angle step between samples exceeds 80 % of half
    its period (180 / h degrees), i.e. the sampling is close to or below the Nyquist limit.
    """
    import numpy as np

    fits = []
    for segment in sorted({int(r["trial"]) for r in rows}):
        t_iq, iq = _series(rows, segment, "steady", "reply", "iq_a", settle_s)
        t_angle, angle = _series(rows, segment, "steady", "angle", "angle_fine_deg", settle_s)
        _, cmd = _series(rows, segment, "steady", "cmd", "speed_cmd_dps")
        if len(iq) < 20 or len(angle) < 20 or not cmd:
            continue
        angle_at_iq = np.interp(t_iq, t_angle, angle)
        theta = np.deg2rad(angle_at_iq)
        columns = [np.ones_like(theta)]
        for h in harmonics:
            columns += [np.cos(h * theta), np.sin(h * theta)]
        design = np.stack(columns, axis=1)
        solution, *_ = np.linalg.lstsq(design, np.array(iq), rcond=None)
        spacing = float(np.median(np.abs(np.diff(angle_at_iq))))
        amplitudes, phases, reliable = {}, {}, {}
        for k, h in enumerate(harmonics):
            cos_coefficient, sin_coefficient = solution[1 + 2 * k], solution[2 + 2 * k]
            amplitudes[h] = float(np.hypot(cos_coefficient, sin_coefficient))
            phases[h] = float(np.degrees(np.arctan2(sin_coefficient, cos_coefficient)))
            reliable[h] = spacing <= 0.8 * 180.0 / h
        fits.append(
            HarmonicFit(
                segment=segment,
                speed_cmd_dps=cmd[-1],
                revolutions=float((angle_at_iq.max() - angle_at_iq.min()) / 360.0),
                spacing_deg=spacing,
                mean_a=float(solution[0]),
                amplitudes_a=amplitudes,
                phases_deg=phases,
                reliable=reliable,
                residual_std_a=float(np.std(np.array(iq) - design @ solution)),
            )
        )
    return fits


def cogging_harmonics(
    rows: list[dict[str, Any]],
    settle_s: float,
    max_speed_dps: float = 100.0,
    harmonics: tuple[int, ...] = DEFAULT_HARMONICS,
) -> list[tuple[int, float, float]]:
    """Cogging (position-dependent) torque current as harmonics of the absolute shaft angle.

    Averages the harmonic coefficients over the slow constant-speed segments, forward and backward
    (friction only changes the mean). Returns (harmonic, amplitude A, phase rad) with
    iq_cogging = sum amplitude * cos(harmonic * theta - phase), theta the multi-turn shaft angle in rad.
    Harmonics that a segment's sampling cannot resolve are left out of its average.
    """
    import cmath

    fits = [f for f in fit_harmonics(rows, settle_s, harmonics) if abs(f.speed_cmd_dps) <= max_speed_dps]
    result = []
    for h in harmonics:
        coefficients = [
            f.amplitudes_a[h] * cmath.exp(1j * math.radians(f.phases_deg[h])) for f in fits if f.reliable[h]
        ]
        if coefficients:
            mean = sum(coefficients) / len(coefficients)
            result.append((h, abs(mean), cmath.phase(mean)))
    return result


def write_cogging_table(path: Path, harmonics: list[tuple[int, float, float]]) -> None:
    rows = [{"harmonic": h, "amplitude_a": f"{a:.5f}", "phase_rad": f"{p:.5f}"} for h, a, p in harmonics]
    write_rows(path, ["harmonic", "amplitude_a", "phase_rad"], rows)


def plot_cogging(rows: list[dict[str, Any]], settle_s: float, harmonics: list[tuple[int, float, float]], png_path: Path) -> None:
    """Measured cogging profile (iq against absolute angle) with the harmonic reconstruction."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    cogging = cogging_map(rows, settle_s)
    if cogging is None:
        raise ValueError("the traces contain no forward and backward low-speed segments")
    angle = cogging["angle_deg"]
    theta = np.deg2rad(angle)
    model = sum(a * np.cos(h * theta - p) for h, a, p in harmonics)
    fig, (full, zoom) = plt.subplots(2, 1, figsize=(9, 6.5), constrained_layout=True)
    for ax, span in ((full, (0, 360)), (zoom, (0, 60))):
        inside = (angle >= span[0]) & (angle <= span[1])
        ax.plot(angle[inside], cogging["cogging_a"][inside], ".", ms=3, color="0.35", label="measured (mean of forward and backward)")
        ax.plot(angle[inside], model[inside], "-", lw=1.3, color="#0072BD", label="harmonics " + ", ".join(str(h) for h, _, _ in harmonics))
        ax.set_xlim(span)
        ax.set_ylabel("cogging torque current [A]")
        ax.grid(alpha=0.3)
    zoom.set_xlabel("absolute shaft angle [deg]")
    full.legend(loc="upper right", fontsize=8)
    full.set_title(f"Cogging torque at {cogging['low_speed_dps']:.0f} deg/s, coverage {100 * cogging['coverage']:.0f} %")
    png_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(png_path, dpi=130)
    plt.close(fig)


SUMMARY_FIELDS = [
    "trial", "direction", "status", "i_break_cmd_a", "i_break_iq_a", "angle_start_deg", "angle_break_deg", "angle_end_deg",
]


def result_row(result: TrialResult) -> dict[str, Any]:
    return {field: ("" if getattr(result, field) is None else getattr(result, field)) for field in SUMMARY_FIELDS}


def summarize_results(results: list[TrialResult]) -> str:
    lines = []
    for direction, name in ((1, "positive"), (-1, "negative")):
        values = [abs(r.i_break_cmd_a) for r in results if r.direction == direction and r.i_break_cmd_a is not None]
        if values:
            spread = statistics.pstdev(values) if len(values) > 1 else 0.0
            lines.append(
                f"{name}: breakaway current mean {statistics.mean(values):.3f} A, "
                f"min {min(values):.3f}, max {max(values):.3f}, std {spread:.3f} ({len(values)} trials)"
            )
        else:
            lines.append(f"{name}: no motion detected")
    return "\n".join(lines)


def plot_breakaway(trace_csv: Path, summary_csv: Path, png_path: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    with summary_csv.open(encoding="utf-8") as handle:
        summary = [r for r in csv.DictReader(handle) if r["status"] == "moved"]
    with trace_csv.open(encoding="utf-8") as handle:
        trace = list(csv.DictReader(handle))

    fig, axes = plt.subplots(1, 3, figsize=(15, 4.5))
    ax = axes[0]
    for direction, color, label in ((1, "tab:blue", "positive"), (-1, "tab:red", "negative")):
        xs = [int(r["trial"]) for r in summary if int(r["direction"]) == direction]
        ys = [abs(float(r["i_break_cmd_a"])) for r in summary if int(r["direction"]) == direction]
        ax.plot(xs, ys, "o", color=color, label=label)
        if ys:
            ax.axhline(sum(ys) / len(ys), color=color, linestyle="--", alpha=0.5)
    ax.set_xlabel("trial")
    ax.set_ylabel("breakaway current |iq command| [A]")
    ax.set_title("Breakaway current per trial (dashed: mean)")
    ax.legend()
    ax.grid(True, alpha=0.3)

    ax = axes[1]
    for direction, color in ((1, "tab:blue"), (-1, "tab:red")):
        xs = [float(r["angle_start_deg"]) % 360 for r in summary if int(r["direction"]) == direction]
        ys = [abs(float(r["i_break_cmd_a"])) for r in summary if int(r["direction"]) == direction]
        ax.plot(xs, ys, "o", color=color)
    ax.set_xlabel("shaft angle at start modulo 360 [deg]")
    ax.ticklabel_format(useOffset=False)
    ax.set_ylabel("breakaway current [A]")
    ax.set_title("Position dependence (cogging)")
    ax.grid(True, alpha=0.3)

    ax = axes[2]
    for trial in sorted({int(r["trial"]) for r in trace})[:8]:
        rows = [r for r in trace if int(r["trial"]) == trial and r["phase"] == "ramp"]
        cmd = [(float(r["t_s"]), float(r["iq_cmd_a"])) for r in rows if r["kind"] == "cmd"]
        ang = [(float(r["t_s"]), float(r["angle_fine_deg"])) for r in rows if r["kind"] == "angle"]
        if not cmd or not ang:
            continue
        sign = 1 if cmd[-1][1] >= 0 else -1
        base = ang[0][1]
        times = [t for t, _ in cmd]
        xs, ys = [], []
        for t, a in ang:
            k = bisect.bisect_right(times, t) - 1
            if k >= 0:
                xs.append(abs(cmd[k][1]))
                ys.append(sign * (a - base))
        ax.plot(xs, ys, label=f"trial {trial}")
    ax.set_xlabel("|current command| [A]")
    ax.set_ylabel("angle change in the ramp direction [deg]")
    ax.set_title("Displacement vs current (cogging spring)")
    ax.legend(fontsize=7)
    ax.grid(True, alpha=0.3)

    fig.tight_layout()
    png_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(png_path, dpi=130)
    plt.close(fig)


def summarize_sweep(rows: list[dict[str, Any]], settle_s: float) -> str:
    stats = segment_stats(rows, settle_s)
    lines = ["segment  speed command  speed measured  iq mean +/- std  samples  steady"]
    for s in stats:
        lines.append(
            f"{s.segment:7d}  {s.speed_cmd_dps:+11.0f}  {s.speed_mean_dps:+13.1f}  "
            f"{s.iq_mean_a:+8.3f} +/- {s.iq_std_a:.3f}  {s.samples:7d}  {'yes' if is_steady(s) else 'NO (still accelerating)'}"
        )
    try:
        coulomb, viscous, rms = fit_friction(steady_segments(stats))
        lines.append(
            f"fit iq = {coulomb:.3f} A * sign(speed) + {viscous * 1000:.3f} A per 1000 dps * speed, rms {rms * 1000:.1f} mA"
        )
    except ValueError as exc:
        lines.append(f"no friction fit: {exc}")
    cogging = cogging_map(rows, settle_s)
    if cogging is None:
        lines.append("no cogging map (needs forward and backward segments with angle data)")
    else:
        lines.append(
            f"cogging map at {cogging['low_speed_dps']:.0f} dps: coverage {100 * cogging['coverage']:.0f} % of 360 deg"
        )
        for harmonic, amplitude in cogging["harmonics"]:
            lines.append(f"  harmonic {harmonic} per revolution (period {360 / harmonic:.2f} deg): amplitude {amplitude:.3f} A")
    fits = fit_harmonics(rows, settle_s)
    if fits:
        harmonics = list(fits[0].amplitudes_a)
        lines.append("harmonics of iq against angle, per segment (amplitude in A; ~ = sampling too coarse to resolve)")
        lines.append("segment  speed  revs  step[deg]  mean[A]  " + "  ".join(f"h{h:<5d}" for h in harmonics) + "  phase h14 [deg]")
        for f in fits:
            cells = "  ".join(
                f"{f.amplitudes_a[h]:.3f}{'' if f.reliable[h] else '~'}".ljust(6) for h in harmonics
            )
            phase = f"{f.phases_deg[14]:+.0f}" if 14 in f.phases_deg else ""
            lines.append(
                f"{f.segment:7d}  {f.speed_cmd_dps:+5.0f}  {f.revolutions:4.1f}  {f.spacing_deg:9.2f}  {f.mean_a:+7.3f}  {cells}  {phase}"
            )
    return "\n".join(lines)


def plot_sweep(trace_csv: Path, png_path: Path, settle_s: float = 1.0) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    with trace_csv.open(encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    stats = segment_stats(rows, settle_s)
    fig, axes_grid = plt.subplots(2, 2, figsize=(13, 9))
    axes = axes_grid.ravel()

    ax = axes[0]
    steady = [s for s in stats if is_steady(s)]
    moving = [s for s in stats if not is_steady(s)]
    ax.errorbar(
        [s.speed_mean_dps for s in steady], [s.iq_mean_a for s in steady], yerr=[s.iq_std_a for s in steady],
        fmt="o", capsize=3, label="steady-state mean +/- std (ripple)",
    )
    if moving:
        ax.plot([s.speed_mean_dps for s in moving], [s.iq_mean_a for s in moving], "o", mfc="white", color="tab:gray",
                label="segments that never held the speed (not used)")
    try:
        coulomb, viscous, _ = fit_friction(steady)
        speeds = np.linspace(min(s.speed_mean_dps for s in steady), max(s.speed_mean_dps for s in steady), 200)
        ax.plot(speeds, coulomb * np.sign(speeds) + viscous * speeds, "--", label=f"Coulomb {coulomb:.3f} A, viscous {viscous * 1000:.3f} A per 1000 dps")
    except ValueError:
        pass
    ax.axhline(0, color="k", linewidth=0.5)
    ax.axvline(0, color="k", linewidth=0.5)
    ax.set_xlabel("speed [deg/s]")
    ax.set_ylabel("torque current iq [A]")
    ax.set_title("Friction curve (cogging averaged out)")
    ax.legend(fontsize=7)
    ax.grid(True, alpha=0.3)

    cogging = cogging_map(rows, settle_s)
    ax = axes[1]
    if cogging is not None:
        ax.plot(cogging["angle_deg"], cogging["cogging_a"], label="cogging (half sum)")
        ax.plot(cogging["angle_deg"], cogging["friction_a"], label="friction (half difference)", alpha=0.7)
        ax.set_xlabel("shaft angle modulo 360 [deg]")
        ax.set_ylabel("iq [A]")
        ax.set_title(f"Cogging map at {cogging['low_speed_dps']:.0f} deg/s")
        ax.legend(fontsize=7)
    ax.grid(True, alpha=0.3)

    ax = axes[2]
    if cogging is not None and "spectrum" in cogging:
        spectrum = cogging["spectrum"]
        ax.stem(np.arange(1, len(spectrum)), spectrum[1:], basefmt=" ")
        ax.set_xlabel("harmonic per revolution")
        ax.set_ylabel("amplitude [A]")
        ax.set_title("Cogging spectrum")
    ax.grid(True, alpha=0.3)

    ax = axes[3]
    fits = fit_harmonics(rows, settle_s)
    if fits:
        for k, h in enumerate(fits[0].amplitudes_a):
            color = f"C{k}"
            for direction, style in ((1, "-"), (-1, "--")):
                group = [f for f in fits if (f.speed_cmd_dps > 0) == (direction > 0)]
                xs = [abs(f.speed_cmd_dps) for f in group]
                ys = [f.amplitudes_a[h] for f in group]
                ax.plot(xs, ys, style, color=color, label=f"h{h}" if direction == 1 else None)
                ax.plot(
                    [x for x, f in zip(xs, group) if not f.reliable[h]],
                    [y for y, f in zip(ys, group) if not f.reliable[h]],
                    "o", mfc="white", color=color,
                )
        ax.set_xscale("log")
        ax.set_xlabel("|speed| [deg/s]")
        ax.set_ylabel("harmonic amplitude of iq [A]")
        ax.set_title("Ripple vs speed (solid fwd, dashed bwd, open = sampling too coarse)", fontsize=9)
        ax.legend(fontsize=7)
    ax.grid(True, alpha=0.3)

    fig.tight_layout()
    png_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(png_path, dpi=130)
    plt.close(fig)


def plan_directions(mode: str, count: int) -> list[int]:
    """Direction (+1 or -1) of each ramp: alternating, or all positive, or all negative."""
    if mode == "positive":
        return [1] * count
    if mode == "negative":
        return [-1] * count
    return [1 if k % 2 == 0 else -1 for k in range(count)]


def cmd_breakaway(args: argparse.Namespace) -> int:
    limits = Limits(max_current_a=args.max_current, max_speed_dps=args.max_speed)
    cfg = BreakawayConfig(
        rate_a_per_s=args.rate, max_current_a=args.max_current, move_deg=args.move_deg, move_speed_dps=args.move_speed
    )
    directions = plan_directions(args.direction, args.ramps)
    stem = args.output_prefix or Path("measurements") / "friction" / f"breakaway_{datetime.now():%Y%m%d_%H%M%S}"
    print(
        f"Plan: {len(directions)} ramps ({args.direction}), {cfg.rate_a_per_s} A/s up to {cfg.max_current_a} A, "
        f"motion = {cfg.move_deg} deg; output prefix {stem}"
    )
    if args.dry_run:
        return 0
    if not args.yes and input("Is the motor clamped with a free shaft and nothing else on the bus? [y/N] ").lower() != "y":
        print("Aborted.")
        return 1

    bus = rmd_can.open_bus(args.interface, args.channel, args.bitrate)
    rows: list[dict[str, Any]] = []
    results: list[TrialResult] = []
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
        for trial, direction in enumerate(directions):
            result = run_breakaway_trial(bus, args.id, trial, direction, cfg, limits, rows)
            results.append(result)
            print(f"trial {trial:2d} dir {direction:+d}: {result.status}, i_break {result.i_break_cmd_a}")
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
            trace_path = Path(f"{stem}_trace.csv")
            summary_path = Path(f"{stem}_summary.csv")
            write_rows(trace_path, TRACE_FIELDS, rows)
            write_rows(summary_path, SUMMARY_FIELDS, [result_row(r) for r in results])
            print(f"Wrote {trace_path} and {summary_path}")
            print(summarize_results(results))
            if results and not args.no_plot:
                png = Path(f"{stem}.png")
                plot_breakaway(trace_path, summary_path, png)
                print(f"Wrote {png}")
    return return_code


def cmd_sweep(args: argparse.Namespace) -> int:
    cfg = SweepConfig(
        speeds_dps=tuple(args.speeds),
        revs=args.revs,
        min_s=args.min_seconds,
        accel_dps2=args.accel,
    )
    plan = sweep_plan(cfg)
    limits = Limits(max_speed_dps=1.5 * max(abs(s) for s in plan) + 100.0)
    total_s = sum(
        cfg.baseline_s + 2 * abs(s) / cfg.accel_dps2 + steady_duration_s(s, cfg) + cfg.rest_s for s in plan
    )
    stem = args.output_prefix or Path("measurements") / "friction" / f"sweep_{datetime.now():%Y%m%d_%H%M%S}"
    print(
        f"Plan: speeds {plan} deg/s, setpoint ramp {cfg.accel_dps2} deg/s^2, abort above {limits.max_speed_dps:.0f} deg/s "
        f"or {args.max_iq} A, about {total_s:.0f} s; output prefix {stem}"
    )
    if args.dry_run:
        return 0
    if not args.yes and input("Is the motor clamped with a free shaft, hands clear, and nothing else on the bus? [y/N] ").lower() != "y":
        print("Aborted.")
        return 1

    bus = rmd_can.open_bus(args.interface, args.channel, args.bitrate)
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
        for segment, speed in enumerate(plan):
            print(f"segment {segment}: {speed:+.0f} deg/s")
            run_sweep_segment(bus, args.id, segment, speed, cfg, limits, args.max_iq, rows)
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
            trace_path = Path(f"{stem}_trace.csv")
            write_rows(trace_path, TRACE_FIELDS, rows)
            print(f"Wrote {trace_path}")
            print(summarize_sweep(rows, cfg.settle_s))
            if not args.no_plot:
                png = Path(f"{stem}.png")
                plot_sweep(trace_path, png, cfg.settle_s)
                print(f"Wrote {png}")
    return return_code


def cmd_plot(args: argparse.Namespace) -> int:
    stem = str(args.prefix)
    png = Path(f"{stem}.png")
    if Path(f"{stem}_summary.csv").exists():
        plot_breakaway(Path(f"{stem}_trace.csv"), Path(f"{stem}_summary.csv"), png)
    else:
        plot_sweep(Path(f"{stem}_trace.csv"), png)
    print(f"Wrote {png}")
    return 0


def cmd_report(args: argparse.Namespace) -> int:
    rows = load_traces(args.prefix)
    print(summarize_sweep(rows, args.settle))
    return 0


def cmd_curve(args: argparse.Namespace) -> int:
    rows = load_traces(args.prefix)
    segments = segment_stats(rows, args.settle)
    steady = steady_segments(segments)
    rejected = [s for s in segments if not is_steady(s)]
    top_steady = max((abs(s.speed_mean_dps) for s in steady), default=0.0)
    ramps = ramp_points(rows, bin_dps=args.bin, kt_over_j=args.kt_over_j, above_dps=top_steady)
    stats = steady + ramps
    print(
        f"{len(steady)} steady segments up to {top_steady:.0f} dps, {len(rejected)} segments that never held the speed "
        f"(not used as steady points), {len(ramps)} ramp bins above that (acceleration corrected with Kt/J = {args.kt_over_j:g})"
    )
    print(summarize_curve(stats, args.kt))
    if args.output:
        png, table_csv = Path(f"{args.output}.png"), Path(f"{args.output}.csv")
    else:
        png, table_csv = Path("docs/figures/friction_curve.png"), Path("measurements/friction/friction_curve.csv")
    png.parent.mkdir(parents=True, exist_ok=True)
    plot_curve(stats, png, args.kt)
    write_friction_table(table_csv, friction_table(stats), args.kt)
    print(f"Wrote {png} and {table_csv}")
    return 0


def cmd_cogging(args: argparse.Namespace) -> int:
    rows = load_traces(args.prefix)
    harmonics = cogging_harmonics(rows, args.settle, args.max_speed, tuple(args.harmonics))
    if not harmonics:
        print("No harmonic could be resolved; use slower segments.")
        return 1
    print("harmonic  amplitude [A]  phase [rad]   (iq = sum amplitude * cos(harmonic * theta - phase), theta absolute)")
    for h, amplitude, phase in harmonics:
        print(f"{h:8d}  {amplitude:12.4f}  {phase:11.4f}")
    table = args.output or Path("measurements/friction/cogging.csv")
    png = Path("docs/figures/cogging.png")
    write_cogging_table(table, harmonics)
    plot_cogging(rows, args.settle, harmonics, png)
    print(f"Wrote {table} and {png}")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    run = sub.add_parser("breakaway", help="step 1: ramp the current until the shaft moves")
    run.add_argument("--interface", default="pcan")
    run.add_argument("--channel", default="PCAN_USBBUS1")
    run.add_argument("--bitrate", type=int, default=1_000_000)
    run.add_argument("--id", type=int, default=1)
    run.add_argument("--ramps", type=int, default=10, help="number of ramps in total")
    run.add_argument(
        "--direction",
        choices=["alternate", "positive", "negative"],
        default="alternate",
        help="alternating ramps return to the same positions; one direction walks the shaft forward",
    )
    run.add_argument("--rate", type=float, default=0.2, help="current ramp in A/s")
    run.add_argument("--max-current", type=float, default=0.6, help="ramp limit in A")
    run.add_argument("--move-deg", type=float, default=0.1, help="angle change that counts as motion")
    run.add_argument("--move-speed", type=float, default=0.0, help="speed in deg/s that also counts as motion (0 = off)")
    run.add_argument("--max-speed", type=float, default=300.0, help="abort above this speed in deg/s")
    run.add_argument("--release-brake", action="store_true")
    run.add_argument("--dry-run", action="store_true")
    run.add_argument("--yes", action="store_true")
    run.add_argument("--no-plot", action="store_true")
    run.add_argument("--output-prefix", type=Path, help="default: measurements/friction/breakaway_<time>")
    run.set_defaults(func=cmd_breakaway)

    sweep = sub.add_parser("sweep", help="step 2: constant-speed sweeps for Coulomb, viscous friction and cogging")
    sweep.add_argument("--interface", default="pcan")
    sweep.add_argument("--channel", default="PCAN_USBBUS1")
    sweep.add_argument("--bitrate", type=int, default=1_000_000)
    sweep.add_argument("--id", type=int, default=1)
    sweep.add_argument("--speeds", type=float, nargs="+", default=[20.0, 50.0, 100.0, 200.0, 300.0], help="speeds in deg/s, each run forward and backward")
    sweep.add_argument("--revs", type=float, default=1.0, help="revolutions of steady data per segment")
    sweep.add_argument("--min-seconds", type=float, default=3.0)
    sweep.add_argument(
        "--accel", type=float, default=450.0,
        help="setpoint ramp in deg/s^2; the motor's speed loop only manages about 500, so a faster ramp never holds the speed",
    )
    sweep.add_argument("--max-iq", type=float, default=2.0, help="abort above this torque current in A")
    sweep.add_argument("--release-brake", action="store_true")
    sweep.add_argument("--dry-run", action="store_true")
    sweep.add_argument("--yes", action="store_true")
    sweep.add_argument("--no-plot", action="store_true")
    sweep.add_argument("--output-prefix", type=Path, help="default: measurements/friction/sweep_<time>")
    sweep.set_defaults(func=cmd_sweep)

    plot = sub.add_parser("plot", help="redraw the plot from <prefix>_trace.csv and <prefix>_summary.csv")
    plot.add_argument("prefix", type=Path)
    plot.set_defaults(func=cmd_plot)

    report = sub.add_parser("report", help="print the sweep summary (friction fit, cogging, harmonics) from <prefix>_trace.csv")
    report.add_argument("prefix", type=Path, nargs="+", help="one or more sweep prefixes; their segments are merged")
    report.add_argument("--settle", type=float, default=1.0, help="seconds at the start of each steady phase to skip")
    report.set_defaults(func=cmd_report)

    curve = sub.add_parser("curve", help="friction curve over one or more sweeps: table, fits and a plot, for the simulation")
    curve.add_argument("prefix", type=Path, nargs="+", help="sweep prefixes, for example a low-speed and a high-speed run")
    curve.add_argument("--settle", type=float, default=1.0)
    curve.add_argument("--kt", type=float, default=0.2432, help="N*m per A used for the torque axis (back-EMF derived model value, not measured)")
    curve.add_argument("--kt-over-j", type=float, default=1100.0, help="rad/s^2 per A, to remove the acceleration part from iq on the ramps (pulse tests)")
    curve.add_argument("--bin", type=float, default=100.0, help="speed bin width in deg/s for the ramp data")
    curve.add_argument("--output", type=Path, help="output prefix for the PNG and CSV (default: docs/figures/friction_curve.png and measurements/friction/friction_curve.csv)")
    curve.set_defaults(func=cmd_curve)

    cogging = sub.add_parser("cogging", help="cogging torque as harmonics of the absolute shaft angle, from slow sweeps")
    cogging.add_argument("prefix", type=Path, nargs="+", help="sweep prefixes that contain slow segments, e.g. measurements/friction/sweep_low")
    cogging.add_argument("--settle", type=float, default=1.0)
    cogging.add_argument("--max-speed", type=float, default=100.0, help="use segments up to this speed in deg/s")
    cogging.add_argument("--harmonics", type=int, nargs="+", default=list(DEFAULT_HARMONICS), help="harmonics per revolution to fit")
    cogging.add_argument("--output", type=Path, help="CSV path (default: measurements/friction/cogging.csv)")
    cogging.set_defaults(func=cmd_cogging)

    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
