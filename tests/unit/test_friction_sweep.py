import math
import struct
import threading
import time
from pathlib import Path

import can
import pytest

import friction_test as friction
import rmd_can
from rmd_session import Limits


class SpeedMotor:
    """Virtual motor in speed mode with Coulomb and viscous friction plus a cogging ripple.

    iq = coulomb * sign(speed) + viscous * speed + cogging * sin(2 pi * cycles * angle / 360)
    """

    def __init__(self, channel: str, coulomb_a=0.10, viscous_a_per_dps=0.0002, cogging_a=0.05, cycles=12) -> None:
        self.bus = can.Bus(interface="virtual", channel=channel)
        self.coulomb_a, self.viscous, self.cogging_a, self.cycles = coulomb_a, viscous_a_per_dps, cogging_a, cycles
        self.speed_dps = 0.0
        self.angle_deg = 0.0
        self._last = time.perf_counter()
        self._last_command = -1.0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run)
        self._thread.start()

    def _advance(self) -> None:
        now = time.perf_counter()
        self.angle_deg += self.speed_dps * (now - self._last)
        self._last = now

    def _iq(self) -> float:
        sign = math.copysign(1.0, self.speed_dps) if abs(self.speed_dps) > 1e-9 else 0.0
        ripple = self.cogging_a * math.sin(2 * math.pi * self.cycles * self.angle_deg / 360.0)
        return self.coulomb_a * sign + self.viscous * self.speed_dps + ripple

    def _run(self) -> None:
        while not self._stop.is_set():
            msg = self.bus.recv(0.02)
            if msg is None or msg.arbitration_id != 0x141:
                continue
            if msg.timestamp - self._last_command < 0.002:
                continue  # like the real motor, ignore a command that follows another too closely
            self._last_command = msg.timestamp
            data = bytes(msg.data)
            self._advance()
            if data[0] == rmd_can.CMD_SPEED:
                self.speed_dps = struct.unpack_from("<i", data, 4)[0] / 100
                reply = bytes([rmd_can.CMD_SPEED, 25]) + struct.pack(
                    "<hhh", round(self._iq() * 100), round(self.speed_dps), round(self.angle_deg)
                )
            elif data[0] == rmd_can.CMD_READ_ANGLE:
                reply = bytes([rmd_can.CMD_READ_ANGLE, 0, 0, 0]) + struct.pack("<i", round(self.angle_deg * 100))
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


CFG = friction.SweepConfig(
    speeds_dps=(360.0, 720.0), revs=1.0, min_s=0.5, settle_s=0.3, accel_dps2=100000.0, baseline_s=0.05, rest_s=0.05
)


@pytest.fixture(scope="module")
def sweep_rows() -> list[dict]:
    host = can.Bus(interface="virtual", channel="sweep_ok")
    motor = SpeedMotor("sweep_ok")
    rows: list[dict] = []
    try:
        for segment, speed in enumerate(friction.sweep_plan(CFG)):
            friction.run_sweep_segment(host, 1, segment, speed, CFG, Limits(max_speed_dps=2000.0), 2.0, rows)
    finally:
        motor.close()
        host.shutdown()
    return rows


def test_sweep_plan_runs_every_speed_forward_and_backward() -> None:
    assert friction.sweep_plan(CFG) == [360.0, -360.0, 720.0, -720.0]
    assert friction.steady_duration_s(20.0, friction.SweepConfig()) == pytest.approx(19.0)  # one revolution plus settle


def test_friction_fit_recovers_coulomb_and_viscous_parts(sweep_rows: list[dict]) -> None:
    stats = friction.segment_stats(sweep_rows, CFG.settle_s)
    assert len(stats) == 4
    coulomb, viscous, rms = friction.fit_friction(stats)
    assert coulomb == pytest.approx(0.10, abs=0.015)
    assert viscous == pytest.approx(0.0002, abs=0.0001)
    assert rms < 0.03


def test_cogging_map_finds_the_ripple_period(sweep_rows: list[dict]) -> None:
    cogging = friction.cogging_map(sweep_rows, CFG.settle_s, bin_deg=6.0)
    assert cogging is not None and cogging["coverage"] > 0.8
    assert cogging["harmonics"][0][0] == 12
    assert cogging["harmonics"][0][1] == pytest.approx(0.05, abs=0.02)


def test_harmonic_fit_finds_amplitude_and_flags_coarse_sampling(sweep_rows: list[dict]) -> None:
    fits = friction.fit_harmonics(sweep_rows, CFG.settle_s, harmonics=(12, 168))
    assert len(fits) == 4
    for fit in fits:
        assert fit.amplitudes_a[12] == pytest.approx(0.05, abs=0.01)
        assert fit.reliable[12] is True
        assert fit.reliable[168] is False  # 2 deg between samples cannot resolve a 2.14 deg period
        assert fit.revolutions > 0.9
    forward = next(f for f in fits if f.speed_cmd_dps == 360.0)
    backward = next(f for f in fits if f.speed_cmd_dps == -360.0)
    assert forward.mean_a > 0.09 and backward.mean_a < -0.09


def test_cogging_harmonics_recover_amplitude_and_phase_of_the_ripple(sweep_rows: list[dict]) -> None:
    harmonics = friction.cogging_harmonics(sweep_rows, CFG.settle_s, max_speed_dps=1000.0, harmonics=(12, 168))
    assert [h for h, _, _ in harmonics] == [12]  # 168 cannot be resolved at this sampling and is left out
    _, amplitude, phase = harmonics[0]
    assert amplitude == pytest.approx(0.05, abs=0.01)
    assert phase == pytest.approx(math.pi / 2, abs=0.2)  # 0.05 * sin(x) = 0.05 * cos(x - pi/2)


def test_steady_segments_are_told_apart_from_segments_still_accelerating() -> None:
    held = friction.SegmentStats(0, 1000.0, 998.0, 0.22, 0.1, 500, speed_std_dps=12.0)
    ramping = friction.SegmentStats(1, 2000.0, 1300.0, 0.24, 0.1, 500, speed_std_dps=250.0)
    far_below = friction.SegmentStats(2, 3000.0, 1500.0, 0.25, 0.1, 500, speed_std_dps=5.0)
    assert friction.is_steady(held)
    assert not friction.is_steady(ramping)
    assert not friction.is_steady(far_below)
    assert friction.steady_segments([held, ramping, far_below]) == [held]


def _ramp_rows(direction: int, segment: int) -> list[dict]:
    """Replies from a slow speed ramp at 500 deg/s^2 with iq = 0.18 + 4.3e-5 * speed + alpha / (Kt/J)."""
    rows = []
    for k in range(1000):
        t = k * 0.006
        speed = direction * 500.0 * t
        alpha_rad = math.radians(direction * 500.0)
        iq = direction * (0.18 + 4.3e-5 * abs(speed)) + alpha_rad / 1100.0
        rows.append({"trial": segment, "kind": "reply", "t_s": t, "speed_dps": speed, "iq_a": iq})
    return rows


def test_ramp_points_recover_the_friction_curve_in_both_directions() -> None:
    rows = _ramp_rows(1, 0) + _ramp_rows(-1, 1)
    points = friction.ramp_points(rows, bin_dps=200.0, kt_over_j=1100.0, above_dps=400.0)
    assert points and all(p.segment < 0 for p in points)
    assert min(p.speed_mean_dps for p in points) >= 400.0
    for p in points:
        assert p.iq_mean_a == pytest.approx(0.18 + 4.3e-5 * p.speed_mean_dps, abs=0.003)
    fit = friction.fit_friction_model(points)
    assert fit.coulomb_a == pytest.approx(0.18, abs=0.01)
    assert fit.viscous_a_per_dps == pytest.approx(4.3e-5, abs=1e-5)


def test_ramp_points_skip_standstill_and_unaccelerated_samples() -> None:
    constant = [
        {"trial": 0, "kind": "reply", "t_s": k * 0.006, "speed_dps": 800.0, "iq_a": 0.5} for k in range(400)
    ]
    assert friction.ramp_points(constant) == []  # no acceleration: not used


def test_friction_table_fits_and_export(sweep_rows: list[dict], tmp_path: Path) -> None:
    stats = friction.segment_stats(sweep_rows, CFG.settle_s)
    table = friction.friction_table(stats)
    assert [round(t[0] / 360) for t in table] == [1, 2]  # 360 and 720 dps, forward and backward merged
    assert table[0][1] == pytest.approx(0.10 + 0.0002 * 360, abs=0.02)
    assert table[1][1] == pytest.approx(0.10 + 0.0002 * 720, abs=0.02)

    quadratic = friction.fit_friction_model(stats, quadratic=True)
    assert quadratic.segments_used == 4 and quadratic.rms_a < 0.03  # only two distinct speeds, so just a smoke test
    with pytest.raises(ValueError):
        friction.fit_friction_model(stats, max_abs_speed_dps=100.0)  # no segment that slow

    csv_path = tmp_path / "curve.csv"
    friction.write_friction_table(csv_path, table, kt_nm_per_a=0.25)
    header, first = csv_path.read_text().splitlines()[:2]
    assert header == "speed_dps,speed_radps,iq_a,iq_ripple_std_a,torque_nm_at_kt"
    assert float(first.split(",")[4]) == pytest.approx(float(first.split(",")[2]) * 0.25, abs=1e-5)

    friction.plot_curve(stats, tmp_path / "curve.png", 0.25)
    assert (tmp_path / "curve.png").stat().st_size > 5000
    assert "friction curve" in friction.summarize_curve(stats, 0.25)


def test_several_sweeps_are_merged_with_separate_segment_numbers(sweep_rows: list[dict], tmp_path: Path) -> None:
    for name in ("first", "second"):
        friction.write_rows(tmp_path / f"{name}_trace.csv", friction.TRACE_FIELDS, sweep_rows)
    merged = friction.load_traces([tmp_path / "first", tmp_path / "second"])
    assert len({int(r["trial"]) for r in merged}) == 8
    assert len(friction.segment_stats(merged, CFG.settle_s)) == 8


def test_sweep_files_summary_and_plot(sweep_rows: list[dict], tmp_path: Path) -> None:
    trace = tmp_path / "sweep_trace.csv"
    friction.write_rows(trace, friction.TRACE_FIELDS, sweep_rows)
    friction.plot_sweep(trace, tmp_path / "sweep.png", CFG.settle_s)
    assert (tmp_path / "sweep.png").stat().st_size > 5000
    text = friction.summarize_sweep(sweep_rows, CFG.settle_s)
    assert "fit iq" in text and "cogging map" in text and "harmonics of iq against angle" in text


def test_overcurrent_aborts_the_sweep() -> None:
    host = can.Bus(interface="virtual", channel="sweep_overcurrent")
    motor = SpeedMotor("sweep_overcurrent", coulomb_a=3.0)
    try:
        with pytest.raises(friction.TestAbort):
            friction.run_sweep_segment(host, 1, 0, 360.0, CFG, Limits(max_speed_dps=2000.0), 2.0, [])
    finally:
        motor.close()
        host.shutdown()
