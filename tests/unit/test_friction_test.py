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


class FrictionMotor:
    """Virtual motor with a breakaway current: it only turns when |current command| exceeds it.

    Like the real motor, it ignores a command that arrives within 2 ms of the previous one.
    """

    def __init__(self, channel: str, i_break_a: float, speed_noise_dps: float = 0.0) -> None:
        self.bus = can.Bus(interface="virtual", channel=channel)
        self.i_break_a = i_break_a
        self.speed_noise_dps = speed_noise_dps
        self._noise_sign = 1
        self.angle_deg = 10.0
        self.speed_dps = 0.0
        self.cmd_a = 0.0
        self._last = time.perf_counter()
        self._last_command = -1.0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run)
        self._thread.start()

    def _advance(self) -> None:
        now = time.perf_counter()
        dt, self._last = now - self._last, now
        if abs(self.cmd_a) > self.i_break_a:
            self.speed_dps += math.copysign(abs(self.cmd_a) - self.i_break_a, self.cmd_a) * 20000 * dt
        else:
            self.speed_dps = 0.0
        self.angle_deg += self.speed_dps * dt

    def _run(self) -> None:
        while not self._stop.is_set():
            msg = self.bus.recv(0.02)
            if msg is None or msg.arbitration_id != 0x141:
                continue
            arrival = msg.timestamp  # send time, so thread scheduling does not distort the gap
            if arrival - self._last_command < 0.002:
                continue
            self._last_command = arrival
            data = bytes(msg.data)
            if data[0] == rmd_can.CMD_TORQUE:
                self.cmd_a = struct.unpack_from("<h", data, 4)[0] / 100
                self._advance()
                self._noise_sign = -self._noise_sign
                speed = round(self.speed_dps + self._noise_sign * self.speed_noise_dps)
                reply = bytes([rmd_can.CMD_TORQUE, 25]) + struct.pack(
                    "<hhh", round(self.cmd_a * 80), speed, round(self.angle_deg)
                )
            elif data[0] == rmd_can.CMD_READ_ANGLE:
                self._advance()
                reply = bytes([rmd_can.CMD_READ_ANGLE, 0, 0, 0]) + struct.pack("<i", round(self.angle_deg * 100))
            elif data[0] == rmd_can.CMD_SHUTDOWN:
                self.cmd_a = 0.0
                reply = data
            else:
                continue
            self.bus.send(can.Message(arbitration_id=0x241, data=reply, is_extended_id=False))

    def close(self) -> None:
        self._stop.set()
        self._thread.join()
        self.bus.shutdown()


FAST = friction.BreakawayConfig(
    rate_a_per_s=2.0, max_current_a=0.5, move_deg=0.2, baseline_s=0.1, hold_s=0.05, rest_s=0.05
)


def _run_trials(
    channel: str,
    i_break_a: float,
    cfg: friction.BreakawayConfig,
    directions: list[int],
    speed_noise_dps: float = 0.0,
):
    host = can.Bus(interface="virtual", channel=channel)
    motor = FrictionMotor(channel, i_break_a, speed_noise_dps)
    rows: list[dict] = []
    try:
        results = [
            friction.run_breakaway_trial(host, 1, k, d, cfg, Limits(max_speed_dps=2000.0), rows)
            for k, d in enumerate(directions)
        ]
    finally:
        motor.close()
        host.shutdown()
    return results, rows


def test_breakaway_current_is_found_in_both_directions() -> None:
    results, rows = _run_trials("friction_ok", 0.15, FAST, [1, -1])
    positive, negative = results
    assert positive.status == negative.status == "moved"
    assert 0.15 < positive.i_break_cmd_a < 0.25
    assert -0.25 < negative.i_break_cmd_a < -0.15
    assert positive.angle_end_deg > positive.angle_start_deg
    assert negative.angle_end_deg < negative.angle_start_deg
    assert {r["kind"] for r in rows} == {"cmd", "reply", "angle"}


def test_angle_requests_too_close_to_commands_are_detected() -> None:
    cfg = friction.BreakawayConfig(rate_a_per_s=2.0, max_current_a=0.5, baseline_s=0.1, period_s=0.003)
    with pytest.raises(friction.TestAbort):
        _run_trials("friction_close", 0.15, cfg, [1])


def test_ramp_directions_can_alternate_or_stay_in_one_direction() -> None:
    assert friction.plan_directions("alternate", 4) == [1, -1, 1, -1]
    assert friction.plan_directions("positive", 3) == [1, 1, 1]
    assert friction.plan_directions("negative", 2) == [-1, -1]


def test_speed_flicker_at_standstill_is_not_mistaken_for_motion() -> None:
    cfg = friction.BreakawayConfig(rate_a_per_s=2.0, max_current_a=0.3, baseline_s=0.1, hold_s=0.05, rest_s=0.05)
    results, _ = _run_trials("friction_noise", 5.0, cfg, [1], speed_noise_dps=10.0)
    assert results[0].status == "no_motion"


def test_no_motion_is_reported_when_the_limit_is_too_low() -> None:
    results, _ = _run_trials("friction_none", 5.0, FAST, [1])
    assert results[0].status == "no_motion"
    assert results[0].i_break_cmd_a is None


def test_files_and_plot_are_written(tmp_path: Path) -> None:
    results, rows = _run_trials("friction_files", 0.15, FAST, [1, -1, 1, -1])
    stem = tmp_path / "breakaway"
    friction.write_rows(Path(f"{stem}_trace.csv"), friction.TRACE_FIELDS, rows)
    friction.write_rows(Path(f"{stem}_summary.csv"), friction.SUMMARY_FIELDS, [friction.result_row(r) for r in results])
    friction.plot_breakaway(Path(f"{stem}_trace.csv"), Path(f"{stem}_summary.csv"), Path(f"{stem}.png"))
    assert Path(f"{stem}.png").stat().st_size > 5000
    text = friction.summarize_results(results)
    assert "positive: breakaway current mean" in text and "negative: breakaway current mean" in text
