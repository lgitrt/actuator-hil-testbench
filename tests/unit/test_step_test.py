import csv
import struct
import threading
from pathlib import Path

import can
import pytest

import rmd_can
import step_test as step
from rmd_session import TestAbort


class SimpleMotor:
    """Virtual motor: speed mode integrates the command, position mode jumps to the target."""

    def __init__(self, channel: str, start_deg: float = 1000.0) -> None:
        self.bus = can.Bus(interface="virtual", channel=channel)
        self.angle_deg, self.speed_dps = start_deg, 0.0
        self._last = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            msg = self.bus.recv(0.02)
            if msg is None or msg.arbitration_id != 0x141:
                continue
            if self._last is not None:
                self.angle_deg += self.speed_dps * (msg.timestamp - self._last)
            self._last = msg.timestamp
            data = bytes(msg.data)
            if data[0] == rmd_can.CMD_SPEED:
                self.speed_dps = struct.unpack_from("<i", data, 4)[0] / 100
            elif data[0] == rmd_can.CMD_POSITION:
                self.angle_deg, self.speed_dps = struct.unpack_from("<i", data, 4)[0] / 100, 0.0
            elif data[0] == rmd_can.CMD_TORQUE:
                self.speed_dps = 0.0
            if data[0] in (rmd_can.CMD_TORQUE, rmd_can.CMD_SPEED, rmd_can.CMD_POSITION):
                reply = bytes([data[0], 25]) + struct.pack("<hhh", 10, round(self.speed_dps), round(self.angle_deg))
            elif data[0] == rmd_can.CMD_READ_ANGLE:
                reply = bytes([data[0], 0, 0, 0]) + struct.pack("<i", round(self.angle_deg * 100))
            else:
                continue
            self.bus.send(can.Message(arbitration_id=0x241, data=reply, is_extended_id=False))

    def close(self) -> None:
        self._stop.set()
        self._thread.join()
        self.bus.shutdown()


def test_plans_step_up_and_down_and_respect_the_limits() -> None:
    plan = step.build_plan("speed", [300.0])
    assert [s.setpoint for s in plan] == [0.0, 300.0, -300.0, 0.0]
    assert step.setpoint_at(plan, 0.1) == 0.0 and step.setpoint_at(plan, 0.5) == 300.0 and step.setpoint_at(plan, 99.0) == 0.0
    pulses = step.build_plan("current", [0.2, 0.4])
    assert sorted({abs(s.setpoint) for s in pulses}) == [0.0, 0.2, 0.4]
    for mode, too_big in (("current", 2.0), ("speed", 1000.0), ("position", 270.0)):
        with pytest.raises(ValueError):
            step.build_plan(mode, [too_big])


def test_excursion_limit_aborts() -> None:
    step.check_excursion(1030.0, 1000.0, 75.0)
    with pytest.raises(TestAbort):
        step.check_excursion(1100.0, 1000.0, 75.0)


@pytest.mark.parametrize("mode", ["speed", "position"])
def test_run_logs_commands_replies_and_angles_relative_to_the_start(mode: str, monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    monkeypatch.setattr(step, "build_plan", lambda m, a: [step.Segment(0.1, 0.0), step.Segment(0.2, 30.0), step.Segment(0.1, 0.0)])
    host = can.Bus(interface="virtual", channel=f"step_{mode}")
    motor = SimpleMotor(f"step_{mode}")
    rows: list[dict] = []
    info = {"start": 0.0}
    try:
        step.run_mode(host, 1, mode, [30.0], 360.0, 3.0, rows, info)
    finally:
        motor.close()
        host.shutdown()
    assert info["start"] == pytest.approx(1000.0, abs=0.1)
    tidy = step.tidy_rows(rows, mode, info["start"])
    assert {r["kind"] for r in tidy} == {"start", "cmd", "reply", "angle"}
    assert tidy[0]["kind"] == "start" and tidy[0]["angle_deg"] == pytest.approx(1000.0, abs=0.1)
    assert tidy[1]["t_s"] == 0.0
    setpoints = [r["setpoint"] for r in tidy if r["kind"] == "cmd"]
    assert min(setpoints) == 0.0 and max(setpoints) == 30.0  # position setpoints are relative to the start angle
    if mode == "position":
        assert max(r["angle_deg"] for r in tidy if r["kind"] == "angle") == pytest.approx(30.0, abs=0.5)
    path = tmp_path / "step.csv"
    step.write_rows(path, step.CSV_FIELDS, tidy)
    with path.open(newline="") as handle:
        assert next(csv.reader(handle)) == step.CSV_FIELDS
    assert "peak" in step.summarize(tidy)
