"""DUT-CTL-001..003: step responses of the actuator in its torque, speed and position modes.

Each test runs one step_test mode (the same recording as tools/step_test.py), computes the metrics with
tools/step_metrics.py and asserts the limits of the requirement. The limits come from the bench measurements
in measurements/step_*.csv and must match the text in requirements/requirements.yaml.
Run with: python -m pytest tests/hil/test_step_response.py -v --hil --hil-motion
"""

import pytest

import rmd_session
import step_metrics as metrics
import step_test

pytestmark = [pytest.mark.hil, pytest.mark.motion]

MAX_IQ_A = 3.0      # abort limit of the recording
MAX_INSTANT_CURRENT_A = 15.0

CURRENT_STEP_A = 0.4
CURRENT_RISE_FRACTION = 0.8
CURRENT_RISE_LIMIT_S = 0.030
CURRENT_OVERSHOOT_LIMIT_PCT = 25.0

SPEED_STEP_DPS = 300.0
SPEED_SETTLING_BAND_DPS = 30.0
SPEED_SETTLING_LIMIT_S = 1.0
SPEED_ERROR_LIMIT_DPS = 15.0
MAX_SPEED_DPS = 805 * 6.0   # 805 rpm no-load speed of the datasheet

POSITION_STEP_DEG = 45.0
POSITION_SETTLING_BAND_DEG = 0.5
POSITION_SETTLING_LIMIT_S = 0.5
POSITION_ERROR_LIMIT_DEG = 0.02
POSITION_AVERAGE_S = 0.2    # the settled error is the mean angle over the last part of the hold


def record(bus, motor, mode, amplitude, max_speed_dps=360.0):
    """Run one step_test mode; returns the tidy rows (times since the first command) and the step duration."""
    rows, info = [], {"start": 0.0}
    try:
        step_test.run_mode(bus, motor, mode, [amplitude], max_speed_dps, MAX_IQ_A, rows, info)
    except rmd_session.TestAbort as error:
        pytest.fail(f"{mode} recording aborted: {error}")
    # Segment 1 of the plan is the positive step; the metrics are computed over that segment only.
    step_s = step_test.build_plan(mode, [amplitude])[1].duration_s
    return step_test.tidy_rows(rows, mode, info["start"]), step_s


@pytest.mark.req("DUT-CTL-001")
def test_torque_step_response(bus, free_motor):
    rows, step_s = record(bus, free_motor, "current", CURRENT_STEP_A)
    current = metrics.series(rows, "reply", "iq_a")
    t_cmd = metrics.command_time(metrics.series(rows, "cmd", "setpoint"), CURRENT_STEP_A)
    assert t_cmd is not None, "the step command was not sent"

    rise = metrics.rise_time_s(current, t_cmd, CURRENT_STEP_A, CURRENT_RISE_FRACTION)
    assert rise is not None, f"iq never reached {CURRENT_RISE_FRACTION:.0%} of {CURRENT_STEP_A} A"
    assert rise <= CURRENT_RISE_LIMIT_S, f"rise time {rise * 1000:.0f} ms, limit {CURRENT_RISE_LIMIT_S * 1000:.0f} ms"

    overshoot = metrics.overshoot_pct(metrics.window(current, t_cmd, t_cmd + step_s), CURRENT_STEP_A)
    assert overshoot < CURRENT_OVERSHOOT_LIMIT_PCT, f"overshoot {overshoot:.0f} %, limit {CURRENT_OVERSHOOT_LIMIT_PCT:.0f} %"

    peak = max(abs(v) for _, v in current)
    assert peak < MAX_INSTANT_CURRENT_A, f"peak current {peak:.2f} A"


@pytest.mark.req("DUT-CTL-002")
def test_speed_step_response(bus, free_motor):
    rows, step_s = record(bus, free_motor, "speed", SPEED_STEP_DPS)
    speed = metrics.series(rows, "reply", "speed_dps")
    t_cmd = metrics.command_time(metrics.series(rows, "cmd", "setpoint"), SPEED_STEP_DPS)
    assert t_cmd is not None, "the step command was not sent"
    step_end = t_cmd + step_s

    smoothed = metrics.smooth(metrics.window(speed, t_cmd, step_end), 5)  # single replies are noisy by about 20 deg/s
    settling = metrics.settling_time_s(smoothed, t_cmd, SPEED_STEP_DPS, SPEED_SETTLING_BAND_DPS)
    assert settling is not None, f"speed did not settle within +-{SPEED_SETTLING_BAND_DPS:.0f} deg/s of {SPEED_STEP_DPS:.0f} deg/s"
    assert settling <= SPEED_SETTLING_LIMIT_S, f"settling time {settling:.2f} s, limit {SPEED_SETTLING_LIMIT_S} s"

    final = metrics.mean(metrics.window(speed, step_end - 0.3, step_end))
    assert abs(final - SPEED_STEP_DPS) < SPEED_ERROR_LIMIT_DPS, (
        f"steady-state speed {final:.0f} deg/s, error limit {SPEED_ERROR_LIMIT_DPS:.0f} deg/s"
    )
    assert max(abs(v) for _, v in speed) < MAX_SPEED_DPS, "speed above the 805 rpm no-load limit"


@pytest.mark.req("DUT-CTL-003")
def test_position_accuracy(bus, free_motor):
    rows, step_s = record(bus, free_motor, "position", POSITION_STEP_DEG)
    angle = metrics.series(rows, "angle", "angle_deg")
    t_cmd = metrics.command_time(metrics.series(rows, "cmd", "setpoint"), POSITION_STEP_DEG)
    assert t_cmd is not None, "the step command was not sent"
    step_end = t_cmd + step_s

    settling = metrics.settling_time_s(
        metrics.window(angle, t_cmd, step_end), t_cmd, POSITION_STEP_DEG, POSITION_SETTLING_BAND_DEG
    )
    assert settling is not None, f"angle did not settle within +-{POSITION_SETTLING_BAND_DEG} deg of {POSITION_STEP_DEG} deg"
    assert settling <= POSITION_SETTLING_LIMIT_S, f"settling time {settling:.2f} s, limit {POSITION_SETTLING_LIMIT_S} s"

    final = metrics.mean(metrics.window(angle, step_end - POSITION_AVERAGE_S, step_end))
    error = abs(final - POSITION_STEP_DEG)
    assert error < POSITION_ERROR_LIMIT_DEG, f"settled position error {error:.3f} deg, limit {POSITION_ERROR_LIMIT_DEG} deg"
