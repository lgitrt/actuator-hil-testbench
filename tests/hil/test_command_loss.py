"""DUT-COM-003: what the actuator does when the command stream stops (protection time, command 0xB3).

Each test writes the protection time it needs to the motor's ROM, spins the shaft at 90 deg/s, sends nothing
for 3 s and measures how far the shaft travelled. The motor is left with the 200 ms protection set.
Run with: python -m pytest tests/hil/test_comm_loss.py -v --hil --hil-motion
"""

import pytest

import comm_loss_test
import rmd_session

pytestmark = [pytest.mark.hil, pytest.mark.motion]

SPEED_DPS = 90.0
GAP_S = 3.0
PROTECTION_MS = 200
MAX_RUN_ON_S = 1.0          # protected: the shaft keeps moving at most this long after the last command
MIN_RUN_ON_FRACTION = 0.8   # unprotected: the shaft keeps moving for at least this part of the gap


def run_gap(bus, motor, protection_ms):
    """Store the protection time in the motor, then spin, go silent for GAP_S and measure the run-on."""
    assert comm_loss_test.set_comm_timeout(bus, motor, protection_ms) is not None, "protection time not acknowledged"
    limits = rmd_session.Limits(max_speed_dps=2 * SPEED_DPS + 50.0)
    return comm_loss_test.run_gap_test(bus, motor, SPEED_DPS, GAP_S, limits, [])


@pytest.fixture
def restore_protection(bus, motor):
    """After the test, put the 200 ms protection back: it is the state this bench motor is normally left in."""
    yield
    rmd_session.shutdown(bus, motor)  # the unprotected motor would keep running at the last speed
    comm_loss_test.set_comm_timeout(bus, motor, PROTECTION_MS)


@pytest.mark.req("DUT-COM-003")
def test_motor_stops_when_commands_stop_with_protection_set(bus, free_motor):
    result = run_gap(bus, free_motor, PROTECTION_MS)
    assert result.answered, "the motor did not answer after the gap"
    # run_on_s: how long the shaft kept moving at the commanded speed after the last command.
    run_on = comm_loss_test.run_on_s(result)
    assert run_on < MAX_RUN_ON_S, (
        f"shaft kept moving {run_on:.2f} s ({result.displacement_deg:.0f} deg) with the {PROTECTION_MS} ms protection"
    )
    assert result.resumed, "the motor did not accept speed commands again after the protection fired"


@pytest.mark.req("DUT-COM-003")
def test_motor_keeps_moving_when_commands_stop_with_protection_off(bus, free_motor, restore_protection):
    result = run_gap(bus, free_motor, 0)
    assert result.answered, "the motor did not answer after the gap"
    run_on = comm_loss_test.run_on_s(result)
    assert run_on >= MIN_RUN_ON_FRACTION * result.elapsed_s, (
        f"shaft stopped after {run_on:.2f} s of the {result.elapsed_s:.2f} s gap although the protection is off"
    )
