"""Fixtures for the tests that talk to the real actuator over CAN.

These tests only run with `pytest --hil` (see tests/conftest.py); the ones that move the shaft also need
`--hil-motion`. Without the flags they are skipped, so the normal test run needs no hardware.

A fixture runs the code before its `yield` as setup and the code after it as teardown, even when the
test fails. scope="session" builds it once per pytest run.
"""

import pytest

import rmd_can
import rmd_session


@pytest.fixture(scope="session")
def bus(request):
    """The open CAN bus, shared by all hardware tests (opened once per pytest run)."""
    interface = request.config.getoption("--hil-interface")
    channel = request.config.getoption("--hil-channel")

    can_bus = rmd_can.open_bus(interface, channel, 1_000_000)
    try:
        yield can_bus
    finally:
        # Runs after the last test, also when a test crashed, so the adapter is always released.
        can_bus.shutdown()


@pytest.fixture(scope="session")
def motor_id(request):
    """The CAN ID of the motor under test (1..32)."""
    return request.config.getoption("--hil-id")


@pytest.fixture
def motor(bus, motor_id):
    """A motor that is awake, healthy and switched off again after the test.

    Why it needs waking: with the 200 ms communication-loss protection set (README, Safety), a motor
    that has been quiet reports a zeroed status 1 (0 V, 0 C) until it receives read requests again.
    """
    rmd_can.stream_status(bus, motor_id, 1.0)  # wake the motor

    # A test result is meaningless on a motor with errors, low supply or high temperature.
    try:
        rmd_session.check_status(bus, motor_id, rmd_session.Limits())
    except rmd_session.TestAbort as error:
        pytest.fail(f"motor not ready: {error}")

    try:
        yield motor_id
    finally:
        rmd_session.shutdown(bus, motor_id)  # output off after every test, even a failed one


@pytest.fixture
def free_motor(bus, motor):
    """The motor with the brake released, for tests that move the shaft; the brake is locked again after.

    Clamp the motor with a free shaft and keep your hands clear before running these tests.
    """
    # Remember the brake state so the motor is left as it was found.
    status = rmd_can.query(bus, motor, rmd_can.CMD_READ_STATUS1, timeout_s=0.2)
    was_released = isinstance(status, rmd_can.Status1) and status.brake_released
    if not was_released:
        rmd_session.release_brake(bus, motor, rmd_session.Limits())
    try:
        yield motor
    finally:
        rmd_session.shutdown(bus, motor)
        if not was_released:
            rmd_session.lock_brake(bus, motor)
