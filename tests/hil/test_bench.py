"""BEN-PWR-002: the actuator is supplied within its 12-24 V window.

The test reads the supply voltage the driver reports in status 1. The 18 A fuse of the requirement can only be
checked by inspection.
Run with: python -m pytest tests/hil/test_bench.py -v --hil
"""

import time

import pytest

import rmd_can

pytestmark = pytest.mark.hil

MIN_SUPPLY_V = 12.0
MAX_SUPPLY_V = 24.0
SAMPLES = 20


@pytest.mark.req("BEN-PWR-002")
def test_supply_voltage_is_inside_the_actuator_window(bus, motor):
    voltages = []
    # Sample for about 0.5 s: the reported voltage is the supply as seen by the driver and ripples slightly.
    for _ in range(SAMPLES):
        reply = rmd_can.query(bus, motor, rmd_can.CMD_READ_STATUS1, timeout_s=0.1)
        assert isinstance(reply, rmd_can.Status1), "no status 1 reply"
        voltages.append(reply.voltage_v)
        time.sleep(0.02)
    assert MIN_SUPPLY_V <= min(voltages) and max(voltages) <= MAX_SUPPLY_V, (
        f"supply {min(voltages):.1f}..{max(voltages):.1f} V, window {MIN_SUPPLY_V:g}..{MAX_SUPPLY_V:g} V"
    )
