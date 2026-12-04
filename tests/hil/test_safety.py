"""DUT-SAF-001: the motor stops driving the shaft after a shutdown (0x80) or stop (0x81) command.

The shaft is spun at 180 deg/s, the off command is sent and status 2 is polled until the speed stays below
10 deg/s. A drive that still holds the speed would keep 180 deg/s, so a fall shows that the drive stopped
holding it. The iq value of status 2 cannot be used: after the off command the motor keeps reporting
the last iq (0.22 A frozen for at least 1 s in the bench measurement), so it does not show the current falling.
The measured time includes the 3 ms the motor needs between two frames and the CAN round trip, so it is an upper
bound of the motor's own reaction time.
Run with: python -m pytest tests/hil/test_safety.py -v --hil --hil-motion
"""

import time

import pytest

import rmd_can
import rmd_session
import step_metrics as metrics

pytestmark = [pytest.mark.hil, pytest.mark.motion]

SPEED_DPS = 180.0
RUN_S = 1.0
MIN_RUNNING_FRACTION = 0.8      # the shaft must have reached this part of SPEED_DPS before the off command
STOPPED_DPS = 10.0
OBSERVE_S = 1.0

# The shutdown command removes the torque, so only friction decelerates the shaft (40-120 ms from 180 deg/s).
# The stop command is a controlled stop: the speed loop ramps down with its 500 deg/s^2 limit (about 0.36 s).
OFF_COMMANDS = {
    "shutdown_0x80": (rmd_can.shutdown_command, 0.2),
    "stop_0x81": (rmd_can.stop_command, 0.6),
}


@pytest.mark.req("DUT-SAF-001")
@pytest.mark.parametrize("command", OFF_COMMANDS)
def test_shaft_stops_being_driven_after_off_command(bus, free_motor, command):
    build_frame, limit_s = OFF_COMMANDS[command]
    rows = []
    stream = rmd_session.Stream(bus, free_motor, rmd_session.Limits(max_speed_dps=2 * SPEED_DPS + 50.0), rows)
    stream.mode = "speed"
    try:
        stream.run_phase("run", RUN_S, lambda t: SPEED_DPS, rmd_session.CYCLE_PERIOD_S)
    except rmd_session.TestAbort as error:
        pytest.fail(f"spin-up aborted: {error}")
    last_s = rows[-1]["t_s"]
    running = [r["speed_dps"] for r in rows if r["kind"] == "reply" and r["t_s"] > last_s - 0.3]
    assert running, "no status replies while spinning"
    running_speed = sum(running) / len(running)
    assert running_speed > MIN_RUNNING_FRACTION * SPEED_DPS, f"only {running_speed:.0f} deg/s before the off command"

    time.sleep(rmd_session.COMMAND_PERIOD_S)   # the motor drops a frame that follows another within 3 ms
    t_off = time.perf_counter()
    rmd_can.send_frame(bus, build_frame(free_motor))
    # Poll the speed (one request per 3 ms) and time-stamp each sample relative to the off command.
    samples = []
    while time.perf_counter() - t_off < OBSERVE_S:
        time.sleep(rmd_session.COMMAND_PERIOD_S)
        reply = rmd_can.query(bus, free_motor, rmd_can.CMD_READ_STATUS2, timeout_s=0.02)
        if isinstance(reply, rmd_can.Status2):
            samples.append((time.perf_counter() - t_off, float(reply.speed_dps)))

    assert samples, "no status replies after the off command"
    fall = metrics.time_below_s(samples, 0.0, STOPPED_DPS)
    assert fall is not None, f"speed still {samples[-1][1]:.0f} deg/s {OBSERVE_S} s after the off command"
    assert fall <= limit_s, (
        f"speed took {fall * 1000:.0f} ms to fall below {STOPPED_DPS:g} deg/s, limit {limit_s * 1000:.0f} ms"
    )
