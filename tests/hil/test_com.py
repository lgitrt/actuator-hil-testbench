"""Hardware tests for the CAN link: DUT-COM-001 and DUT-COM-002 (see requirements/requirements.yaml).

Run them with the motor connected:   python -m pytest tests/hil -v --hil
The invalid-frame test releases the brake and watches the shaft, so it also needs --hil-motion.
"""

import time

import can
import pytest

import rmd_can

pytestmark = pytest.mark.hil          # every test in this file needs the hardware

# Same number as in the DUT-COM-001 text of requirements/requirements.yaml (10 ms).
RESPONSE_LIMIT_S = 0.010

REQUESTS = 50
REPLY_TIMEOUT_S = 0.1       # wait longer than the limit so a slow reply is measured, not lost
PAUSE_S = 0.01              # the motor drops frames that follow another within about 3 ms


@pytest.mark.req("DUT-COM-001")
def test_status_request_is_answered_within_the_limit(bus, motor):
    """Every read-status (0x9A) request is answered with a status 1 reply within RESPONSE_LIMIT_S."""
    replies = []
    durations = []
    # Measure every request first and assert afterwards, so a failure reports the whole picture.
    for _ in range(REQUESTS):
        start = time.perf_counter()
        reply = rmd_can.query(bus, motor, rmd_can.CMD_READ_STATUS1, timeout_s=REPLY_TIMEOUT_S)
        durations.append(time.perf_counter() - start)
        replies.append(reply)
        time.sleep(PAUSE_S)

    timeouts = replies.count(None)
    assert timeouts == 0, f"{timeouts} of {REQUESTS} requests were not answered"
    assert all(isinstance(reply, rmd_can.Status1) for reply in replies), "a reply was not a status 1 frame"
    worst = max(durations)
    assert worst < RESPONSE_LIMIT_S, (
        f"slowest answer {worst * 1000:.1f} ms, limit {RESPONSE_LIMIT_S * 1000:.0f} ms"
    )


# Frames the motor must ignore. Out-of-range values (for example a speed above the 805 rpm limit) are not
# sent: if the motor accepted one, the shaft would move fast. The frames below would move it slowly at
# most (90 deg/s), which the test would then report.
INVALID_FRAMES = {
    "unknown command 0xFE": bytes([0xFE, 0, 0, 0, 0, 0, 0, 0]),
    "unknown command 0xFF with payload": bytes([0xFF] + [0x7F] * 7),
    "empty frame (DLC 0)": b"",
    "speed command without payload (DLC 1)": bytes([0xA2]),
    "speed command cut off after the value (DLC 6, 90 deg/s if zero-padded)": bytes([0xA2, 0, 0, 0, 0x28, 0x23]),
}
SETTLE_S = 0.3
MAX_ANGLE_CHANGE_DEG = 1.0


@pytest.mark.motion
@pytest.mark.req("DUT-COM-002")
@pytest.mark.parametrize("name", INVALID_FRAMES)
def test_invalid_frame_causes_no_motion(bus, free_motor, name):
    """Unknown command codes and truncated frames leave the shaft at rest and the motor answering."""
    angle_before = rmd_can.query(bus, free_motor, rmd_can.CMD_READ_ANGLE, timeout_s=0.2)
    assert isinstance(angle_before, float), "no angle reply before the test"

    time.sleep(PAUSE_S)
    # Sent as a raw frame: the rmd_can helpers refuse to build invalid frames.
    bus.send(can.Message(arbitration_id=rmd_can.REQUEST_BASE_ID + free_motor, data=INVALID_FRAMES[name], is_extended_id=False))
    # Keep sending read requests while the motor reacts, so the 200 ms protection does not fire.
    rmd_can.stream_status(bus, free_motor, SETTLE_S)

    status = rmd_can.query(bus, free_motor, rmd_can.CMD_READ_STATUS2, timeout_s=0.2)
    assert isinstance(status, rmd_can.Status2), "the motor stopped answering after the invalid frame"
    time.sleep(PAUSE_S)
    angle_after = rmd_can.query(bus, free_motor, rmd_can.CMD_READ_ANGLE, timeout_s=0.2)
    assert isinstance(angle_after, float), "no angle reply after the invalid frame"
    assert abs(angle_after - angle_before) < MAX_ANGLE_CHANGE_DEG, (
        f"shaft moved {angle_after - angle_before:+.2f} deg after: {name}"
    )
    # iq is not checked: the motor reports a small holding current (about 0.1 A) even at rest.
    assert status.speed_dps == 0, f"speed {status.speed_dps} deg/s after: {name}"
