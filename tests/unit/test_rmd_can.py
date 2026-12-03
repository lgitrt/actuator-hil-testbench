import struct
import threading

import can
import pytest

import rmd_can

# Example frames are taken from Motor Motion Protocol V4.2-250208 (CAN examples).


def test_status2_reply_example() -> None:
    data = bytes.fromhex("9C 32 64 00 F4 01 2D 00")
    status = rmd_can.decode_reply(1, 0x241, data)
    assert status == rmd_can.Status2(temperature_c=50, iq_a=1.0, speed_dps=500, angle_deg=45)


def test_status1_reply_example() -> None:
    data = bytes.fromhex("9A 32 00 01 E5 01 04 00")
    status = rmd_can.decode_reply(1, 0x241, data)
    assert status.temperature_c == 50
    assert status.brake_released is True
    assert status.voltage_v == pytest.approx(48.5)
    assert status.errors == ["low voltage"]


def test_angle_reply_example() -> None:
    data = bytes.fromhex("92 00 00 00 A0 8C 00 00")
    assert rmd_can.decode_reply(1, 0x241, data) == pytest.approx(360.0)


def test_torque_command_example() -> None:
    assert rmd_can.torque_command(1, 1.0) == (0x141, bytes.fromhex("A1 00 00 00 64 00 00 00"))
    assert rmd_can.torque_command(1, -0.5)[1][4:6] == (-50).to_bytes(2, "little", signed=True)


def test_speed_command_example() -> None:
    # Protocol example: 0x2710 = 10000 -> 100.00 deg/s
    assert rmd_can.speed_command(1, 100.0) == (0x141, bytes.fromhex("A2 00 00 00 10 27 00 00"))
    assert rmd_can.speed_command(1, -0.01)[1][4:8] == (-1).to_bytes(4, "little", signed=True)
    reply = bytes.fromhex("A2 32 64 00 F4 01 2D 00")
    assert rmd_can.decode_reply(1, 0x241, reply) == rmd_can.Status2(50, 1.0, 500, 45)


def test_position_command_example() -> None:
    # Protocol example: 500 deg/s limit, 0x8CA0 = 36000 -> 360.00 deg
    assert rmd_can.position_command(1, 360.0, 500) == (0x141, bytes.fromhex("A4 00 F4 01 A0 8C 00 00"))
    assert rmd_can.position_command(1, -0.01, 0)[1][4:8] == (-1).to_bytes(4, "little", signed=True)
    with pytest.raises(ValueError):
        rmd_can.position_command(1, 0.0, 70000)


def test_parameter_reads_use_an_index_and_decode_floats_and_integers() -> None:
    # Protocol example: current loop KP = 1.0 (0x3F800000)
    assert rmd_can.read_request(1, rmd_can.CMD_READ_PID, 0x01) == (0x141, bytes.fromhex("30 01 00 00 00 00 00 00"))
    assert rmd_can.read_request(1, rmd_can.CMD_READ_STATUS1, 0x01)[1][1] == 0  # the index only applies to parameter reads
    assert rmd_can.decode_reply(1, 0x241, bytes.fromhex("30 01 00 00 00 00 80 3F")) == rmd_can.Parameter(0x30, 1, 1.0)
    assert rmd_can.decode_reply(1, 0x241, bytes.fromhex("42 02 00 00 F4 01 00 00")) == rmd_can.Parameter(0x42, 2, 500)


def test_comm_timeout_command_example() -> None:
    assert rmd_can.comm_timeout_command(1, 1000) == (0x141, bytes.fromhex("B3 00 00 00 E8 03 00 00"))


def test_echo_replies_are_decoded() -> None:
    for command in (0x77, 0x78, 0x80, 0x81, 0xB3):
        data = bytes([command]) + bytes(7)
        assert rmd_can.decode_reply(1, 0x241, data) == rmd_can.Echo(command, data)


def test_read_request_refuses_state_changing_commands() -> None:
    assert rmd_can.read_request(1, rmd_can.CMD_READ_STATUS1) == (0x141, bytes.fromhex("9A 00 00 00 00 00 00 00"))
    for command in (rmd_can.CMD_TORQUE, rmd_can.CMD_SHUTDOWN, rmd_can.CMD_COMM_TIMEOUT):
        with pytest.raises(ValueError):
            rmd_can.read_request(1, command)


def test_invalid_ids_and_lengths_are_rejected() -> None:
    with pytest.raises(ValueError):
        rmd_can.read_request(0, rmd_can.CMD_READ_STATUS1)
    with pytest.raises(ValueError):
        rmd_can.decode_reply(1, 0x242, bytes(8))
    with pytest.raises(ValueError):
        rmd_can.decode_reply(1, 0x241, bytes(7))
    with pytest.raises(ValueError):
        rmd_can.torque_command(1, 400.0)


def _motor_emulator(bus: can.BusABC, stop: threading.Event) -> None:
    while not stop.is_set():
        msg = bus.recv(0.05)
        if msg is not None and msg.arbitration_id == 0x141 and msg.data[0] == 0x9C:
            reply = bytes.fromhex("9C 32 64 00 F4 01 2D 00")
            bus.send(can.Message(arbitration_id=0x241, data=reply, is_extended_id=False))


def test_latency_measurement_collects_round_trips() -> None:
    stop = threading.Event()
    host = can.Bus(interface="virtual", channel="rmd_latency_test")
    motor = can.Bus(interface="virtual", channel="rmd_latency_test")
    thread = threading.Thread(target=_motor_emulator, args=(motor, stop))
    thread.start()
    try:
        round_trips = rmd_can.measure_latency(host, 1, count=20, timeout_s=0.5)
        assert len(round_trips) == 20
        assert all(0 < x < 0.5 for x in round_trips)
    finally:
        stop.set()
        thread.join()
        host.shutdown()
        motor.shutdown()


def test_all_parameters_are_read_with_their_own_index() -> None:
    stop = threading.Event()
    host = can.Bus(interface="virtual", channel="rmd_params_test")
    motor = can.Bus(interface="virtual", channel="rmd_params_test")

    def emulate_motor() -> None:
        while not stop.is_set():
            msg = motor.recv(0.05)
            if msg is not None and msg.arbitration_id == 0x141 and msg.data[0] in (0x30, 0x42):
                if msg.data[0] == 0x30:
                    payload = struct.pack("<f", 0.1 * msg.data[1])
                else:
                    payload = struct.pack("<i", 100 * msg.data[1])
                reply = bytes([msg.data[0], msg.data[1], 0, 0]) + payload
                motor.send(can.Message(arbitration_id=0x241, data=reply, is_extended_id=False))

    thread = threading.Thread(target=emulate_motor)
    thread.start()
    try:
        values = rmd_can.read_parameters(host, 1, timeout_s=0.5, gap_s=0.0)
    finally:
        stop.set()
        thread.join()
        host.shutdown()
        motor.shutdown()
    assert list(values) == [*rmd_can.PID_PARAMETERS.values(), *rmd_can.ACCEL_PARAMETERS.values()]
    assert values["speed_kp"] == pytest.approx(0.4, rel=1e-5)
    assert values["position_kd"] == pytest.approx(0.9, rel=1e-5)
    assert values["speed_accel_dps2"] == 200


def test_scan_finds_only_the_motor_that_replies() -> None:
    stop = threading.Event()
    host = can.Bus(interface="virtual", channel="rmd_scan_test")
    motor = can.Bus(interface="virtual", channel="rmd_scan_test")

    def emulate_motor_3() -> None:
        while not stop.is_set():
            msg = motor.recv(0.05)
            if msg is not None and msg.arbitration_id == 0x143 and msg.data[0] == 0x9A:
                reply = bytes.fromhex("9A 28 00 01 C8 00 00 00")
                motor.send(can.Message(arbitration_id=0x243, data=reply, is_extended_id=False))

    thread = threading.Thread(target=emulate_motor_3)
    thread.start()
    try:
        found = rmd_can.scan(host, timeout_s=0.05)
        assert list(found) == [3]
        assert found[3].voltage_v == pytest.approx(20.0)
        assert found[3].errors == []
    finally:
        stop.set()
        thread.join()
        host.shutdown()
        motor.shutdown()


def test_stream_status_sends_read_only_requests_at_a_steady_rate() -> None:
    stop = threading.Event()
    host = can.Bus(interface="virtual", channel="rmd_stream_test")
    motor = can.Bus(interface="virtual", channel="rmd_stream_test")
    thread = threading.Thread(target=_motor_emulator, args=(motor, stop))
    thread.start()
    try:
        replies = rmd_can.stream_status(host, 1, 0.3, period_s=0.02)
        assert 8 <= replies <= 16
    finally:
        stop.set()
        thread.join()
        host.shutdown()
        motor.shutdown()


def test_query_over_virtual_bus() -> None:
    channel = "rmd_can_test"
    stop = threading.Event()
    host = can.Bus(interface="virtual", channel=channel)
    motor = can.Bus(interface="virtual", channel=channel)
    thread = threading.Thread(target=_motor_emulator, args=(motor, stop))
    thread.start()
    try:
        reply = rmd_can.query(host, 1, rmd_can.CMD_READ_STATUS2, timeout_s=1.0)
        assert reply == rmd_can.Status2(temperature_c=50, iq_a=1.0, speed_dps=500, angle_deg=45)
        assert rmd_can.query(host, 1, rmd_can.CMD_READ_STATUS1, timeout_s=0.2) is None
    finally:
        stop.set()
        thread.join()
        host.shutdown()
        motor.shutdown()
