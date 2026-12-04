import pytest

import step_metrics as m


def test_rise_time_counts_from_the_command_and_follows_the_sign() -> None:
    data = [(0.0, 0.0), (0.1, -0.2), (0.2, -0.9), (0.3, -1.0)]
    assert m.rise_time_s(data, 0.05, -1.0, 0.8) == pytest.approx(0.15)
    assert m.rise_time_s(data, 0.05, 1.0, 0.8) is None


def test_overshoot_is_zero_below_the_target_and_percent_above_it() -> None:
    assert m.overshoot_pct([(0.0, 0.5), (0.1, 0.9)], 1.0) == 0.0
    assert m.overshoot_pct([(0.0, 0.5), (0.1, 1.2)], 1.0) == pytest.approx(20.0)
    assert m.overshoot_pct([(0.0, -1.3)], -1.0) == pytest.approx(30.0)


def test_settling_time_is_the_entry_into_the_band_that_is_kept() -> None:
    data = [(0.0, 0.0), (0.1, 9.0), (0.2, 10.5), (0.3, 12.0), (0.4, 10.2), (0.5, 9.9)]
    assert m.settling_time_s(data, 0.0, 10.0, 1.0) == pytest.approx(0.4)
    assert m.settling_time_s(data[:4], 0.0, 10.0, 1.0) is None


def test_time_below_needs_the_value_to_stay_below_the_limit() -> None:
    data = [(0.0, 0.3), (0.1, 0.02), (0.2, 0.2), (0.3, 0.01), (0.4, 0.0)]
    assert m.time_below_s(data, 0.0, 0.05) == pytest.approx(0.3)
    assert m.time_below_s(data[:3], 0.0, 0.05) is None


def test_smooth_averages_over_the_last_samples() -> None:
    assert m.smooth([(0.0, 0.0), (1.0, 2.0), (2.0, 4.0)], 2) == [(0.0, 0.0), (1.0, 1.0), (2.0, 3.0)]


def test_series_skips_empty_cells_of_other_kinds() -> None:
    rows = [
        {"t_s": 0.0, "kind": "cmd", "setpoint": 0.4, "iq_a": ""},
        {"t_s": 0.1, "kind": "reply", "setpoint": "", "iq_a": 0.3},
    ]
    assert m.series(rows, "reply", "iq_a") == [(0.1, 0.3)]
    assert m.command_time(m.series(rows, "cmd", "setpoint"), 0.4) == 0.0
