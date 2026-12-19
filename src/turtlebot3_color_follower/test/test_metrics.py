import math

import pytest

from turtlebot3_color_follower import metrics as m

T = [i * 0.1 for i in range(101)]                        # 0..10 s


def test_settling_time():
    e = [0.5 * math.exp(-t) for t in T]                  # 0.05 at t = ln 10 = 2.30
    assert m.settling_time(T, e) == pytest.approx(2.4, abs=0.01)
    assert m.settling_time(T, [0.2] * 101) is None
    assert m.settling_time(T, [0.2] * 90 + [0.0] * 11) is None         # inside for only 1 s
    assert m.settling_time(T, [0.0] * 50 + [0.2] + [0.0] * 50) == pytest.approx(5.1)


def test_overshoot():
    assert m.overshoot([0.4, 0.1, -0.1, 0.0]) == pytest.approx(0.25)
    assert m.overshoot([-0.4, -0.1, 0.0]) == 0.0


def test_rms_is_time_weighted():
    assert m.rms([0.3] * 5, [0, 1, 2, 3, 4]) == pytest.approx(0.3)
    dense_then_sparse = m.rms([1, 1, 1, 0, 0], [0, 0.01, 0.02, 0.03, 10])
    assert dense_then_sparse < 0.1


def test_command_metrics():
    assert m.effort([0, 1, 3], [0.5, 0.2, 9.0]) == pytest.approx(0.25 + 0.08)
    assert m.variation([0, 0.5, -0.5, 0]) == pytest.approx(2.0)
    assert m.sign_changes([0.5, 0.01, -0.5, -0.01, -0.4, 0.3]) == 2


def test_percentile():
    assert m.percentile([4, 1, 3, 2], 50) == 2.5 and m.percentile([7], 95) == 7


def test_recovery_time():
    e = [0.2 if 4 <= t < 5.95 else 0.0 for t in T]
    assert m.recovery_time(T, e, 4.0) == pytest.approx(2.0, abs=0.11)
    assert m.recovery_time(T, [0.2] * 101, 4.0) is None


def test_failed_trial_is_reported_not_hidden():
    r = m.alignment_metrics(T, [0.3] * 101, T, [0.6] * 101)
    assert r['converged'] is False and r['settling_time'] is None and r['rms_error'] == pytest.approx(0.3)


def test_disturbance_metrics_are_separated():
    e = [0.0 if t < 4 or t > 7 else 0.1 for t in T]
    r = m.alignment_metrics(T, e, T, [0.0] * 101, (4.0, 2.0))
    assert r['converged'] and r['rms_error'] == 0.0
    assert (r['dist_peak_error'], r['dist_final_error']) == pytest.approx((0.1, 0.1))
    assert r['dist_rejection_time'] is None
    assert r['dist_recovery_time'] == pytest.approx(1.1, abs=0.11)


def test_ramp_lag():
    t = [i * 0.02 for i in range(60)]
    y = [0.3 * max(0.0, a - 0.17) for a in t]
    assert m.ramp_lag(t, y, 0.1) == pytest.approx(0.07, abs=0.002)


# --- stopping ---------------------------------------------------------------

def samples(*spec):
    """Rows every 0.1 s wall and 0.05 s simulation: (command, true_v[, true_w])."""
    return [{'sim_time': 50 + 0.05 * i, 'wall_time': 900 + 0.1 * i, 'cmd_linear': s[0], 'cmd_angular': 0.0,
             'true_v': s[1], 'true_w': s[2] if len(s) > 2 else 0.0} for i, s in enumerate(spec)]


def test_stop_times_are_the_first_zero_and_the_first_stationary_sample():
    """Formerly the last nonzero command and the last moving sample, one sample too early."""
    rows = samples((0.1, 0.1), (0.1, 0.1), (0.1, 0.1), (0.0, 0.1), (0.0, 0.05), (0.0, 0.0), (0.0, 0.0))
    r = m.stop_times(rows, (50.05, 900.1))
    assert r == {'command_zero': (0.1, 0.2), 'body_still': (0.2, 0.4), 'body_stays_still': (0.2, 0.4)}


def test_first_and_sustained_rest_differ_if_the_robot_moves_again():
    rows = samples((0.1, 0.1), (0.1, 0.1), (0.0, 0.0), (0.0, 0.05), (0.0, 0.0), (0.0, 0.0))
    r = m.stop_times(rows, (50.05, 900.1))
    assert r['body_still'] == (0.05, 0.1) and r['body_stays_still'] == (0.15, 0.3)


def test_a_stationary_sample_before_the_zero_command_does_not_count():
    rows = samples((0.1, 0.0), (0.1, 0.0), (0.0, 0.1), (0.0, 0.0))
    assert m.stop_times(rows, (50.0, 900.05))['body_still'][1] == pytest.approx(0.25)


@pytest.mark.parametrize('v, w, at_rest', [(0.01, 0.02, True), (-0.011, 0.0, False), (0.0, 0.021, False)])
def test_rest_thresholds(v, w, at_rest):
    rows = samples((0.1, 0.1), (0.1, 0.1), (0.0, v, w))
    assert (m.stop_times(rows, (50.0, 900.05))['body_still'] is not None) is at_rest


def test_missing_stop_events_are_none_not_zero():
    never = m.stop_times(samples((0.1, 0.1), (0.1, 0.1), (0.1, 0.1)), (50.0, 900.05))
    assert set(never.values()) == {None}
    rolling = m.stop_times(samples((0.1, 0.1), (0.1, 0.1), (0.0, 0.1)), (50.0, 900.05))
    assert rolling['command_zero'] is not None
    assert rolling['body_still'] is None and rolling['body_stays_still'] is None


def test_a_robot_that_was_not_driving_has_no_stopping_time():
    """As in detector_silence_pd_1, which was recorded as having stopped after 0.0 s."""
    assert set(m.stop_times(samples(*[(0.0, 0.0)] * 5), (50.0, 900.05)).values()) == {None}


def test_return_time_counts_from_the_target_movement():
    t = [0.1 * i for i in range(40)]
    e = [0.0] * 11 + [0.3] * 5 + [0.01] * 24             # moved at 0.95, seen at 1.1, back at 1.6
    assert m.return_time(t, e, 0.95) == pytest.approx(0.65)
    assert m.return_time(t, [0.0] * 40, 0.95) is None
