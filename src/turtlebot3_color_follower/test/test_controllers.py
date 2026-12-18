import math

import pytest

from turtlebot3_color_follower.controllers import (
    CONTROLLERS, PController, PDController, SMCController, make_controller)

TAN = math.tan(1.085595 / 2)
DT = 1 / 30


def plant(controller, e0=0.5, disturbance=0.0, seconds=20.0, delay=2):
    """Integrate target bearing with a pure rotation model and a frame delay.

    A unit-level check of signs and convergence, not evidence about Gazebo.
    """
    beta, log = math.atan(e0 * TAN), []
    seen = [beta] * (delay + 1)
    for i in range(int(seconds / DT)):
        omega = controller.update(math.tan(seen[-1 - delay]) / TAN, i * DT)
        beta += (omega + disturbance) * DT
        seen.append(beta)
        log.append(math.tan(beta) / TAN)
    return log


@pytest.mark.parametrize('name', sorted(CONTROLLERS))
def test_turns_toward_target(name):
    # Target right of centre (e > 0) needs a clockwise turn (omega < 0).
    assert make_controller(name).update(0.4, 1.0) < 0 < make_controller(name).update(-0.4, 1.0)


@pytest.mark.parametrize('name', sorted(CONTROLLERS))
def test_zero_error_gives_zero_output(name):
    c = make_controller(name)
    assert [c.update(0.0, t * DT) for t in range(5)] == [0.0] * 5


@pytest.mark.parametrize('name', sorted(CONTROLLERS))
def test_saturation(name):
    gains = {'p': {'kp': 50}, 'pd': {'kp': 50}, 'smc': {'lam': 50}}[name]
    c = make_controller(name, limit=0.6, **gains)
    assert c.update(1.0, 0.0) == -0.6 and c.update(-1.0, DT) == 0.6


@pytest.mark.parametrize('name', sorted(CONTROLLERS))
@pytest.mark.parametrize('e0', [-0.8, 0.5])
def test_converges_on_rotation_model(name, e0):
    log = plant(make_controller(name), e0)
    assert max(abs(e) for e in log[-60:]) < 0.02


@pytest.mark.parametrize('name', sorted(CONTROLLERS))
def test_repeated_or_old_stamp_is_ignored(name):
    c = make_controller(name)
    c.update(0.3, 1.0)
    u = c.update(0.2, 1.1)
    state = dict(vars(c))
    assert c.update(0.9, 1.1) == u and c.update(-0.9, 1.0) == u
    assert vars(c) == state


@pytest.mark.parametrize('name', sorted(CONTROLLERS))
@pytest.mark.parametrize('bad', [math.nan, math.inf])
def test_non_finite_is_refused(name, bad):
    with pytest.raises(ValueError):
        make_controller(name).update(bad, 0.0)


@pytest.mark.parametrize('name', sorted(CONTROLLERS))
def test_reset_and_long_gap_forget_history(name):
    fresh = make_controller(name).update(0.3, 0.0)
    c = make_controller(name)
    for i in range(20):
        c.update(0.8 - 0.01 * i, i * DT)
    assert c.update(0.3, 100.0) == fresh     # gap longer than max_gap
    c.update(0.5, 100.1)
    c.reset()
    assert c.update(0.3, 100.2) == fresh


def test_derivative_uses_measurement_interval():
    # The same ramp sampled at 30 Hz and 10 Hz must give the same slope.
    for dt in (1 / 30, 1 / 10):
        c = PDController(kp=0, kd=1, tau=0.1, limit=10)
        for i in range(60):
            u = c.update(0.2 * i * dt, i * dt)
        assert u == pytest.approx(-0.2, rel=1e-3)


def test_no_derivative_kick_on_first_sample():
    assert PDController(kp=1, kd=5).update(0.4, 0.0) == PController(kp=1).update(0.4, 0.0)


def test_smc_starts_on_the_sliding_surface():
    c = SMCController()
    u = c.update(0.2, 0.0)
    assert c.s == 0.0
    assert u == pytest.approx(-c.lam * 0.2 / c.input_gain(0.2))


def test_smc_switching_term_is_bounded_and_opposes_s():
    c = SMCController()
    assert c._raw(0.0, 100.0) == pytest.approx(-c.k / c.input_gain(0.0))
    assert c._raw(0.0, -100.0) == pytest.approx(c.k / c.input_gain(0.0))


def test_smc_anti_windup():
    c = SMCController(limit=0.1)
    for i in range(300):                     # 10 s fully saturated
        c.update(0.8, i * DT)
    assert c.s < 0.1                         # unbounded integration would give s = 6.4


def test_constant_disturbance_p_has_offset_smc_does_not():
    p = plant(PController(kp=0.8), 0.0, disturbance=0.15)
    smc = plant(SMCController(), 0.0, disturbance=0.15)
    assert p[-1] == pytest.approx(0.15 / 0.8, rel=0.02)
    assert abs(smc[-1]) < 0.01


def test_unknown_controller():
    with pytest.raises(ValueError, match='unknown controller'):
        make_controller('lqr')


def test_frozen_evaluation_gains():
    """The gains of the published comparison: restarting the launch file must restore exactly these."""
    import pathlib
    import yaml
    path = pathlib.Path(__file__).parents[1] / 'config' / 'params.yaml'
    config = yaml.safe_load(path.read_text())['visual_servo_node']['ros__parameters']
    assert config['p'] == {'kp': 2.2}
    assert config['pd'] == {'kp': 2.2, 'kd': 0.2, 'tau': 0.1}
    assert config['smc'] == {'lam': 2.0, 'k': 0.6, 'phi': 0.37}
