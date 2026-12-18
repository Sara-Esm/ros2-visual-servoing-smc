"""Shared-autonomy behaviour. Each test names the baseline defect it guards, if any."""

import math

import pytest

from turtlebot3_color_follower.controllers import PDController
from turtlebot3_color_follower.supervisor import Config, Observation, State, Supervisor

DT = 1 / 30
AUTONOMOUS = [State.ALIGNING, State.APPROACHING, State.HOLDING, State.LOST]


class Rig:
    """Feeds a Supervisor at 30 Hz; `ros` and `wall` can be advanced independently."""

    def __init__(self, **cfg):
        self.sup = Supervisor(PDController(kp=0.8, kd=0.2), Config(**cfg))
        self.ros, self.wall = 100.0, 5000.0
        self.cmds = []

    def tick(self, ros=DT, wall=DT):
        self.ros, self.wall = self.ros + ros, self.wall + wall
        self.cmds.append(self.sup.step(self.wall))
        return self.cmds[-1]

    def see(self, error=0.0, area=0.01, n=1, detected=True):
        for _ in range(n):
            self.ros, self.wall = self.ros + DT, self.wall + DT
            obs = Observation(self.ros, detected, error if detected else 0.0, area if detected else 0.0)
            assert self.sup.on_observation(obs, self.ros + 0.01, self.wall) is None
            self.cmds.append(self.sup.step(self.wall))
        return self.cmds[-1]

    def miss(self, n=1):
        return self.see(n=n, detected=False)

    def silence(self, seconds):
        start = len(self.cmds)
        for _ in range(round(seconds / DT)):
            self.tick()
        return self.cmds[start:]

    def teleop(self, v=0.0, w=0.0):
        self.sup.on_teleop(v, w, self.wall)

    def reach(self, state):
        if state is State.MANUAL:
            self.sup.set_autonomy(False)
        elif state is not State.WAITING:
            self.see(0.4, n=10)
            if state is State.LOST:
                self.miss(5)
            elif state is not State.ALIGNING:
                self.see(0.0, n=20)
                if state is State.HOLDING:
                    self.see(0.0, area=0.05)
        assert self.sup.state is state
        return self


@pytest.fixture
def rig():
    return Rig()


# --- nominal sequence -------------------------------------------------------

def test_full_sequence(rig):
    rig.teleop(0.2, 0.1)
    assert rig.tick() == (0.2, 0.1)                      # operator drives
    rig.see(0.4, n=10)
    assert rig.sup.state is State.ALIGNING
    v, w = rig.see(0.4)
    assert v == 0.0 and w < 0.0                          # align before moving forward
    rig.see(0.02, n=20)
    assert rig.sup.state is State.APPROACHING
    v, w = rig.see(0.03)
    assert 0.0 < v <= rig.sup.cfg.approach_speed and w < 0.0
    rig.see(0.0, area=0.05)
    assert rig.sup.state is State.HOLDING


# --- perception failures ----------------------------------------------------

@pytest.mark.parametrize('state', [State.ALIGNING, State.APPROACHING, State.HOLDING])
def test_detector_silence_stops_within_watchdog(rig, state):
    """D1: the baseline repeated its last command forever."""
    rig.reach(state)
    cmds = rig.silence(1.0)
    n = math.ceil(rig.sup.cfg.watchdog / DT) + 1
    assert all(c == (0.0, 0.0) for c in cmds[n:])
    assert rig.sup.state is State.LOST


def test_watchdog_fires_when_simulation_clock_stalls(rig):
    rig.reach(State.APPROACHING)
    for _ in range(20):
        cmd = rig.tick(ros=0.0)
    assert cmd == (0.0, 0.0) and rig.sup.state is State.LOST


@pytest.mark.parametrize('state', [State.ALIGNING, State.APPROACHING])
def test_explicit_loss_stops_at_once_without_motion(rig, state):
    """D2/D3: the baseline drove forward for 1.5 s and kicked 0.5 rad/s the wrong way."""
    rig.reach(state)
    rig.see(0.1)
    start = len(rig.cmds)
    rig.miss(60)
    assert set(rig.cmds[start:]) == {(0.0, 0.0)}


def test_single_dropout_pauses_but_does_not_change_state(rig):
    rig.reach(State.APPROACHING)
    assert rig.miss() == (0.0, 0.0)
    assert rig.sup.state is State.APPROACHING
    assert rig.see(0.05)[0] > 0.0


def test_controller_restarts_clean_after_loss(rig):
    rig.reach(State.ALIGNING)
    rig.miss()
    assert rig.sup.controller.derivative == 0.0
    _, w = rig.see(0.5)
    assert w == pytest.approx(-0.4)                      # proportional part only, no kick


# --- observation validity ---------------------------------------------------

@pytest.mark.parametrize('obs, age, why', [
    (Observation(math.nan, True, 0.1, 0.01), 0.0, 'non-finite'),
    (Observation(200.0, True, math.nan, 0.01), 0.0, 'non-finite'),
    (Observation(200.0, True, 0.1, math.inf), 0.0, 'non-finite'),
    (Observation(200.0, True, 0.1, 0.01), 0.6, 'stale'),
    (Observation(200.0, True, 0.1, 0.01), -0.5, 'stale'),
    (Observation(200.0, True, 1.5, 0.01), 0.0, 'out of range'),
    (Observation(200.0, True, 0.1, 0.0), 0.0, 'inconsistent'),
    (Observation(50.0, True, 0.1, 0.01), 0.0, 'out of order'),
])
def test_bad_observations_are_rejected(rig, obs, age, why):
    rig.reach(State.ALIGNING)
    now = 200.0 if math.isnan(obs.stamp) else obs.stamp
    assert rig.sup.on_observation(obs, now + age, rig.wall) == why


def test_rejected_observations_do_not_feed_the_watchdog(rig):
    rig.reach(State.APPROACHING)
    for _ in range(20):
        rig.tick()
        rig.sup.on_observation(Observation(rig.ros - 2.0, True, 0.0, 0.01), rig.ros, rig.wall)
    assert rig.sup.state is State.LOST


def test_clock_reset_stops_and_recovers(rig):
    rig.reach(State.APPROACHING)
    rig.ros = 0.0
    rig.sup.clock_reset()
    assert rig.sup.step(rig.wall) == (0.0, 0.0)
    rig.see(0.2, n=10)
    assert rig.sup.state is State.ALIGNING


# --- acquisition, reacquisition, hysteresis ---------------------------------

def test_isolated_false_detections_never_take_over(rig):
    """D8: one false frame blocked the operator for 1.5 s in the baseline."""
    for _ in range(20):
        rig.teleop(0.2)
        assert rig.see(0.5, n=3) == (0.2, 0.0)
        rig.teleop(0.2)
        assert rig.miss() == (0.2, 0.0)
    assert rig.sup.state is State.WAITING


def test_detections_before_a_gap_do_not_count(rig):
    rig.see(0.2, n=7)
    rig.silence(1.0)
    rig.see(0.2, n=7)
    assert rig.sup.state is State.WAITING


def test_reacquisition_needs_the_same_confirmation(rig):
    rig.reach(State.LOST)
    assert rig.see(0.2, n=7) == (0.0, 0.0)
    assert rig.sup.state is State.LOST
    rig.see(0.2, n=3)
    assert rig.sup.state is State.ALIGNING


def test_lost_times_out_to_waiting(rig):
    rig.reach(State.LOST)
    rig.miss(round(6.0 / DT))
    assert rig.sup.state is State.WAITING


def test_alignment_hysteresis(rig):
    """The baseline switched ALIGNING/APPROACHING 26 times around one 0.08 threshold."""
    rig.reach(State.APPROACHING)
    for _ in range(50):
        rig.see(0.04)
        rig.see(0.12)
    assert rig.sup.state is State.APPROACHING
    rig.see(0.16)
    assert rig.sup.state is State.ALIGNING
    for _ in range(50):                                  # dips into the band are not enough
        rig.see(0.04, n=5)
        rig.see(0.08)
    assert rig.sup.state is State.ALIGNING


def test_controller_state_survives_align_approach_switch(rig):
    rig.reach(State.ALIGNING)
    before = rig.sup.controller._stamp
    rig.see(0.0, n=20)
    assert rig.sup.state is State.APPROACHING
    assert rig.sup.controller._stamp > before


# --- holding ----------------------------------------------------------------

def test_holding_is_stationary(rig):
    """D6: the baseline reversed at 0.03 m/s while 'holding'."""
    rig.reach(State.HOLDING)
    start = len(rig.cmds)
    for e in (0.0, 0.5, -0.9):
        rig.see(e, area=0.05, n=30)
    assert set(rig.cmds[start:]) == {(0.0, 0.0)}
    assert rig.sup.state is State.HOLDING


def test_close_target_goes_straight_to_holding(rig):
    """Aligning on an already close target used to command one approach step of 0.12 m/s."""
    rig.see(0.0, area=0.05, n=60)
    assert rig.sup.state is State.HOLDING
    assert all(v == 0.0 for v, _ in rig.cmds)


def test_close_target_reacquired_from_holding_never_drives_forward(rig):
    rig.reach(State.HOLDING)
    start = len(rig.cmds)
    rig.miss(5)
    assert rig.sup.state is State.LOST
    rig.see(0.03, area=0.05, n=60)
    assert rig.sup.state is State.HOLDING
    assert all(v == 0.0 for v, _ in rig.cmds[start:])


def test_silence_right_after_aligning_on_a_close_target(rig):
    while rig.sup.state is not State.HOLDING:
        rig.see(0.0, area=0.05)
        assert rig.sup.state is not State.APPROACHING and len(rig.cmds) < 100
    assert set(rig.silence(1.0)) == {(0.0, 0.0)}
    assert rig.sup.state is State.LOST


@pytest.mark.parametrize('area, state', [(0.0349, State.APPROACHING), (0.035, State.HOLDING)])
def test_alignment_ends_at_the_existing_proximity_threshold(rig, area, state):
    while rig.sup.state in (State.WAITING, State.ALIGNING):
        cmd = rig.see(0.0, area=area)
    assert rig.sup.state is state
    assert cmd[0] == (rig.sup.cfg.approach_speed if state is State.APPROACHING else 0.0)


def test_holding_release_needs_persistently_smaller_target(rig):
    rig.reach(State.HOLDING)
    rig.see(0.0, area=0.030, n=60)
    assert rig.sup.state is State.HOLDING                # inside the hysteresis band
    rig.see(0.0, area=0.010, n=10)
    assert rig.sup.state is State.ALIGNING


# --- operator ---------------------------------------------------------------

def test_teleop_expires(rig):
    """D4: the baseline forwarded one command forever."""
    rig.teleop(0.2)
    assert rig.tick() == (0.2, 0.0)
    assert rig.silence(1.0)[-1] == (0.0, 0.0)


@pytest.mark.parametrize('state', AUTONOMOUS)
def test_override_from_every_autonomous_state(rig, state):
    """D5: the baseline ignored the operator while autonomous."""
    rig.reach(state)
    rig.sup.set_autonomy(False)
    assert rig.sup.state is State.MANUAL and rig.tick() == (0.0, 0.0)
    rig.teleop()                                         # neutral
    rig.teleop(-0.1, 0.3)
    assert rig.tick() == (-0.1, 0.3)


@pytest.mark.parametrize('state', [State.ALIGNING, State.LOST])
def test_held_teleop_does_not_resume_after_autonomy(rig, state):
    """D4: a key held since before takeover must not move the robot on handback."""
    rig.teleop(0.2)
    rig.reach(state)
    rig.teleop(0.2)
    if state is State.LOST:
        rig.miss(round(6.0 / DT))
        assert rig.sup.state is State.WAITING
    else:
        rig.sup.set_autonomy(False)
    for _ in range(30):
        rig.teleop(0.2)                                  # fresh, but never released
        assert rig.tick() == (0.0, 0.0)
    rig.teleop()
    rig.teleop(0.2)
    assert rig.tick() == (0.2, 0.0)


def test_override_blocks_takeover_until_rearmed(rig):
    rig.reach(State.APPROACHING)
    rig.sup.set_autonomy(False)
    rig.see(0.0, n=100)
    assert rig.sup.state is State.MANUAL
    rig.sup.set_autonomy(True)
    assert rig.sup.state is State.WAITING                # frames seen before do not count
    rig.see(0.0, n=5)
    assert rig.sup.state is State.WAITING
    rig.see(0.0, n=5)
    assert rig.sup.state is State.ALIGNING


def test_teleop_is_limited_and_must_be_finite(rig):
    rig.teleop(5.0, -9.0)
    assert rig.tick() == (0.26, -1.82)
    rig.teleop(math.nan, 0.0)
    assert rig.tick() == (0.26, -1.82)


def test_alignment_only_never_approaches():
    rig = Rig(alignment_only=True)
    rig.see(0.0, n=100)
    assert rig.sup.state is State.ALIGNING and rig.cmds[-1][0] == 0.0
