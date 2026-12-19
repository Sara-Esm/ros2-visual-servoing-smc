"""Shared-autonomy state machine and velocity arbitration. No ROS imports.

Two clocks, deliberately separate:
  * stamp (simulation/ROS time) orders measurements, times persistence and feeds
    the controllers;
  * wall (monotonic) drives the watchdogs, so they still fire if simulation time stalls.
"""

import math
from dataclasses import dataclass
from enum import Enum


class State(Enum):
    MANUAL = 'MANUAL'            # autonomy disarmed, operator drives
    WAITING = 'WAITING'          # autonomy armed, operator drives until the target is confirmed
    ALIGNING = 'ALIGNING'
    APPROACHING = 'APPROACHING'
    HOLDING = 'HOLDING'
    LOST = 'LOST'                # stopped, waiting briefly for the target to come back


OPERATOR_STATES = (State.MANUAL, State.WAITING)
MOVING_STATES = (State.ALIGNING, State.APPROACHING)


@dataclass(frozen=True)
class Observation:
    stamp: float
    detected: bool
    error: float = 0.0
    area: float = 0.0


@dataclass
class Config:
    watchdog: float = 0.5            # perception / teleop silence limit, wall [s]
    max_observation_age: float = 0.5  # oldest usable image, ROS time [s]
    acquire_frames: int = 8          # consecutive detections to take over ...
    acquire_time: float = 0.25       # ... spanning at least this long, ROS time [s]
    loss_frames: int = 3             # consecutive misses before ALIGNING etc. -> LOST
    recovery_timeout: float = 5.0    # LOST -> WAITING, wall [s]
    align_enter: float = 0.05        # start approaching inside this band ...
    align_time: float = 0.5          # ... after staying in it this long, ROS time [s]
    align_exit: float = 0.15         # stop approaching outside this band (hysteresis)
    hold_area: float = 0.035         # image-based proximity criterion
    hold_release: float = 0.7        # leave HOLDING below hold_release * hold_area
    approach_speed: float = 0.12     # [m/s]
    alignment_only: bool = False     # controller comparison: never approach
    max_linear: float = 0.26         # Waffle Pi limits for teleop
    max_angular: float = 1.82


class Supervisor:

    def __init__(self, controller, config=None):
        self.cfg = config or Config()
        self.controller = controller
        self.state = State.WAITING
        self.reason = 'startup'
        self.autonomy_started = None   # stamp of first ALIGNING since autonomy was armed
        self.last = None               # last accepted observation
        self.feedback = 0.0
        self._last_wall = None
        self._hits = self._misses = 0
        self._hit_start = None
        self._band_start = None
        self._far = 0
        self._lost_wall = None
        self._teleop = (0.0, 0.0)
        self._teleop_wall = None
        self._need_neutral = False

    # --- operator -----------------------------------------------------------

    def set_autonomy(self, enabled):
        """Explicit operator override (False) or re-arm (True). Valid in every state."""
        if enabled and self.state is State.MANUAL:
            self.autonomy_started = None
            self._clear_tracking()
            self._go(State.WAITING, 'autonomy armed by operator')
        elif not enabled and self.state is not State.MANUAL:
            self._go(State.MANUAL, 'operator override')

    def on_teleop(self, linear, angular, wall):
        if not (math.isfinite(linear) and math.isfinite(angular)):
            return
        if linear == 0.0 and angular == 0.0:
            self._need_neutral = False
        self._teleop = (max(-self.cfg.max_linear, min(self.cfg.max_linear, linear)),
                        max(-self.cfg.max_angular, min(self.cfg.max_angular, angular)))
        self._teleop_wall = wall

    # --- perception ---------------------------------------------------------

    def check(self, obs, ros_now):
        """Return None if the observation is usable, else the reason to reject it."""
        if not all(math.isfinite(x) for x in (obs.stamp, obs.error, obs.area)):
            return 'non-finite'
        if self.last is not None and obs.stamp <= self.last.stamp:
            return 'out of order'
        # Slightly "future" stamps are normal: /clock arrives in steps (0.1 s by default).
        if not -0.25 <= ros_now - obs.stamp <= self.cfg.max_observation_age:
            return 'stale'
        if abs(obs.error) > 1.0 or not 0.0 <= obs.area <= 1.0:
            return 'out of range'
        if obs.detected and obs.area == 0.0:
            return 'inconsistent'
        return None

    def on_observation(self, obs, ros_now, wall):
        """Process one observation. Returns None, or why it was rejected.

        Rejected observations do not feed the watchdog.
        """
        # Evaluate silence first: a late frame must not hide a gap.
        self.step(wall)
        rejected = self.check(obs, ros_now)
        if rejected:
            return rejected
        self.last, self._last_wall = obs, wall

        if obs.detected:
            if self._hits == 0:
                self._hit_start = obs.stamp
            self._hits += 1
            self._misses = 0
        else:
            self._hits, self._misses = 0, self._misses + 1
            self._band_start = None
            self.controller.reset()
            self.feedback = 0.0

        confirmed = (self._hits >= self.cfg.acquire_frames
                     and obs.stamp - self._hit_start >= self.cfg.acquire_time)
        if self.state is State.WAITING and confirmed:
            self._go(State.ALIGNING, 'target confirmed')
        elif self.state is State.LOST and confirmed:
            self._go(State.ALIGNING, 'target reacquired')
        elif self.state in MOVING_STATES + (State.HOLDING,) and self._misses >= self.cfg.loss_frames:
            self._go(State.LOST, 'target lost')

        if obs.detected:
            self._track(obs)
        return None

    def _track(self, obs):
        cfg = self.cfg
        if self.state is State.ALIGNING:
            if self.autonomy_started is None:
                self.autonomy_started = obs.stamp
            if abs(obs.error) > cfg.align_enter:
                self._band_start = None
            elif self._band_start is None:
                self._band_start = obs.stamp
            aligned = (self._band_start is not None
                       and obs.stamp - self._band_start >= cfg.align_time)
            if aligned and not cfg.alignment_only:
                # An already close target needs no approach, not even for one command.
                if obs.area >= cfg.hold_area:
                    self._go(State.HOLDING, 'aligned, already close')
                else:
                    self._go(State.APPROACHING, 'aligned')
        elif self.state is State.APPROACHING:
            if obs.area >= cfg.hold_area:
                self._go(State.HOLDING, 'proximity reached')
            elif abs(obs.error) > cfg.align_exit:
                self._go(State.ALIGNING, 'alignment lost')
        elif self.state is State.HOLDING:
            self._far = self._far + 1 if obs.area < cfg.hold_release * cfg.hold_area else 0
            if self._far >= cfg.acquire_frames:
                self._go(State.ALIGNING, 'target moved away')

        if self.state in MOVING_STATES:
            self.feedback = self.controller.update(obs.error, obs.stamp)

    def clock_reset(self):
        """ROS time jumped backwards: nothing measured before is comparable any more."""
        self.last = None
        self._clear_tracking()
        self.autonomy_started = None
        if self.state not in OPERATOR_STATES:
            self._go(State.LOST, 'clock reset')

    # --- output -------------------------------------------------------------

    def step(self, wall):
        """Run the wall-clock watchdogs and return the (linear, angular) command."""
        if self._last_wall is not None and wall - self._last_wall > self.cfg.watchdog:
            self._last_wall = None
            self._clear_tracking()
            if self.state in MOVING_STATES + (State.HOLDING,):
                self._go(State.LOST, 'perception silent')
        if self.state is State.LOST:
            if self._lost_wall is None:
                self._lost_wall = wall
            elif wall - self._lost_wall > self.cfg.recovery_timeout:
                self._go(State.WAITING, 'recovery timed out')

        if self.state in OPERATOR_STATES:
            fresh = (self._teleop_wall is not None
                     and wall - self._teleop_wall <= self.cfg.watchdog)
            return self._teleop if fresh and not self._need_neutral else (0.0, 0.0)
        if self.may_move():
            return self._approach_speed(), self.feedback
        return 0.0, 0.0

    def may_move(self):
        """Autonomous motion is allowed: moving state, and the last image showed the target."""
        return self.state in MOVING_STATES and self._misses == 0

    def _approach_speed(self):
        if self.state is not State.APPROACHING:
            return 0.0
        return self.cfg.approach_speed * max(0.0, 1.0 - abs(self.last.error) / self.cfg.align_exit)

    # --- internals ----------------------------------------------------------

    def _clear_tracking(self):
        self._hits = self._misses = self._far = 0
        self._hit_start = self._band_start = None
        self.controller.reset()
        self.feedback = 0.0

    def _go(self, new, reason):
        old, self.state, self.reason = self.state, new, reason
        self._band_start, self._far = None, 0
        self._lost_wall = None
        # ALIGNING <-> APPROACHING is one continuous regulation task: keep controller state.
        if not (old in MOVING_STATES and new in MOVING_STATES):
            self.controller.reset()
            self.feedback = 0.0
        if new is State.LOST:
            self._hits = self._misses = 0
        if new in OPERATOR_STATES and old not in OPERATOR_STATES:
            # The operator must release the controls once before driving again.
            self._need_neutral = True
