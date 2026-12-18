"""Angular feedback laws for image-based alignment. No ROS imports.

Sign convention (docs/control_design.md): error e > 0 means the target is right
of the image centre, omega > 0 turns the robot left, and turning left moves the
target further right. So  de/dt = b(e) * omega + disturbance,  b > 0,  and every
stabilising law has the form omega = -(something with the sign of e).

Time is always the acquisition stamp of the image, never the control-loop period.
"""

import math


class Controller:
    """Common interface: stamps in, saturated angular velocity out."""

    name = 'base'

    def __init__(self, limit=0.6, max_gap=0.5):
        self.limit = float(limit)      # |omega| bound [rad/s]
        self.max_gap = float(max_gap)  # a longer measurement gap restarts the dynamics [s]
        self.reset()

    def reset(self):
        self._stamp = None
        self._error = 0.0
        self.output = 0.0

    def update(self, error, stamp):
        """Return omega for a new measurement; a repeated or old stamp changes nothing."""
        if not (math.isfinite(error) and math.isfinite(stamp)):
            raise ValueError('non-finite measurement')
        if self._stamp is not None:
            if stamp <= self._stamp:
                return self.output
            if stamp - self._stamp > self.max_gap:
                self.reset()
        dt = None if self._stamp is None else stamp - self._stamp
        self.output = self._law(error, dt)
        self._stamp, self._error = stamp, error
        return self.output

    def _clip(self, u):
        return max(-self.limit, min(self.limit, u))

    def _law(self, error, dt):
        raise NotImplementedError


class PController(Controller):
    """omega = -kp * e."""

    name = 'p'

    def __init__(self, kp=2.2, **kw):
        self.kp = float(kp)
        super().__init__(**kw)

    def _law(self, error, dt):
        return self._clip(-self.kp * error)


class PDController(Controller):
    """omega = -kp * e - kd * d, where d is a first-order filtered de/dt."""

    name = 'pd'

    def __init__(self, kp=2.2, kd=0.2, tau=0.1, **kw):
        self.kp, self.kd, self.tau = float(kp), float(kd), float(tau)
        super().__init__(**kw)

    def reset(self):
        super().reset()
        self.derivative = 0.0

    def _law(self, error, dt):
        if dt is not None:
            # Backward-Euler discretisation of d/(tau*s + 1) applied to de/dt.
            self.derivative = (self.tau * self.derivative + (error - self._error)) / (self.tau + dt)
        return self._clip(-self.kp * error - self.kd * self.derivative)


class SMCController(Controller):
    """Integral sliding mode control with a tanh boundary layer.

        s     = e(t) - e(0) + lam * integral(e)
        omega = -(1 / b(e)) * ( lam * e  +  k * tanh(s / phi) )
                                equivalent   switching

    s is the deviation from the wanted behaviour de/dt = -lam * e, so it starts
    at zero (no reaching phase) and only the disturbance pushes it away. While
    the output saturates the plant cannot follow that behaviour, so s is frozen
    instead of integrated (anti-windup).

    Inside the boundary layer tanh(s/phi) ~ s/phi and this is a PI law with a
    state-dependent gain. It is not presented as anything more exotic.
    """

    name = 'smc'

    def __init__(self, lam=2.0, k=0.6, phi=0.37, tan_half_fov=math.tan(1.085595 / 2), **kw):
        self.lam, self.k, self.phi = float(lam), float(k), float(phi)
        self.tan_half_fov = float(tan_half_fov)
        if self.phi <= 0.0 or self.lam <= 0.0:
            raise ValueError('phi and lam must be positive')
        super().__init__(**kw)

    def reset(self):
        super().reset()
        self.s = 0.0

    def input_gain(self, error):
        """b(e): change in normalized error per radian of robot rotation."""
        return (1.0 + (error * self.tan_half_fov) ** 2) / self.tan_half_fov

    def _raw(self, error, s):
        return -(self.lam * error + self.k * math.tanh(s / self.phi)) / self.input_gain(error)

    def _law(self, error, dt):
        if dt is not None:
            # Increment of s: de + lam * e * dt (trapezoidal integral).
            ds = (error - self._error) + self.lam * 0.5 * (error + self._error) * dt
            candidate = self.s + ds
            raw = self._raw(error, candidate)
            # Freeze s only if integrating would push further into saturation.
            if abs(raw) <= self.limit or raw * ds > 0.0:
                self.s = candidate
        return self._clip(self._raw(error, self.s))


CONTROLLERS = {c.name: c for c in (PController, PDController, SMCController)}


def make_controller(name, **params):
    try:
        cls = CONTROLLERS[name]
    except KeyError:
        raise ValueError(f"unknown controller '{name}', expected one of {sorted(CONTROLLERS)}") from None
    return cls(**params)
