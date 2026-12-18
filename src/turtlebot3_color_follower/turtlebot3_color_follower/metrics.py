"""Trial metrics from logged samples. No ROS imports.

Samples are lists ordered by time t [s, simulation], where t = 0 is the start of
alignment. Visual metrics use one sample per image; command metrics use the
zero-order-hold command signal.
"""

import math

BAND = 0.05      # |e| success band (normalized image error)
DWELL = 2.0      # settling: time the error must stay inside the band [s]
RECOVERY_DWELL = 1.0    # the same for rejection and recovery after a disturbance [s]
STILL_V, STILL_W = 0.01, 0.02    # at rest: ground truth at or below both [m/s, rad/s]


def settling_time(t, e, band=BAND, dwell=DWELL):
    """Start of the final stay inside the band, or None if it lasts less than dwell."""
    start = None
    for ti, ei in zip(t, e):
        if abs(ei) > band:
            start = None
        elif start is None:
            start = ti
    return start if start is not None and t[-1] - start >= dwell else None


def overshoot(e):
    """Largest excursion to the other side, as a fraction of the initial error."""
    if not e or e[0] == 0:
        return None
    return max(0.0, max(-x / e[0] for x in e))


def rms(e, t):
    """Time-weighted RMS (trapezoidal), so uneven image spacing does not bias it."""
    if len(t) < 2:
        return None
    area = sum((a * a + b * b) / 2 * (t1 - t0) for a, b, t0, t1 in zip(e, e[1:], t, t[1:]))
    return math.sqrt(area / (t[-1] - t[0]))


def effort(t, w):
    """Integral of omega^2 for a zero-order-hold command [rad^2/s]."""
    return sum(a * a * (t1 - t0) for a, t0, t1 in zip(w, t, t[1:]))


def variation(w):
    """Total variation of the command [rad/s]: smoothness, not proof of chattering."""
    return sum(abs(b - a) for a, b in zip(w, w[1:]))


def sign_changes(w, dead=0.02):
    signs = [x > 0 for x in w if abs(x) > dead]
    return sum(a != b for a, b in zip(signs, signs[1:]))


def percentile(values, q):
    v = sorted(values)
    k = (len(v) - 1) * q / 100
    lo, hi = math.floor(k), math.ceil(k)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def recovery_time(t, e, start, band=BAND, dwell=RECOVERY_DWELL):
    """Time from `start` until the error enters the band and stays for `dwell` s."""
    enter = None
    for ti, ei in zip(t, e):
        if ti < start:
            continue
        if abs(ei) > band:
            enter = None
        elif enter is None:
            enter = ti
        elif ti - enter >= dwell:
            return enter - start
    return None


def still(row):
    return abs(row['true_v']) <= STILL_V and abs(row['true_w']) <= STILL_W


def stop_times(rows, event):
    """How long a moving robot took to stop after a (simulation, wall) event.

    rows: samples in time order, up to the end of the observation window. Returns
    (simulation, wall) seconds after the event, or None if it was not observed:
      command_zero      first recorded zero command
      body_still        first stationary ground-truth sample at or after that
      body_stays_still  first sample from which the robot is stationary until the window ends
    All three are None if the robot had no velocity command at the event: nothing to stop.
    """
    out = dict.fromkeys(('command_zero', 'body_still', 'body_stays_still'))
    before = [r for r in rows if r['wall_time'] < event[1]]
    after = [r for r in rows if r['wall_time'] >= event[1]]
    if not before or not (before[-1]['cmd_linear'] or before[-1]['cmd_angular']):
        return out

    def since(row):
        return round(row['sim_time'] - event[0], 3), round(row['wall_time'] - event[1], 3)

    zero = next((i for i, r in enumerate(after) if not (r['cmd_linear'] or r['cmd_angular'])), None)
    if zero is None:
        return out
    out['command_zero'] = since(after[zero])
    rest = after[zero:]
    first = next((r for r in rest if still(r)), None)
    if first is not None:
        out['body_still'] = since(first)
    if still(rest[-1]):
        moving = [i for i, r in enumerate(rest) if not still(r)]
        out['body_stays_still'] = since(rest[moving[-1] + 1 if moving else 0])
    return out


def return_time(t, e, event, band=BAND):
    """Time from a target movement until the error is back in the band to stay.

    Counts from the event itself, but looks only after the error has left the band:
    the last images before the movement are still inside it.
    """
    left = next((a for a, b in zip(t, e) if a >= event and abs(b) > band), None)
    back = None if left is None else recovery_time(t, e, left, band)
    return None if back is None else left + back - event


def alignment_metrics(t, e, tw, w, disturbance=None):
    """Metrics of one alignment trial.

    t, e: image stamps and errors. tw, w: command times and controller output.
    disturbance: (start, duration) or None. With a disturbance, convergence and
    settling are judged before it starts, and the response separately. dist_peak_error
    covers everything from the start of the disturbance to the end of the trial, so also
    the rebound after its removal; dist_rms_error and dist_final_error only the disturbance.
    """
    cut = disturbance[0] if disturbance else math.inf
    n, nw = sum(x < cut for x in t), sum(x < cut for x in tw)
    t0, e0, tw0, w0 = t[:n], e[:n], tw[:nw], w[:nw]
    settle = settling_time(t0, e0) if t0 else None
    out = {
        'converged': settle is not None,
        'settling_time': settle,
        'overshoot': overshoot(e0),
        'rms_error': rms(e0, t0),
        'effort': effort(tw0, w0),
        'variation': variation(w0),
        'sign_changes': sign_changes(w0),
    }
    if disturbance:
        start, duration = disturbance
        end = start + duration
        during = [(a, b) for a, b in zip(t, e) if start <= a < end]
        after = [b for a, b in zip(t, e) if a >= start]
        out.update({
            'dist_peak_error': max(abs(x) for x in after) if after else None,
            'dist_rms_error': rms([b for _, b in during], [a for a, _ in during]),
            'dist_final_error': (sum(abs(b) for a, b in during if a >= end - 1.0)
                                 / max(1, sum(a >= end - 1.0 for a, _ in during))) if during else None,
            'dist_rejection_time': recovery_time(
                [a for a, _ in during], [b for _, b in during], start),
            'dist_recovery_time': recovery_time(t, e, end),
            'dist_effort': effort([x for x in tw if x >= start], w[nw:]),
        })
    return out


def ramp_lag(t, y, t_cmd):
    """Delay between a step rate command and the ramp it causes.

    Fits a line to the middle (20-80 %) of the excursion and returns
    (time where it crosses the initial value) - t_cmd.
    """
    y0 = y[0]
    span = y[-1] - y0
    pts = [(a, b) for a, b in zip(t, y) if 0.2 <= (b - y0) / span <= 0.8]
    if len(pts) < 3:
        return None
    ma, mb = sum(a for a, _ in pts) / len(pts), sum(b for _, b in pts) / len(pts)
    slope = sum((a - ma) * (b - mb) for a, b in pts) / sum((a - ma) ** 2 for a, _ in pts)
    return ma - (mb - y0) / slope - t_cmd
