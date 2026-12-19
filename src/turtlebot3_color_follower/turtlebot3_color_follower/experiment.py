#!/usr/bin/env python3
"""Repeatable Gazebo experiments. Start both launch files first, then for example:

    ros2 run turtlebot3_color_follower experiment latency   --out results/run1
    ros2 run turtlebot3_color_follower experiment alignment --out results/run1
    ros2 run turtlebot3_color_follower experiment scenarios --out results/run1

Every trial writes one CSV of samples, and one JSON line with settings and outcome,
whether it succeeded or not. Existing output is never overwritten.
"""

import argparse
import csv
import gzip
import json
import math
import os
import signal
import subprocess
import time

from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_srvs.srv import SetBool
from visual_servo_interfaces.msg import ServoStatus, TargetObservation

from turtlebot3_color_follower import metrics

ROBOT, TARGET = 'waffle_pi', 'target'
CAMERA_OFFSET = 0.076                        # camera ahead of the wheel axis [m]
TAN_HALF_FOV = math.tan(1.085595 / 2)
STANDOFF = (-4.15, 2.5)                      # 2.5 m in front of the target, facing +y
START = (-4.6, 0.6, 0.3)                     # operator start: target out of view, clear route
FIELDS = ['sim_time', 'wall_time', 'state', 'controller', 'reason', 'source_stamp',
          'received_sim', 'observation_age', 'processing_time', 'detected', 'error', 'area',
          'feedback', 'disturbance', 'cmd_linear', 'cmd_angular',
          'true_x', 'true_y', 'true_yaw', 'true_v', 'true_w', 'true_error', 'target_distance',
          'odom_x', 'odom_y', 'odom_yaw', 'odom_v', 'odom_w']
GAINS = {'p': ['kp'], 'pd': ['kp', 'kd', 'tau'], 'smc': ['lam', 'k', 'phi']}


def stamp(msg):
    return Time.from_msg(msg).nanoseconds * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Harness(Node):

    def __init__(self, out):
        super().__init__('experiment')
        self.out = out
        os.makedirs(os.path.join(out, 'samples'), exist_ok=True)
        self.sim = 0.0
        self.truth, self.target, self.odom = {}, None, {}
        self.obs = {}
        self.status = None
        self.rows = None
        self.teleop = (0.0, 0.0)
        self.teleop_on = True
        self.last_teleop = 0.0
        self.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data)
        self.create_subscription(ModelStates, '/gazebo/model_states', self._on_models, 1)
        self.create_subscription(Odometry, '/odom', self._on_odom, 1)
        self.create_subscription(TargetObservation, '/color_follower/observation', self._on_obs, 10)
        self.create_subscription(ServoStatus, '/color_follower/status', self._on_status, 100)
        self.pub = self.create_publisher(Twist, '/cmd_vel_teleop', 1)
        self.srv_state = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.srv_auto = self.create_client(SetBool, '/color_follower/set_autonomy')
        self.srv_set = self.create_client(SetParameters, '/visual_servo_node/set_parameters')
        self.srv_get = self.create_client(GetParameters, '/visual_servo_node/get_parameters')
        for c in (self.srv_state, self.srv_auto, self.srv_set, self.srv_get):
            if not c.wait_for_service(timeout_sec=30.0):
                raise SystemExit(f'service {c.srv_name} not available; are both launch files running?')
        self.until(lambda: self.truth and self.target and self.status, 30.0)
        n = self.count_publishers('/cmd_vel')
        if n != 1:
            raise SystemExit(f'expected exactly one /cmd_vel publisher, found {n}')

    # --- recording ----------------------------------------------------------

    def _on_clock(self, m):
        self.sim = stamp(m.clock)

    def _on_models(self, m):
        if ROBOT in m.name:
            i = m.name.index(ROBOT)
            p, v = m.pose[i], m.twist[i]
            yaw = yaw_of(p.orientation)
            self.truth = {'true_x': p.position.x, 'true_y': p.position.y, 'true_yaw': yaw,
                          'true_v': v.linear.x * math.cos(yaw) + v.linear.y * math.sin(yaw),
                          'true_w': v.angular.z}
        if TARGET in m.name:
            p = m.pose[m.name.index(TARGET)].position
            self.target = (p.x, p.y)
        if self.truth and self.target:
            t = self.truth
            dx, dy = self.target[0] - t['true_x'], self.target[1] - t['true_y']
            c, s = math.cos(t['true_yaw']), math.sin(t['true_yaw'])
            forward, left = c * dx + s * dy - CAMERA_OFFSET, -s * dx + c * dy
            t['true_error'] = -left / forward / TAN_HALF_FOV if forward > 0.05 else math.nan
            t['target_distance'] = math.hypot(dx, dy)

    def _on_odom(self, m):
        p = m.pose.pose
        self.odom = {'odom_x': p.position.x, 'odom_y': p.position.y, 'odom_yaw': yaw_of(p.orientation),
                     'odom_v': m.twist.twist.linear.x, 'odom_w': m.twist.twist.angular.z}

    def _on_obs(self, m):
        self.obs = {'received_sim': self.sim, 'processing_time': m.processing_time}

    def _on_status(self, m):
        self.status = m
        if self.rows is None:
            return
        row = {'sim_time': stamp(m.header.stamp), 'wall_time': time.monotonic(), 'state': m.state,
               'controller': m.controller, 'reason': m.reason,
               'source_stamp': stamp(m.source_stamp), 'observation_age': m.observation_age,
               'detected': int(m.detected), 'error': m.error, 'area': m.area,
               'feedback': m.angular_feedback, 'disturbance': m.disturbance,
               'cmd_linear': m.cmd_linear, 'cmd_angular': m.cmd_angular}
        self.rows.append({**row, **self.obs, **self.truth, **self.odom})

    # --- driving the simulation ---------------------------------------------

    def spin(self):
        now = time.monotonic()
        if self.teleop_on and now - self.last_teleop > 0.1:    # like a teleop node, 10 Hz
            self.last_teleop = now
            m = Twist()
            m.linear.x, m.angular.z = map(float, self.teleop)
            self.pub.publish(m)
        rclpy.spin_once(self, timeout_sec=0.02)

    def until(self, condition, wall_timeout):
        end = time.monotonic() + wall_timeout
        while time.monotonic() < end:
            self.spin()
            if condition():
                return True
        return False

    def wait(self, sim_seconds, wall_timeout=None):
        start = self.sim
        return self.until(lambda: self.sim - start >= sim_seconds,
                          wall_timeout or 20 * sim_seconds + 10)

    def call(self, client, request):
        f = client.call_async(request)
        if not self.until(f.done, 15.0):
            raise RuntimeError(f'{client.srv_name} timed out')
        return f.result()

    def autonomy(self, enabled):
        self.call(self.srv_auto, SetBool.Request(data=enabled))

    def configure(self, **params):
        req = SetParameters.Request(parameters=[
            Parameter(k.replace('__', '.'), value=v).to_parameter_msg() for k, v in params.items()])
        for r in self.call(self.srv_set, req).results:
            if not r.successful:
                raise RuntimeError(f'parameters refused: {r.reason}')

    def parameters(self, names):
        req = GetParameters.Request(names=names)
        return {n: rclpy.parameter.parameter_value_to_python(v)
                for n, v in zip(names, self.call(self.srv_get, req).values)}

    def place(self, name, x, y, z=0.0, yaw=0.0):
        req = SetEntityState.Request()
        req.state.name, req.state.reference_frame = name, 'world'
        p = req.state.pose
        p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
        p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        if not self.call(self.srv_state, req).success:
            raise RuntimeError(f'could not move {name}')

    def reset(self, x, y, yaw):
        """Operator in charge, robot at rest at the given pose."""
        self.teleop, self.teleop_on = (0.0, 0.0), True
        self.autonomy(False)
        self.wait(0.3)
        self.place(ROBOT, x, y, 0.01, yaw)
        self.wait(0.7)

    def state(self):
        return self.status.state

    # --- output -------------------------------------------------------------

    def start(self):
        self.rows = []
        self.t0 = (self.sim, time.monotonic())

    def save(self, name, info):
        rows, self.rows = self.rows, None
        path = os.path.join(self.out, 'samples', name + '.csv.gz')
        with gzip.open(path, 'xt', newline='') as f:
            w = csv.DictWriter(f, FIELDS, restval='')
            w.writeheader()
            for r in rows:
                w.writerow({k: f'{v:.5f}' if isinstance(v, float) else v for k, v in r.items()})
        wall = time.monotonic() - self.t0[1]
        info = {'trial': name, **info, 'wall_seconds': round(wall, 1),
                'real_time_factor': round((self.sim - self.t0[0]) / wall, 3)}
        with open(os.path.join(self.out, 'trials.jsonl'), 'a') as f:
            f.write(json.dumps(info) + '\n')
        print(json.dumps(info), flush=True)
        return info


def visual_samples(rows):
    """One (t, error) per image, with t = 0 at the first aligned image."""
    seen, t, e = set(), [], []
    for r in rows:
        if r['state'] in ('ALIGNING', 'APPROACHING') and r['detected'] and r['source_stamp'] not in seen:
            seen.add(r['source_stamp'])
            t.append(r['source_stamp'])
            e.append(r['error'])
    return t, e


def alignment_trial(h, controller, offset, disturbance, name, pose=STANDOFF, duration=None, **gains):
    """Rotate-only alignment from a heading offset [rad], positive = target right of centre."""
    start, length, magnitude = disturbance or (0.0, 0.0, 0.0)
    duration = duration or (start + length + 6.0 if disturbance else 12.0)
    h.reset(*pose, math.pi / 2 + offset)
    h.configure(controller=controller, alignment_only=True, disturbance__magnitude=magnitude,
                disturbance__start=start, disturbance__duration=length,
                **{f'{controller}__{k}': float(v) for k, v in gains.items()})
    info = {'experiment': 'alignment', 'controller': controller,
            'gains': h.parameters([f'{controller}.{g}' for g in GAINS[controller]]),
            'initial_offset_rad': offset, 'pose': list(pose),
            'disturbance': {'start': start, 'duration': length, 'rad_s': magnitude}}
    h.start()
    h.autonomy(True)
    failure = None
    if not h.until(lambda: h.state() == 'ALIGNING', 20.0):
        failure = 'target not acquired'
    elif not h.wait(duration, 15 * duration + 20):
        failure = 'wall-clock timeout'
    elif any(r['state'] == 'LOST' for r in h.rows):
        failure = 'target lost'
    h.autonomy(False)
    t, e = visual_samples(h.rows)
    result = {}
    if t:
        rows = [r for r in h.rows if r['state'] == 'ALIGNING']
        result = metrics.alignment_metrics(
            [x - t[0] for x in t], e, [r['sim_time'] - t[0] for r in rows],
            [r['feedback'] for r in rows], (start, length) if disturbance else None)
        result['initial_error'] = e[0]
        if not failure and not result['converged']:
            failure = 'did not settle'
    return h.save(name, {**info, 'success': failure is None, 'failure': failure, **result})


def run_alignment(h, args):
    """The controller comparison: every controller sees the same offsets and disturbance."""
    offsets = args.offsets
    for condition, disturbance in (('nominal', None), ('disturbed', (8.0, 6.0, 0.15))):
        for i, offset in enumerate(offsets):
            # Rotate the order so that no controller always runs first.
            k = i % len(args.controllers)
            order = args.controllers[k:] + args.controllers[:k]
            for c in order:
                alignment_trial(h, c, offset, disturbance, f'{condition}_{c}_{i + 1}')
    h.configure(disturbance__magnitude=0.0)


def run_tuning(h, args):
    """Four candidates per controller, on an offset that the evaluation does not use.

    All candidates respect the same small-signal gain limit, 2.2 rad/s per unit
    error (for SMC: (lam + k/phi) / b(0) <= 2.2), so that the comparison is about
    structure and not about who was allowed the highest gain.
    Selection rule, fixed in advance: lowest rms_error + dist_rms_error among
    candidates that settle with at most 10 % overshoot.
    """
    grid = {
        'p': [dict(kp=k) for k in (0.8, 1.2, 1.7, 2.2)],
        'pd': [dict(kp=k, kd=d) for k, d in ((1.7, 0.1), (2.2, 0.1), (2.2, 0.2), (2.2, 0.4))],
        'smc': [dict(lam=a, k=k, phi=f) for a, k, f in
                ((1.0, 0.6, 0.23), (1.5, 0.6, 0.28), (2.0, 0.6, 0.37), (1.5, 0.4, 0.19))],
    }
    for c in args.controllers:
        best = None
        for i, gains in enumerate(grid[c]):
            r = alignment_trial(h, c, 0.25, (6.0, 4.0, 0.15), f'tune_{c}_{i + 1}', **gains)
            if r['success'] and r['overshoot'] <= 0.10:
                cost = r['rms_error'] + r['dist_rms_error']
                if best is None or cost < best[0]:
                    best = (cost, gains)
        print(f'selected {c}: {best}', flush=True)
    h.configure(disturbance__magnitude=0.0)


def run_latency(h, args):
    """Open-loop angular steps through the teleop path; see docs/experiments.md."""
    for i in range(args.repeat):
        sign = 1 if i % 2 else -1
        rate = 0.3 * sign
        h.reset(*STANDOFF, math.pi / 2 - 0.15 * sign)
        h.start()
        h.wait(0.5)
        h.teleop, h.last_teleop = (0.0, rate), 0.0
        h.wait(1.0)
        h.teleop, h.last_teleop = (0.0, 0.0), 0.0
        h.wait(0.5)
        rows = h.rows
        go = next(k for k, r in enumerate(rows) if r['cmd_angular'])
        stop = next(k for k in range(go, len(rows)) if not rows[k]['cmd_angular'])
        t_cmd = rows[go]['sim_time']
        ramp = rows[go:stop]
        images = {r['source_stamp']: r for r in rows[go - 1:stop] if r['detected']}
        bearing = {k: math.atan(r['error'] * TAN_HALF_FOV) for k, r in images.items()}
        arrive = [min(r['sim_time'] for r in rows if r['source_stamp'] == k) for k in images]
        yaw = [r['true_yaw'] for r in ramp]
        info = {
            'experiment': 'latency', 'rate': rate, 'success': True,
            'lag_body': metrics.ramp_lag([r['sim_time'] for r in ramp], yaw, t_cmd),
            'lag_image_stamp': metrics.ramp_lag(list(bearing), list(bearing.values()), t_cmd),
            'lag_controller_input': metrics.ramp_lag(arrive, list(bearing.values()), t_cmd),
            'median_observation_age': metrics.percentile([r['observation_age'] for r in rows if r['detected']], 50),
            'p95_observation_age': metrics.percentile([r['observation_age'] for r in rows if r['detected']], 95),
            'median_processing_wall': metrics.percentile(
                [r['processing_time'] for r in rows if 'processing_time' in r], 50),
            'images_per_sim_second': (len(images) - 1) / (max(images) - min(images)),
            'measured_rate': (yaw[-1] - yaw[len(yaw) // 2]) / (ramp[-1]['sim_time'] - ramp[len(ramp) // 2]['sim_time']),
            'bearing_to_yaw_sign': (list(bearing.values())[-1] - list(bearing.values())[0]) * rate > 0,
        }
        h.save(f'latency_{i + 1}', info)


# --- application scenarios ---------------------------------------------------

def moving(rows):
    return [r for r in rows if not metrics.still(r)]


def stop_checks(times, limit=0.6):
    zero = times['command_zero']
    return {'command_stops_in_watchdog_time': zero is not None and zero[1] <= limit,
            'at_rest': times['body_stays_still'] is not None}


def detector_pid():
    out = subprocess.run(['pgrep', '-f', 'lib/turtlebot3_color_follower/color_detector'],
                         capture_output=True, text=True).stdout.split()
    if len(out) != 1:
        raise RuntimeError(f'expected one detector process, found {out}')
    return int(out[0])


def scenario_shared_autonomy(h, controller, i):
    """Scenario A: drive, take over, align, approach, hold, override, drive away, re-arm."""
    h.reset(*START)                                   # target outside the field of view
    h.configure(controller=controller, alignment_only=False, disturbance__magnitude=0.0)
    h.start()
    checks = {}
    h.autonomy(True)
    h.teleop = (0.10, 0.0)                            # operator drives into the room ...
    h.wait(3.0)
    checks['operator_drives'] = h.state() == 'WAITING' and h.truth['true_v'] > 0.08
    h.teleop = (0.05, 0.3)                            # ... and turns until the target appears
    checks['takeover'] = h.until(lambda: h.state() == 'ALIGNING', 60)
    # The operator still holds the key: autonomy must ignore it, and so must handback.
    checks['approach'] = h.until(lambda: h.state() == 'APPROACHING', 90)
    checks['holding'] = h.until(lambda: h.state() == 'HOLDING', 240)
    h.wait(1.0)
    k = len(h.rows)
    h.wait(5.0)
    hold = h.rows[k:]
    checks['holding_stationary'] = bool(hold) and all(
        r['state'] == 'HOLDING' and abs(r['true_v']) < 0.01 and abs(r['true_w']) < 0.02 for r in hold)
    # Contact with furniture shows up as motion that does not follow the command.
    ap = [r for r in h.rows if r['state'] == 'APPROACHING']
    path = sum(r['true_v'] * (n['sim_time'] - r['sim_time']) for r, n in zip(ap, ap[1:])
               if n['sim_time'] - r['sim_time'] < 0.2)
    wanted = sum(r['cmd_linear'] * (n['sim_time'] - r['sim_time']) for r, n in zip(ap, ap[1:])
                 if n['sim_time'] - r['sim_time'] < 0.2)
    checks['motion_follows_command'] = bool(wanted) and path / wanted > 0.9
    states = [r['state'] for r in h.rows]
    extra = {'approach_fallbacks': sum(a == 'APPROACHING' and b == 'ALIGNING'
                                       for a, b in zip(states, states[1:])),
             'travelled_over_commanded': path / wanted if wanted else None,
             'hold_distance': h.truth['target_distance'], 'hold_area': h.status.area,
             'hold_error': h.status.error,
             'hold_drift_m': math.hypot(hold[-1]['true_x'] - hold[0]['true_x'],
                                        hold[-1]['true_y'] - hold[0]['true_y'])}
    h.autonomy(False)
    k = len(h.rows)
    h.wait(1.0)
    checks['held_key_ignored_after_override'] = h.state() == 'MANUAL' and not moving(h.rows[k:])
    h.teleop = (0.0, 0.0)
    h.wait(0.3)
    h.teleop = (-0.15, 0.0)
    h.wait(3.0)
    checks['manual_reverse'] = h.truth['true_v'] < -0.1
    h.teleop = (0.0, 0.0)
    h.wait(2.0)                                       # target in view, autonomy disarmed
    checks['no_takeover_while_manual'] = h.state() == 'MANUAL'
    h.autonomy(True)
    checks['takeover_after_rearm'] = h.until(lambda: h.state() in ('ALIGNING', 'APPROACHING', 'HOLDING'), 30)
    h.autonomy(False)
    finish(h, f'shared_autonomy_{controller}_{i}', 'shared_autonomy', controller, checks, extra)


def finish(h, name, experiment, controller, checks, extra=None):
    failed = [k for k, v in checks.items() if not v]
    h.save(name, {'experiment': experiment, 'controller': controller, 'success': not failed,
                  'failure': ', '.join(failed) or None, 'checks': checks, **(extra or {})})


def into_approach(h, controller):
    h.reset(-4.15, 1.5, math.pi / 2 + 0.2)
    h.configure(controller=controller, alignment_only=False, disturbance__magnitude=0.0)
    h.start()
    h.autonomy(True)
    ok = h.until(lambda: h.state() == 'APPROACHING', 90)
    h.wait(1.0)
    return ok and h.truth['true_v'] > 0.05


def scenario_detector_silence(h, controller, i):
    """Scenario B1 (synthetic): kill the detector; the launch file restarts it.

    Killed rather than frozen: after SIGSTOP/SIGCONT, Fast DDS may not deliver images
    to the process again, so it would test the middleware (docs/experiments.md).
    """
    checks = {'approaching': into_approach(h, controller)}
    pid = detector_pid()
    event = (h.sim, time.monotonic())
    os.kill(pid, signal.SIGKILL)
    h.until(lambda: False, 2.0)                       # shorter than the restart takes
    times = metrics.stop_times(h.rows, event)
    checks['lost_state'] = h.state() == 'LOST'
    checks.update(stop_checks(times))
    # Long enough for a second restart, in case the first one receives no images.
    checks['reacquired_after_restart'] = h.until(lambda: h.state() in ('ALIGNING', 'APPROACHING'), 45)
    extra = {'reacquired_after_wall': round(time.monotonic() - event[1], 2)}
    h.autonomy(False)
    finish(h, f'detector_silence_{controller}_{i}', 'detector_silence', controller, checks,
           {'stop_times_sim_wall': times, 'event_sim_wall': event, **extra})


def scenario_occlusion(h, controller, i):
    """Scenario B2 (physical): a box in front of the target blocks the camera view."""
    checks = {'approaching': into_approach(h, controller)}
    event = (h.sim, time.monotonic())
    h.place('occluder', -4.15, 4.6, 0.3)
    k = len(h.rows)
    h.wait(2.0)
    times = metrics.stop_times(h.rows, event)
    stopped = h.rows[-1]
    checks['lost_state'] = h.state() == 'LOST'
    checks['still_while_occluded'] = abs(stopped['true_v']) < 0.01 and abs(stopped['true_w']) < 0.02
    first_miss = next((j for j in range(k, len(h.rows)) if not h.rows[j]['detected']), None)
    checks['no_command_after_first_miss'] = first_miss is not None and not any(
        r['cmd_linear'] or r['cmd_angular'] for r in h.rows[first_miss:])
    h.place('occluder', 5.0, -8.0, 0.3)
    checks['reacquired'] = h.until(lambda: h.state() in ('ALIGNING', 'APPROACHING'), 30)
    h.place('occluder', -4.15, 4.6, 0.3)              # again, now overriding while LOST
    h.until(lambda: h.state() == 'LOST', 20)
    h.autonomy(False)
    h.wait(0.3)
    h.teleop = (-0.1, 0.0)
    h.wait(1.0)
    checks['override_while_lost'] = h.state() == 'MANUAL' and h.truth['true_v'] < -0.05
    h.teleop = (0.0, 0.0)
    h.place('occluder', 5.0, -8.0, 0.3)
    finish(h, f'occlusion_{controller}_{i}', 'occlusion', controller, checks,
           {'stop_times_sim_wall': times, 'event_sim_wall': event})


def scenario_teleop_silence(h, controller, i):
    """The teleop process dies while the robot is driving."""
    h.reset(*START)
    h.start()
    h.teleop = (0.15, 0.0)
    h.wait(2.0)
    checks = {'driving': h.truth['true_v'] > 0.1}
    event = (h.last_teleop and h.sim, h.last_teleop)
    h.teleop_on = False
    h.wait(2.0)
    times = metrics.stop_times(h.rows, event)
    checks.update(stop_checks(times))
    h.teleop, h.teleop_on = (0.0, 0.0), True
    finish(h, f'teleop_silence_{controller}_{i}', 'teleop_silence', controller, checks,
           {'stop_times_sim_wall': times, 'event_sim_wall': event})


def scenario_target_moves(h, controller, i):
    """Scenario D: the target jumps 0.6 m sideways during alignment hold."""
    h.reset(*STANDOFF, math.pi / 2 + 0.1)
    h.configure(controller=controller, alignment_only=True, disturbance__magnitude=0.0)
    h.start()
    h.autonomy(True)
    checks = {'aligned': h.until(lambda: h.state() == 'ALIGNING', 30) and h.wait(6.0)
              and abs(h.status.error) < 0.05}
    jump = h.sim
    h.place(TARGET, -3.55, 5.0, 0.15)
    h.wait(10.0)
    t, e = visual_samples(h.rows)
    recovery = metrics.return_time(t, e, jump)
    checks['realigned'] = recovery is not None
    checks['never_lost'] = all(r['state'] == 'ALIGNING' for r in h.rows if r['sim_time'] > jump)
    h.autonomy(False)
    h.place(TARGET, -4.15, 5.0, 0.15)
    finish(h, f'target_moves_{controller}_{i}', 'target_moves', controller, checks,
           {'realign_time': recovery, 'event_sim': jump,
            'peak_error': max((abs(b) for a, b in zip(t, e) if a > jump), default=None)})


def spawn_occluder():
    size = '<geometry><box><size>1.2 0.1 0.6</size></box></geometry>'
    sdf = ('<sdf version="1.6"><model name="occluder"><static>true</static><link name="l">'
           f'<visual name="v">{size}</visual></link></model></sdf>')
    subprocess.run(['ros2', 'run', 'gazebo_ros', 'spawn_entity.py', '-entity', 'occluder', '-stdin',
                    '-x', '5', '-y', '-8', '-z', '0.3'], input=sdf, text=True, check=False)


SCENARIOS = {'shared_autonomy': scenario_shared_autonomy, 'detector_silence': scenario_detector_silence,
             'occlusion': scenario_occlusion, 'teleop_silence': scenario_teleop_silence,
             'target_moves': scenario_target_moves}


def run_scenarios(h, args):
    if 'occlusion' in args.only:
        spawn_occluder()
    for name in args.only:
        for c in args.controllers:
            for i in range(args.repeat):
                SCENARIOS[name](h, c, i + 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('experiment', choices=['latency', 'tuning', 'alignment', 'scenarios'])
    ap.add_argument('--out', required=True)
    ap.add_argument('--controllers', nargs='+', default=['p', 'pd', 'smc'], choices=list(GAINS))
    ap.add_argument('--offsets', nargs='+', type=float, default=[-0.40, -0.20, 0.15, 0.30, 0.45],
                    help='initial heading offsets [rad] for alignment')
    ap.add_argument('--only', nargs='+', default=list(SCENARIOS), choices=list(SCENARIOS))
    ap.add_argument('--repeat', type=int, default=3, help='latency steps, or runs per scenario')
    args = ap.parse_args(rclpy.utilities.remove_ros_args()[1:])
    rclpy.init()
    h = Harness(args.out)
    try:
        {'latency': run_latency, 'tuning': run_tuning, 'alignment': run_alignment,
         'scenarios': run_scenarios}[args.experiment](h, args)
    finally:
        if rclpy.ok():
            h.teleop = (0.0, 0.0)
            h.autonomy(False)
        h.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
