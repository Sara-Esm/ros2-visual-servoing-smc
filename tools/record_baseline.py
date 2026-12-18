#!/usr/bin/env python3
"""Run the original controller (commit f164593) in the current simulation and log it.

Setup (the baseline is built outside this repository):
    git archive f164593 src | tar -x -C /tmp/baseline && cd /tmp/baseline && colcon build
    ros2 launch turtlebot3_color_follower simulation.launch.py gui:=false     # this version
    # in a shell that sourced only /tmp/baseline/install:
    python3 tools/record_baseline.py out.csv --offset 0.25 --debug-window false
"""

import argparse
import csv
import math
import os
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Twist
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float32, String

ap = argparse.ArgumentParser()
ap.add_argument('out')
ap.add_argument('--offset', type=float, default=0.25)
ap.add_argument('--seconds', type=float, default=60.0)
ap.add_argument('--debug-window', default='false')
args = ap.parse_args()

rclpy.init()
node = rclpy.create_node('record_baseline')
now = {'sim_time': 0.0, 'state': '', 'error': 0.0, 'area': 0.0, 'cmd_linear': 0.0, 'cmd_angular': 0.0}
rows = []
TAN = math.tan(1.085595 / 2)


def on_clock(m):
    now['sim_time'] = m.clock.sec + m.clock.nanosec * 1e-9


def on_models(m):
    if 'waffle_pi' not in m.name:
        return
    i, (tx, ty) = m.name.index('waffle_pi'), (-4.15, 5.0)
    p, q, v = m.pose[i].position, m.pose[i].orientation, m.twist[i]
    yaw = math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
    fwd = math.cos(yaw) * (tx - p.x) + math.sin(yaw) * (ty - p.y) - 0.076
    left = -math.sin(yaw) * (tx - p.x) + math.cos(yaw) * (ty - p.y)
    now.update(true_x=p.x, true_y=p.y, true_yaw=yaw, true_w=v.angular.z,
               true_v=v.linear.x * math.cos(yaw) + v.linear.y * math.sin(yaw),
               true_error=-left / fwd / TAN if fwd > 0.05 else math.nan)


def on_cmd(m):
    now.update(cmd_linear=m.linear.x, cmd_angular=m.angular.z)
    rows.append(dict(now, wall_time=time.monotonic()))


node.create_subscription(Clock, '/clock', on_clock, qos_profile_sensor_data)
node.create_subscription(ModelStates, '/gazebo/model_states', on_models, 1)
node.create_subscription(Twist, '/cmd_vel', on_cmd, 50)
node.create_subscription(String, '/color_follower/state', lambda m: now.update(state=m.data), 10)
node.create_subscription(Float32, '/color_follower/normalized_error', lambda m: now.update(error=m.data), 10)
node.create_subscription(Float32, '/color_follower/target_area', lambda m: now.update(area=m.data), 10)
client = node.create_client(SetEntityState, '/gazebo/set_entity_state')
client.wait_for_service()


def place(x, y, yaw):
    r = SetEntityState.Request()
    r.state.name, r.state.reference_frame = 'waffle_pi', 'world'
    r.state.pose.position.x, r.state.pose.position.y, r.state.pose.position.z = x, y, 0.01
    r.state.pose.orientation.z, r.state.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    rclpy.spin_until_future_complete(node, client.call_async(r))


place(-4.15, 2.5, -math.pi / 2)                        # looking away while the nodes start
params = os.path.join(get_package_share_directory('turtlebot3_color_follower'), 'config', 'params.yaml')
env = dict(os.environ)
procs = [subprocess.Popen(['ros2', 'run', 'turtlebot3_color_follower', exe, '--ros-args',
                           '-r', f'__node:={name}', '--params-file', params, *extra],
                          env=env, start_new_session=True)
         for exe, name, extra in (
             ('color_detector', 'color_detector_node', ['-p', f'show_debug_window:={args.debug_window}']),
             ('smc_controller', 'smc_motion_controller_node', []))]
try:
    end = time.monotonic() + 4
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    place(-4.15, 2.5, math.pi / 2 + args.offset)
    rows.clear()
    start, wall = now['sim_time'], time.monotonic()
    while now['sim_time'] - start < args.seconds and time.monotonic() - wall < 10 * args.seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
finally:
    for p in procs:
        os.killpg(p.pid, signal.SIGINT)
    node.create_publisher(Twist, '/cmd_vel', 1).publish(Twist())
rtf = (now['sim_time'] - start) / (time.monotonic() - wall)
with open(args.out, 'x', newline='') as f:
    w = csv.DictWriter(f, rows[-1].keys(), restval='')
    w.writeheader()
    w.writerows({k: f'{v:.5f}' if isinstance(v, float) else v for k, v in r.items()} for r in rows)
states = [r['state'] for r in rows]
flips = sum(a == 'APPROACHING' and b == 'ALIGNING' for a, b in zip(states, states[1:]))
print(f'real-time factor {rtf:.2f}, approach fallbacks {flips}, reached HOLDING: {"HOLDING" in states}')
