#!/usr/bin/env python3
"""Type the README key sequence into operator_teleop and watch the simulated robot.

Start simulation.launch.py with x:=-4.6 y:=0.6 yaw:=0.3, then color_follower.launch.py, then this.
The last step interrupts the visual_servo process during an approach and checks that the robot stops.
"""

import math
import os
import pty
import signal
import subprocess
import time
import tty

from gazebo_msgs.msg import ModelStates
import rclpy
from std_msgs.msg import String

rclpy.init()
node = rclpy.create_node('check_keyboard_demo')
now = {'state': None, 'v': 0.0, 'w': 0.0, 'x': 0.0, 'y': 0.0}


def on_models(m):
    i = m.name.index('waffle_pi')
    q, t = m.pose[i].orientation, m.twist[i]
    yaw = math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
    now.update(v=t.linear.x * math.cos(yaw) + t.linear.y * math.sin(yaw), w=t.angular.z,
               x=m.pose[i].position.x, y=m.pose[i].position.y)


node.create_subscription(ModelStates, '/gazebo/model_states', on_models, 1)
node.create_subscription(String, '/color_follower/state', lambda m: now.update(state=m.data), 10)


def until(condition, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.02)
        if condition():
            return True
    return False


def report(step, ok):
    print(f"{'ok  ' if ok else 'FAIL'} {step:58s} {now['state']:11s} v={now['v']:+.3f} w={now['w']:+.3f} "
          f"x={now['x']:.2f} y={now['y']:.2f}", flush=True)


master, slave = pty.openpty()
tty.setraw(slave)
keys = subprocess.Popen(['ros2', 'run', 'turtlebot3_color_follower', 'operator_teleop'], stdin=slave,
                        stdout=subprocess.DEVNULL)


def press(text):
    for c in text:
        os.write(master, c.encode())
        until(lambda: False, 0.15)


def still():
    return abs(now['v']) < 0.01 and abs(now['w']) < 0.02


try:
    until(lambda: False, 3.0)
    press('wwwww')
    report('w x5: drives, bricks in view, no takeover', until(lambda: now['v'] > 0.08, 3) and not until(
        lambda: now['state'] != 'WAITING', 3))
    press('aaa')
    report('a x3: turns, target appears, takeover', until(lambda: now['state'] == 'ALIGNING', 20))
    report('approach', until(lambda: now['state'] == 'APPROACHING', 20))
    report('hold', until(lambda: now['state'] == 'HOLDING', 120))
    until(lambda: False, 1.0)
    report('stationary while holding', not until(lambda: not still(), 5))
    press('m')
    report('m: manual, no leftover motion', until(lambda: now['state'] == 'MANUAL', 2)
           and not until(lambda: not still(), 2))
    press('xxxxx')
    report('x x5: reverses, target visible, no takeover', until(lambda: now['v'] < -0.08, 3)
           and not until(lambda: now['state'] != 'MANUAL', 8))
    press('s')
    report('s: stops', until(still, 2))
    press('e')
    report('e: autonomy resumes', until(lambda: now['state'] == 'APPROACHING' and now['v'] > 0.05, 10))
    pid = int(subprocess.run(['pgrep', '-f', 'lib/turtlebot3_color_follower/visual_servo'],
                             capture_output=True, text=True).stdout.split()[0])
    os.kill(pid, signal.SIGINT)
    stopped = until(still, 3)
    report('SIGINT to visual_servo while driving: robot stops', stopped and not until(lambda: not still(), 3))
finally:
    os.write(master, b'q')
    time.sleep(0.5)
    keys.terminate()
