#!/usr/bin/env python3
"""Keyboard teleoperation plus explicit autonomy control, in one terminal.

Speeds step like turtlebot3_teleop. Unlike it, the speeds are cleared whenever
the robot is under autonomous control, so nothing is left over on handback.
"""

import os
import select
import sys
import termios
import tty

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool

HELP = """
  w/x  forward/backward     a/d  left/right     s or space  stop
  m    take manual control (cancels autonomy)
  e    enable autonomy (robot takes over once the target is confirmed)
  q    quit
Any driving key also cancels an autonomous manoeuvre.
"""
STEP = {'w': (0.02, 0.0), 'x': (-0.02, 0.0), 'a': (0.0, 0.1), 'd': (0.0, -0.1)}


class OperatorTeleop(Node):

    def __init__(self):
        super().__init__('operator_teleop')
        self.v = self.w = 0.0
        self.state = None
        self.pub = self.create_publisher(Twist, '/cmd_vel_teleop', 1)
        self.client = self.create_client(SetBool, '/color_follower/set_autonomy')
        self.create_subscription(String, '/color_follower/state', self.on_state, 1)

    def on_state(self, msg):
        if msg.data != self.state:
            print(f'\r[{msg.data}]\033[K')
            self.state = msg.data
        if self.autonomous():
            self.v = self.w = 0.0

    def autonomous(self):
        return self.state in ('ALIGNING', 'APPROACHING', 'HOLDING', 'LOST')

    def set_autonomy(self, enabled):
        self.v = self.w = 0.0
        if not self.client.service_is_ready():
            print('\rvisual_servo_node is not running\033[K')
            return
        self.client.call_async(SetBool.Request(data=enabled))

    def on_key(self, key):
        if key in STEP:
            if self.autonomous():
                self.set_autonomy(False)
                return
            dv, dw = STEP[key]
            self.v = max(-0.26, min(0.26, round(self.v + dv, 3)))
            self.w = max(-1.0, min(1.0, round(self.w + dw, 3)))
            print(f'\rv={self.v:+.2f} m/s  w={self.w:+.1f} rad/s\033[K', end='', flush=True)
        elif key in ('s', ' '):
            self.v = self.w = 0.0
        elif key == 'm':
            self.set_autonomy(False)
        elif key == 'e':
            self.set_autonomy(True)

    def publish(self):
        msg = Twist()
        msg.linear.x, msg.angular.z = self.v, self.w
        self.pub.publish(msg)


def main():
    if not sys.stdin.isatty():
        sys.exit('operator_teleop needs an interactive terminal (use ros2 run, not ros2 launch)')
    settings = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = OperatorTeleop()
    print(HELP)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            if select.select([sys.stdin], [], [], 0.05)[0]:
                # Not sys.stdin.read(): its buffer would hide quickly typed keys from select().
                keys = os.read(sys.stdin.fileno(), 32).decode(errors='ignore')
                if 'q' in keys:
                    break
                for key in keys:
                    node.on_key(key)
            node.publish()
            rclpy.spin_once(node, timeout_sec=0.0)
            rclpy.spin_once(node, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        if rclpy.ok():
            node.v = node.w = 0.0
            node.publish()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
