#!/usr/bin/env python3
"""Shared-autonomy motion node: the only intended publisher of /cmd_vel.

All decisions live in supervisor.py and controllers.py; this file connects them to ROS.
"""

import math
import time

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import SetBool
from visual_servo_interfaces.msg import ServoStatus, TargetObservation

from turtlebot3_color_follower.controllers import make_controller
from turtlebot3_color_follower.lifecycle import run
from turtlebot3_color_follower.supervisor import (
    OPERATOR_STATES, Config, Observation, Supervisor)

GAINS = {  # parameter names per controller, with defaults
    'p': {'kp': 2.2},
    'pd': {'kp': 2.2, 'kd': 0.2, 'tau': 0.1},
    'smc': {'lam': 2.0, 'k': 0.6, 'phi': 0.37},
}
DISTURBANCE = ('disturbance.magnitude', 'disturbance.start', 'disturbance.duration')


class VisualServoNode(Node):

    def __init__(self):
        super().__init__('visual_servo_node')
        for name, value in vars(Config()).items():
            self.declare_parameter(name, value)
        self.declare_parameter('controller', 'p')
        self.declare_parameter('max_angular_speed', 0.6)
        self.declare_parameter('horizontal_fov', 1.085595)
        for c, gains in GAINS.items():
            for g, value in gains.items():
                self.declare_parameter(f'{c}.{g}', value)
        # Experiment input: constant rate added to the saturated controller output,
        # timed from the start of alignment. Zero magnitude in normal operation.
        for name in DISTURBANCE:
            self.declare_parameter(name, 0.0)
        cmd_topic = self.declare_parameter('cmd_vel_topic', '/cmd_vel').value
        rate = self.declare_parameter('publish_rate', 30.0).value

        self.sup = Supervisor(self._controller({}), self._config({}))
        self.disturbance = self._disturbance({})
        self.add_on_set_parameters_callback(self._on_parameters)

        self.pub_cmd = self.create_publisher(Twist, cmd_topic, 1)
        self.pub_state = self.create_publisher(String, '/color_follower/state', 1)
        self.pub_status = self.create_publisher(ServoStatus, '/color_follower/status', 10)
        self.create_subscription(TargetObservation, '/color_follower/observation', self.on_observation, 1)
        self.create_subscription(Twist, '/cmd_vel_teleop', self.on_teleop, 1)
        self.create_service(SetBool, '/color_follower/set_autonomy', self.on_set_autonomy)

        self._last_ros = 0.0
        self._logged = None
        # Steady clock, so watchdogs and the zero command keep running if /clock stops.
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / rate, self.tick, clock=steady)
        self.create_timer(5.0, self.check_publishers, clock=steady)
        self.get_logger().info(f'ready: controller={self.sup.controller.name}, autonomy armed')

    # --- parameters ---------------------------------------------------------

    def _get(self, name, changes):
        return changes[name] if name in changes else self.get_parameter(name).value

    def _controller(self, ch):
        name = self._get('controller', ch)
        gains = {g: self._get(f'{name}.{g}', ch) for g in GAINS.get(name, {})}
        if name == 'smc':
            gains['tan_half_fov'] = math.tan(self._get('horizontal_fov', ch) / 2)
        return make_controller(name, limit=self._get('max_angular_speed', ch), **gains)

    def _config(self, ch):
        return Config(**{n: self._get(n, ch) for n in vars(Config())})

    def _disturbance(self, ch):
        return tuple(self._get(n, ch) for n in DISTURBANCE)

    def _on_parameters(self, params):
        """Accept changes only while the operator is in charge, never mid-manoeuvre."""
        if self.sup.state not in OPERATOR_STATES:
            return SetParametersResult(successful=False, reason='autonomy is active')
        changes = {p.name: p.value for p in params}
        try:
            controller, config = self._controller(changes), self._config(changes)
        except (TypeError, ValueError) as e:
            return SetParametersResult(successful=False, reason=str(e))
        self.sup.controller, self.sup.cfg = controller, config
        self.disturbance = self._disturbance(changes)
        return SetParametersResult(successful=True)

    # --- inputs -------------------------------------------------------------

    def _ros_now(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now < self._last_ros - 0.5:
            self.get_logger().warn('ROS time jumped backwards')
            self.sup.clock_reset()
        self._last_ros = now
        return now

    def on_observation(self, msg):
        obs = Observation(Time.from_msg(msg.header.stamp).nanoseconds * 1e-9,
                          msg.detected, msg.error, msg.area)
        rejected = self.sup.on_observation(obs, self._ros_now(), time.monotonic())
        if rejected:
            self.get_logger().warn(f'observation rejected: {rejected}', throttle_duration_sec=2.0)
        self.tick()  # act on the measurement now instead of at the next timer tick

    def on_teleop(self, msg):
        self.sup.on_teleop(msg.linear.x, msg.angular.z, time.monotonic())

    def on_set_autonomy(self, request, response):
        self.sup.set_autonomy(request.data)
        self.tick()
        response.success, response.message = True, self.sup.state.value
        return response

    # --- output -------------------------------------------------------------

    def _injected(self, now):
        # Only while the robot may move: it must not override the stop on a missed detection.
        magnitude, start, duration = self.disturbance
        if magnitude == 0.0 or not self.sup.may_move() or self.sup.autonomy_started is None:
            return 0.0
        return magnitude if start <= now - self.sup.autonomy_started < start + duration else 0.0

    def tick(self):
        now = self._ros_now()
        linear, angular = self.sup.step(time.monotonic())
        disturbance = self._injected(now)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(linear), float(angular + disturbance)
        self.pub_cmd.publish(cmd)

        state = self.sup.state
        self.pub_state.publish(String(data=state.value))
        st = ServoStatus()
        st.header.stamp = self.get_clock().now().to_msg()
        st.state, st.controller, st.reason = state.value, self.sup.controller.name, self.sup.reason
        last = self.sup.last
        if last is not None:
            ns = round(last.stamp * 1e9)
            st.source_stamp = TimeMsg(sec=ns // 10**9, nanosec=ns % 10**9)
            st.observation_age = now - last.stamp
            st.detected, st.error, st.area = last.detected, last.error, last.area
        st.angular_feedback = float(self.sup.feedback)
        st.disturbance = float(disturbance)
        st.cmd_linear, st.cmd_angular = cmd.linear.x, cmd.angular.z
        self.pub_status.publish(st)
        if state is not self._logged:
            self.get_logger().info(f'{state.value}: {self.sup.reason}')
            self._logged = state

    def check_publishers(self):
        n = self.count_publishers(self.pub_cmd.topic_name)
        if n > 1:
            self.get_logger().error(
                f'{n} publishers on {self.pub_cmd.topic_name}; remap teleop to /cmd_vel_teleop',
                throttle_duration_sec=10.0)

    def stop_robot(self):
        for _ in range(3):
            self.pub_cmd.publish(Twist())
            time.sleep(0.03)


def main(args=None):
    run(VisualServoNode, before_shutdown=VisualServoNode.stop_robot, args=args)


if __name__ == '__main__':
    main()
