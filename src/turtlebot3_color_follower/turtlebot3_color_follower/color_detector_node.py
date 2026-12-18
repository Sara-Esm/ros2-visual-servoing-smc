#!/usr/bin/env python3
"""Camera image in, one stamped TargetObservation out."""

import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Image
from visual_servo_interfaces.msg import TargetObservation

from turtlebot3_color_follower import vision
from turtlebot3_color_follower.lifecycle import run


class ColorDetectorNode(Node):

    def __init__(self):
        super().__init__('color_detector_node')
        p = self.declare_parameter
        self.color = p('target_color', 'red').value.lower()
        self.min_area = p('min_area', 800.0).value
        self.min_circularity = p('min_circularity', 0.6).value
        self.debug_period = 1.0 / p('debug_rate', 10.0).value
        self.show = p('show_debug_window', False).value
        topic = p('image_topic', '/camera/image_raw').value
        if self.color not in vision.COLOR_RANGES:
            raise ValueError(f"target_color '{self.color}' not in {sorted(vision.COLOR_RANGES)}")

        self.bridge = CvBridge()
        self.last_debug = 0.0
        self.pub = self.create_publisher(TargetObservation, '/color_follower/observation', 1)
        self.pub_debug = self.create_publisher(Image, '/color_follower/debug_image', 1)
        # Depth 1: always work on the newest image instead of a growing backlog.
        self.sub = self.create_subscription(Image, topic, self.on_image, QoSProfile(depth=1))
        self.image_timeout = p('image_timeout', 5.0).value
        self.last_image = time.monotonic()
        self.create_timer(1.0, self.check_images, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'detecting {self.color} targets on {topic}')

    def check_images(self):
        """Exit if a camera is publishing but nothing arrives; the launch file restarts us.

        Seen in testing: after a detector process is killed or frozen, the DDS layer sometimes
        stops delivering images to it or to its successor. A new process fixes that.
        """
        silent = time.monotonic() - self.last_image
        if self.count_publishers(self.sub.topic_name) == 0:
            self.last_image = time.monotonic()           # simulation not started yet
        elif silent > self.image_timeout:
            self.get_logger().error(f'camera is publishing but no image for {silent:.0f} s, exiting')
            raise SystemExit(1)

    def on_image(self, msg):
        self.last_image = time.monotonic()
        start = time.perf_counter()
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f'cv_bridge: {e}', throttle_duration_sec=2.0)
            return
        found, rejected = vision.detect(frame, self.color, self.min_area, self.min_circularity)

        out = TargetObservation()
        out.header = msg.header  # keeps the acquisition stamp
        if found is not None:
            out.detected = True
            out.error = float(found.error)
            out.area = float(found.area)
            out.circularity = float(found.circularity)
        out.processing_time = time.perf_counter() - start
        self.pub.publish(out)
        self._debug(msg, frame, found, rejected)

    def _debug(self, msg, frame, found, rejected):
        now = time.monotonic()
        wanted = self.show or self.pub_debug.get_subscription_count() > 0
        if not wanted or now - self.last_debug < self.debug_period:
            return
        self.last_debug = now
        image = vision.draw(frame, found, rejected, self.color.upper())
        out = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')
        out.header = msg.header
        self.pub_debug.publish(out)
        if self.show:
            cv2.imshow('Color follower', image)
            cv2.waitKey(1)


def main(args=None):
    run(ColorDetectorNode, args=args)


if __name__ == '__main__':
    main()
