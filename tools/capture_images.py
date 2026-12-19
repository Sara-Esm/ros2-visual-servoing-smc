#!/usr/bin/env python3
"""Capture the labelled perception test set from Gazebo (simulation.launch.py must be running).

Labels come from simulator ground truth, not from the detector.
"""

import csv
import math
import os
import sys
import time

import cv2
from cv_bridge import CvBridge
from gazebo_msgs.srv import SetEntityState
import rclpy
from sensor_msgs.msg import Image

TARGET, TAN = (-4.15, 5.0), math.tan(1.085595 / 2)
# x, y, yaw: the target is fully visible
POSITIVE = [(-4.15, 1.0, 1.57), (-4.15, 1.5, 1.75), (-4.15, 2.0, 1.40), (-4.15, 2.5, 1.97),
            (-4.15, 2.5, 1.17), (-4.15, 3.0, 1.57), (-4.15, 3.5, 1.80), (-4.15, 4.0, 1.57),
            (-4.30, 0.7, 1.50), (-4.20, 1.2, 1.20), (-3.00, 2.5, 2.00), (-1.00, 1.0, 2.20),
            (-3.50, 3.0, 2.20), (-2.50, 3.5, 2.60), (-4.60, 3.0, 1.30)]
# the target is out of view or hidden; mostly brick and wood
NEGATIVE = [(-4.60, 0.6, 0.30), (-4.30, 0.7, 0.30), (-4.30, 0.7, 0.00), (-3.50, 0.5, 0.20),
            (-3.00, 0.5, 0.40), (-1.50, 3.0, 3.14), (-2.50, 3.0, 3.14), (-3.50, 3.0, 3.14),
            (-2.00, -0.5, 0.00), (-2.00, -0.5, 1.57), (-4.50, -2.0, 1.57), (-3.00, -1.5, 0.80),
            (2.00, -3.0, 0.00), (-2.00, 2.5, -0.50), (-4.15, 2.5, -1.57)]

out = sys.argv[1]
os.makedirs(out, exist_ok=True)
rclpy.init()
node = rclpy.create_node('capture_images')
latest = []
node.create_subscription(Image, '/camera/image_raw', lambda m: latest.append(m), 1)
client = node.create_client(SetEntityState, '/gazebo/set_entity_state')
client.wait_for_service()
with open(os.path.join(out, 'labels.csv'), 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['file', 'target', 'true_error', 'distance', 'x', 'y', 'yaw'])
    for kind, poses in (('positive', POSITIVE), ('negative', NEGATIVE)):
        for i, (x, y, yaw) in enumerate(poses):
            r = SetEntityState.Request()
            r.state.name, r.state.reference_frame = 'waffle_pi', 'world'
            p = r.state.pose
            p.position.x, p.position.y, p.position.z = x, y, 0.01
            p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            rclpy.spin_until_future_complete(node, client.call_async(r))
            end = time.monotonic() + 1.5
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            name = f'{kind}_{i + 1:02d}.jpg'
            image = CvBridge().imgmsg_to_cv2(latest[-1], 'bgr8')
            cv2.imwrite(os.path.join(out, name), image, [cv2.IMWRITE_JPEG_QUALITY, 95])
            dx, dy = TARGET[0] - x, TARGET[1] - y
            fwd = math.cos(yaw) * dx + math.sin(yaw) * dy - 0.076
            left = -math.sin(yaw) * dx + math.cos(yaw) * dy
            error = f'{-left / fwd / TAN:.4f}' if kind == 'positive' else ''
            w.writerow([name, int(kind == 'positive'), error, f'{math.hypot(dx, dy):.2f}', x, y, yaw])
rclpy.shutdown()
