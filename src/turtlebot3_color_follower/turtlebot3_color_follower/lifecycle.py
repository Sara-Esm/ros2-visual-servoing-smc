"""Spin a node so that SIGINT/SIGTERM leave the ROS context valid for a last message.

rclpy's default handler shuts the context down first, after which the final stop
command can no longer be published.
"""

import signal

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions


def run(node_factory, before_shutdown=None, args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda signum, frame: stop.append(signum))
    node = node_factory()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not stop and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    finally:
        if before_shutdown is not None and rclpy.ok():
            before_shutdown(node)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
