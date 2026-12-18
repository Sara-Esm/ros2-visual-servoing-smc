"""The real nodes as separate processes, without Gazebo."""

import os
import random
import signal
import subprocess
import sys
import time

import numpy as np
import pytest

os.environ['ROS_DOMAIN_ID'] = str(random.randint(100, 200))
os.environ['ROS_LOCALHOST_ONLY'] = '1'

from geometry_msgs.msg import Twist  # noqa: E402
import rclpy  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402
from std_srvs.srv import SetBool  # noqa: E402
from visual_servo_interfaces.msg import ServoStatus, TargetObservation  # noqa: E402


class Rig:
    """Publishes observations on wall time and records what the node commands."""

    def __init__(self, node):
        self.node, self.cmds, self.state, self.obs = node, [], None, []
        node.create_subscription(Twist, '/cmd_vel', self.on_cmd, 100)
        node.create_subscription(ServoStatus, '/color_follower/status', self.on_status, 10)
        node.create_subscription(TargetObservation, '/color_follower/observation', self.obs.append, 10)
        self.pub = node.create_publisher(TargetObservation, '/color_follower/observation', 1)
        self.image = node.create_publisher(Image, '/camera/image_raw', 1)
        self.auto = node.create_client(SetBool, '/color_follower/set_autonomy')

    def on_cmd(self, m):
        self.cmds.append((m.linear.x, m.angular.z))

    def on_status(self, m):
        self.state = m.state

    def send(self, detected, error=0.0):
        m = TargetObservation(detected=detected, error=error, area=0.01 if detected else 0.0)
        m.header.stamp = self.node.get_clock().now().to_msg()
        self.pub.publish(m)

    def run(self, until, see=None, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if see is not None:
                self.send(True, see)
            # Publish at about 30 Hz and handle everything that arrives in between.
            pause = time.monotonic() + 0.03
            while time.monotonic() < pause:
                rclpy.spin_once(self.node, timeout_sec=0.005)
            if until():
                return True
        return False


@pytest.fixture
def rig():
    rclpy.init()
    node = rclpy.create_node('test_rig')
    yield Rig(node)
    node.destroy_node()
    rclpy.shutdown()


@pytest.fixture
def process():
    started = []

    def start(module, *args):
        p = subprocess.Popen([sys.executable, '-m', f'turtlebot3_color_follower.{module}', *args],
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        started.append(p)
        return p
    yield start
    for p in started:
        if p.poll() is None:
            p.kill()
        p.communicate()


@pytest.mark.parametrize('sig', [signal.SIGINT, signal.SIGTERM])
def test_stop_command_is_sent_on_shutdown(rig, process, sig):
    """D7: the baseline failed to publish because its context was already shut down."""
    p = process('visual_servo_node')
    assert rig.run(lambda: rig.state == 'ALIGNING' and rig.cmds[-1][1] != 0.0, see=0.5)
    rig.cmds.clear()
    p.send_signal(sig)
    assert rig.run(lambda: p.poll() is not None, see=0.5)    # target still visible
    rig.run(lambda: False, timeout=0.3)
    assert rig.cmds[-1] == (0.0, 0.0)
    assert 'Traceback' not in p.stdout.read()


def test_override_service(rig, process):
    process('visual_servo_node')
    assert rig.run(lambda: rig.state == 'ALIGNING', see=0.5)
    done = rig.auto.call_async(SetBool.Request(data=False))
    assert rig.run(done.done, see=0.5)
    assert done.result().message == 'MANUAL'
    rig.run(lambda: False, see=0.5, timeout=0.2)
    rig.cmds.clear()
    rig.run(lambda: False, see=0.5, timeout=1.0)
    assert rig.state == 'MANUAL' and set(rig.cmds) == {(0.0, 0.0)}


def test_disturbance_does_not_override_the_stop_on_a_missed_detection(rig, process):
    process('visual_servo_node', '--ros-args', '-p', 'alignment_only:=true', '-p', 'p.kp:=0.0001',
            '-p', 'disturbance.magnitude:=0.15', '-p', 'disturbance.duration:=1000.0')

    def disturbed():
        return rig.state == 'ALIGNING' and rig.cmds[-1][1] == pytest.approx(0.15, abs=0.01)
    assert rig.run(disturbed, see=0.0)
    rig.send(False)                                      # one miss: the state stays ALIGNING
    rig.run(lambda: False, timeout=0.1)                  # let it arrive
    rig.cmds.clear()
    rig.run(lambda: False, timeout=0.2)                  # shorter than the watchdog
    assert rig.state == 'ALIGNING' and rig.cmds and set(rig.cmds) == {(0.0, 0.0)}
    assert rig.run(disturbed, see=0.0)                   # continues when the target is back


def test_detector_preserves_the_image_stamp(rig, process):
    process('color_detector_node')
    frame = np.full((480, 640, 3), 170, np.uint8)
    yy, xx = np.ogrid[:480, :640]
    frame[(xx - 480) ** 2 + (yy - 240) ** 2 < 1600] = (0, 0, 220)
    msg = Image(height=480, width=640, encoding='bgr8', step=1920, data=frame.tobytes())
    msg.header.stamp.sec, msg.header.stamp.nanosec = 1234, 567

    def got():
        rig.image.publish(msg)
        return bool(rig.obs)
    assert rig.run(got)
    m = rig.obs[0]
    assert (m.header.stamp.sec, m.header.stamp.nanosec) == (1234, 567)
    assert m.detected and m.error == pytest.approx(0.5, abs=0.01)


def test_operator_keyboard(rig, process):
    """Drive, lose control to autonomy, take it back with 'm', re-arm with 'e'."""
    import pty
    import tty
    process('visual_servo_node')
    master, slave = pty.openpty()
    tty.setraw(slave)
    keys = subprocess.Popen([sys.executable, '-m', 'turtlebot3_color_follower.operator_teleop'],
                            stdin=slave, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        assert rig.run(lambda: rig.state == 'WAITING')
        rig.run(lambda: False, timeout=1.5)
        os.write(master, b'www')
        assert rig.run(lambda: rig.cmds[-1][0] == pytest.approx(0.06))
        assert rig.run(lambda: rig.state == 'ALIGNING', see=0.5)
        os.write(master, b'm')
        assert rig.run(lambda: rig.state == 'MANUAL', see=0.5)
        rig.run(lambda: False, see=0.5, timeout=0.2)         # messages still in transit
        rig.cmds.clear()
        rig.run(lambda: False, see=0.5, timeout=1.0)
        assert set(rig.cmds) == {(0.0, 0.0)}                 # the earlier 'www' is forgotten
        os.write(master, b'x')
        assert rig.run(lambda: rig.cmds[-1][0] == pytest.approx(-0.02), see=0.5)
        os.write(master, b'e')
        assert rig.run(lambda: rig.state == 'ALIGNING', see=0.5)
        os.write(master, b'w')                               # a driving key is an override too
        assert rig.run(lambda: rig.state == 'MANUAL', see=0.5)
        os.write(master, b'q')
        assert rig.run(lambda: keys.poll() is not None)
    finally:
        keys.kill()
        keys.wait()
        os.close(master)
        os.close(slave)


def test_detector_exits_when_the_camera_goes_silent(rig):
    p = subprocess.Popen([sys.executable, '-m', 'turtlebot3_color_follower.color_detector_node',
                          '--ros-args', '-p', 'image_timeout:=1.5'],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        # The rig's image publisher exists but sends nothing.
        assert rig.run(lambda: p.poll() is not None, timeout=15)
        assert p.returncode == 1 and 'no image for' in p.stdout.read()
    finally:
        p.kill()
        p.wait()
