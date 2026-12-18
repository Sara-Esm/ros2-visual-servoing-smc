"""Gazebo house, TurtleBot3 Waffle Pi and the coloured spherical target."""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

RGB = {'red': '1 0 0', 'green': '0 1 0', 'blue': '0 0 1', 'yellow': '1 1 0'}


def target_sdf(color, radius):
    rgb = RGB[color]
    sphere = f'<geometry><sphere><radius>{radius}</radius></sphere></geometry>'
    return f"""<?xml version="1.0"?>
<sdf version="1.6"><model name="target"><static>true</static><link name="link">
  <visual name="visual">{sphere}
    <material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material></visual>
  <collision name="collision">{sphere}</collision>
</link></model></sdf>"""


def spawn(context):
    arg = context.launch_configurations
    fd, path = tempfile.mkstemp(prefix='visual_servo_target_', suffix='.sdf')
    with os.fdopen(fd, 'w') as f:
        f.write(target_sdf(arg['target_color'], 0.15))
    waffle = os.path.join(get_package_share_directory('turtlebot3_gazebo'),
                          'models', 'turtlebot3_waffle_pi', 'model.sdf')

    def entity(name, file, x, y, z, yaw='0'):
        return Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                    arguments=['-entity', name, '-file', file, '-x', x, '-y', y, '-z', z,
                               '-Y', yaw, '-timeout', '120'])
    return [
        entity('waffle_pi', waffle, arg['x'], arg['y'], '0.01', arg['yaw']),
        TimerAction(period=2.0, actions=[
            entity('target', path, arg['target_x'], arg['target_y'], '0.15')]),
    ]


def generate_launch_description():
    share = get_package_share_directory('turtlebot3_color_follower')
    models = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'models')
    args = {
        'gui': 'true', 'target_color': 'red',
        'x': '-2.0', 'y': '-0.5', 'yaw': '0.0',          # stock TurtleBot3 house start
        'target_x': '-4.15', 'target_y': '5.0',          # original target position
    }
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()] + [
            # Set explicitly so that other workspaces sourced in the shell do not interfere.
            SetEnvironmentVariable('GAZEBO_MODEL_PATH', models + ':/usr/share/gazebo-11/models'),
            SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', '/opt/ros/humble/lib'),
            SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
            ExecuteProcess(output='screen', cmd=[
                'gzserver', os.path.join(share, 'worlds', 'house.world'),
                '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so',
                '--ros-args', '--params-file', os.path.join(share, 'config', 'gazebo.yaml'), '--']),
            ExecuteProcess(cmd=['gzclient'], condition=IfCondition(LaunchConfiguration('gui'))),
            OpaqueFunction(function=spawn),
        ])
