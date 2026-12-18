"""Perception and shared-autonomy control (start simulation.launch.py first)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = os.path.join(get_package_share_directory('turtlebot3_color_follower'),
                          'config', 'params.yaml')
    show = ParameterValue(LaunchConfiguration('show_debug'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('target_color', default_value='red',
                              description='red | green | blue | yellow (match the simulation)'),
        DeclareLaunchArgument('controller', default_value='smc', description='p | pd | smc'),
        DeclareLaunchArgument('show_debug', default_value='false',
                              description='open an OpenCV window; needs a display'),
        Node(package='turtlebot3_color_follower', executable='color_detector', output='screen',
             respawn=True, respawn_delay=2.0,     # the robot waits in LOST or WAITING meanwhile
             parameters=[params, {'target_color': LaunchConfiguration('target_color'),
                                  'show_debug_window': show}]),
        Node(package='turtlebot3_color_follower', executable='visual_servo', output='screen',
             parameters=[params, {'controller': LaunchConfiguration('controller')}]),
    ])
