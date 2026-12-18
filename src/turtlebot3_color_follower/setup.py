from glob import glob

from setuptools import setup

package_name = 'turtlebot3_color_follower'

setup(
    name=package_name,
    version='3.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/worlds', glob('worlds/*.world')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sara Esmaeili',
    maintainer_email='68889027+Sara-Esm@users.noreply.github.com',
    description='Shared autonomy and visual servoing for TurtleBot3 with P, PD and sliding mode control.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'color_detector = turtlebot3_color_follower.color_detector_node:main',
            'visual_servo = turtlebot3_color_follower.visual_servo_node:main',
            'operator_teleop = turtlebot3_color_follower.operator_teleop:main',
            'experiment = turtlebot3_color_follower.experiment:main',
        ],
    },
)
