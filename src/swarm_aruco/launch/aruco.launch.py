"""Standalone launch for the ArUco detector.

Usually you don't invoke this directly -- swarm_robot.launch.py already
includes it when ``enable_aruco:=true`` is passed. Exposed here for
debugging: ``ros2 launch swarm_aruco aruco.launch.py robot_name:=ugv_01``.
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory


def _build(context, *args, **kwargs):
    robot_name = LaunchConfiguration('robot_name').perform(context)
    marker_id = int(LaunchConfiguration('marker_id').perform(context))
    params_file = LaunchConfiguration('params_file').perform(context)
    if not params_file:
        params_file = os.path.join(
            get_package_share_directory('swarm_aruco'),
            'config', 'aruco.yaml')

    return [
        Node(
            package='swarm_aruco',
            executable='aruco_detector_node',
            name='swarm_aruco_detector',
            namespace=robot_name,
            output='screen',
            parameters=[params_file, {
                'robot_id': robot_name,
                'my_marker_id': marker_id,
                'use_sim_time': True,
            }],
            respawn=True, respawn_delay=3.0,
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='ugv_01'),
        DeclareLaunchArgument(
            'marker_id', default_value='1',
            description='ArUco marker id physically attached to this robot '
                        '(used to filter self-detections).'),
        DeclareLaunchArgument(
            'params_file', default_value='',
            description='Optional override of the aruco parameters YAML.'),
        OpaqueFunction(function=_build),
    ])
