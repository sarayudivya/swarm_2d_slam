"""Launch an RViz2 instance dedicated to one robot in the swarm.

Substitutes ``ROBOT_NAME`` in ``config/rviz/swarm_robot.rviz.template`` at
launch time so a single RViz config template serves N robots. Each RViz
window is pinned to the robot's ``<robot_name>/map`` fixed frame and shows:
the robot's TF tree, slam_toolbox map, the locally merged global map, live
laser scan, global plan, local costmap, and the swarm-wide state topic.

The RViz node itself is placed in the robot's namespace so relative topic
subscriptions (e.g. ``local_costmap/costmap``) resolve under
``/<robot_name>/``.
"""

import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory


def _materialize(context, *args, **kwargs):
    robot_name = LaunchConfiguration('robot_name').perform(context)

    pkg_share = get_package_share_directory('swarm_bringup')
    template = os.path.join(pkg_share, 'config', 'rviz',
                            'swarm_robot.rviz.template')

    with open(template, 'r') as fh:
        text = fh.read()
    text = text.replace('ROBOT_NAME', robot_name)

    tmp = tempfile.NamedTemporaryFile(
        mode='w', delete=False, suffix='.rviz',
        prefix=f'rviz_{robot_name}_')
    tmp.write(text)
    tmp.flush()
    tmp.close()

    return [
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            namespace=robot_name,
            arguments=['-d', tmp.name, '--ros-args',
                       '-r', '__node:=rviz2'],
            parameters=[{'use_sim_time': True}],
            output='log',
            respawn=False,
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_name', default_value='ugv_01',
            description='Robot namespace; must match the Webots spawn name.'),
        OpaqueFunction(function=_materialize),
    ])
