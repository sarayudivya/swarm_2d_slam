"""Launch Nav2 for a single robot in our multi-robot swarm.

We spawn the Nav2 nodes directly rather than including
``nav2_bringup/navigation_launch.py`` because the stock launch hard-codes
``remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]``. Under our
``PushRosNamespace(robot_name)`` that pushes TF onto ``/<robot>/tf``, but the
Webots driver (see ``webots_platform/src/UGV_Driver.cpp``) publishes TF on
the *global* ``/tf`` with fully-prefixed frame names (``ugv_01/odom`` etc.),
so Nav2 would never see the ``odom -> base_link`` transform and the costmaps
would time out.

Two config substitutions happen before the nodes see their parameters:

1. ``ROBOT_NAME`` placeholder in ``config/nav2_params.yaml`` is replaced with
   the live robot name so one template serves N robots (map frames,
   base_link, topic remaps, etc.).
2. ``RewrittenYaml(root_key=robot_name, ...)`` wraps every top-level key in
   the YAML under ``<robot_name>/`` so parameter lookup lines up with the
   fully-qualified node names created by ``PushRosNamespace``.

Every Nav2 node is launched with ``respawn=True`` so a single node crashing
does not tear down the per-robot stack (swarm fault-tolerance requirement).
"""

import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace

from ament_index_python.packages import get_package_share_directory
from nav2_common.launch import RewrittenYaml


_LIFECYCLE_NODES = [
    'controller_server',
    'smoother_server',
    'planner_server',
    'behavior_server',
    'bt_navigator',
    'waypoint_follower',
    'velocity_smoother',
]


def _materialize(context, *args, **kwargs):
    robot_name = LaunchConfiguration('robot_name').perform(context)

    pkg_share = get_package_share_directory('swarm_navigation')
    template = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    with open(template, 'r') as fh:
        text = fh.read()
    text = text.replace('ROBOT_NAME', robot_name)

    tmp = tempfile.NamedTemporaryFile(
        mode='w', delete=False, suffix='.yaml',
        prefix=f'nav2_{robot_name}_')
    tmp.write(text)
    tmp.flush()
    tmp.close()

    params = RewrittenYaml(
        source_file=tmp.name,
        root_key=robot_name,
        param_rewrites={},
        convert_types=True)

    common_args = ['--ros-args', '--log-level', 'info']
    cmd_vel_nav = [('cmd_vel', 'cmd_vel_nav')]
    cmd_vel_out = [('cmd_vel', 'cmd_vel_nav'),
                   ('cmd_vel_smoothed', 'cmd_vel')]

    nav_nodes = [
        Node(package='nav2_controller',  executable='controller_server',
             name='controller_server', output='screen',
             respawn=True, respawn_delay=2.0,
             parameters=[params], arguments=common_args,
             remappings=cmd_vel_nav),

        Node(package='nav2_smoother',    executable='smoother_server',
             name='smoother_server', output='screen',
             respawn=True, respawn_delay=2.0,
             parameters=[params], arguments=common_args),

        Node(package='nav2_planner',     executable='planner_server',
             name='planner_server', output='screen',
             respawn=True, respawn_delay=2.0,
             parameters=[params], arguments=common_args),

        Node(package='nav2_behaviors',   executable='behavior_server',
             name='behavior_server', output='screen',
             respawn=True, respawn_delay=2.0,
             parameters=[params], arguments=common_args),

        Node(package='nav2_bt_navigator', executable='bt_navigator',
             name='bt_navigator', output='screen',
             respawn=True, respawn_delay=2.0,
             parameters=[params], arguments=common_args),

        Node(package='nav2_waypoint_follower', executable='waypoint_follower',
             name='waypoint_follower', output='screen',
             respawn=True, respawn_delay=2.0,
             parameters=[params], arguments=common_args),

        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', output='screen',
             respawn=True, respawn_delay=2.0,
             parameters=[params], arguments=common_args,
             remappings=cmd_vel_out),

        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             arguments=common_args,
             parameters=[{'use_sim_time': True,
                          'autostart':    True,
                          'bond_timeout': 4.0,
                          'node_names':   _LIFECYCLE_NODES}]),
    ]

    return [
        GroupAction(actions=[PushRosNamespace(namespace=robot_name)] + nav_nodes)
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_name', default_value='ugv_01',
            description='Robot namespace; must match the Webots spawn name.'),
        OpaqueFunction(function=_materialize),
    ])
