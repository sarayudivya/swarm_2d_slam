"""Self-sufficient per-robot swarm stack.

Launch this ONCE per robot (one terminal each) after Webots / real-robot
publishers are up. Every peer is discovered at runtime over the Zenoh
swarm network; there is no shared config file. Each invocation brings up:

    heartbeat_publisher + peer_subscriber + state + keyframe + map_merger + slam_toolbox
    + Nav2                              (if enable_nav2=true, default)
    + tf_bridge (scoped to this robot) (if enable_tf_bridge=true, default)
    + RViz2 for this robot             (if enable_rviz=true, default off)

Typical multi-robot workflow:

    Terminal 0: ros2 launch webots_platform simulation.launch.py
                (spawns the world + all robots from webots yaml)
    Terminal 1: ros2 launch ... robot_name:=ugv_01 swarm_robot_ids:=ugv_01,ugv_02,ugv_03
    Terminal 2: ... robot_name:=ugv_02 swarm_robot_ids:=ugv_01,ugv_02,ugv_03
    Terminal 3: ... robot_name:=ugv_03 swarm_robot_ids:=ugv_01,ugv_02,ugv_03
    ...

You can start the robot stacks in any order and at any time. Peers appear
in each other's ``/<id>/swarm/heartbeat`` topics (optional ``swarm_robot_ids``
allowlist; empty = discover all from the graph) and
``/swarm/state`` streams; map_merger picks up their keyframes when they arrive.

Args:
    robot_name (str): namespace; must match the Webots spawn name.
    swarm_robot_ids (str): comma-separated ids passed through to
        swarm_heartbeat (bool topic subscriptions). Use a single id for solo.
    origin_x, origin_y, origin_yaw (float): this robot's map-origin in the
        common world frame. Advertised on /swarm/state so peers can align.
    origin_known (bool, default false): set true once origin_* are real.
    enable_nav2 (bool, default true).
    enable_tf_bridge (bool, default true): run a tf_bridge that relays
        /<robot>/tf[_static] onto global /tf[_static]. Safe to leave on
        per robot -- duplicates are deduped by tf2; safe to disable if
        you run one global tf_bridge via swarm_all.launch.py.
    enable_rviz (bool, default false): open an RViz2 window for this robot.
"""

import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory


def _build(context, *args, **kwargs):
    robot_name = LaunchConfiguration('robot_name').perform(context)
    origin_x = float(LaunchConfiguration('origin_x').perform(context))
    origin_y = float(LaunchConfiguration('origin_y').perform(context))
    origin_yaw = float(LaunchConfiguration('origin_yaw').perform(context))
    origin_known = LaunchConfiguration('origin_known').perform(context).lower() \
        in ('true', '1', 'yes')
    world_anchor_robot_id = LaunchConfiguration(
        'world_anchor_robot_id').perform(context).strip()
    enable_nav2 = LaunchConfiguration('enable_nav2').perform(context)
    enable_rviz = LaunchConfiguration('enable_rviz').perform(context)
    enable_tf_bridge = LaunchConfiguration('enable_tf_bridge').perform(context)
    enable_aruco = LaunchConfiguration('enable_aruco').perform(context)
    marker_id_raw = LaunchConfiguration('marker_id').perform(context)
    swarm_robots_raw = LaunchConfiguration('swarm_robot_ids').perform(context)
    swarm_robot_ids = [
        x.strip() for x in swarm_robots_raw.split(',') if x.strip()]

    swarm_robot_ids = swarm_robot_ids or ['']

    common = {
        'robot_id': robot_name,
        'use_sim_time': True,
    }
    # peer_subscriber-only parameter; passed separately to avoid
    # "Parameter 'swarm_robot_ids' is not declared" warnings on every
    # other node that just shares the common dict.
    peers_params = {'swarm_robot_ids': swarm_robot_ids}
    origin_params = {
        'origin_x': origin_x,
        'origin_y': origin_y,
        'origin_yaw': origin_yaw,
        'origin_known': origin_known,
    }
    merger_params = {
        **common,
        **origin_params,
        'world_anchor_robot_id': world_anchor_robot_id,
    }

    actions = [
        LogInfo(msg=f'[swarm_bringup] starting stack for {robot_name}'),
    ]

    if enable_tf_bridge.lower() in ('true', '1', 'yes'):
        actions.append(Node(
            package='swarm_bringup',
            executable='tf_bridge_node',
            name='swarm_tf_bridge',
            output='screen',
            parameters=[{
                'robots': [robot_name],
                'auto_discover': True,
                'discovery_period_sec': 2.0,
                'use_sim_time': True,
            }],
            respawn=True, respawn_delay=2.0,
        ))

    actions += [
        Node(
            package='swarm_heartbeat',
            executable='heartbeat_publisher_node',
            name='swarm_heartbeat_pub',
            namespace=robot_name,
            output='screen',
            parameters=[common],
            respawn=True, respawn_delay=2.0,
        ),
        Node(
            package='swarm_heartbeat',
            executable='peer_subscriber_node',
            name='swarm_heartbeat_peers',
            namespace=robot_name,
            output='screen',
            parameters=[{**common, **peers_params}],
            respawn=True, respawn_delay=2.0,
        ),
        Node(
            package='swarm_state',
            executable='state_node',
            name='swarm_state',
            namespace=robot_name,
            output='screen',
            parameters=[{**common, **origin_params}],
            respawn=True, respawn_delay=2.0,
        ),
        Node(
            package='swarm_keyframe',
            executable='keyframe_node',
            name='swarm_keyframe',
            namespace=robot_name,
            output='screen',
            parameters=[common],
            respawn=True, respawn_delay=2.0,
        ),
        Node(
            package='swarm_map_merger',
            executable='map_merger_node',
            name='swarm_map_merger',
            namespace=robot_name,
            output='screen',
            parameters=[merger_params],
            respawn=True, respawn_delay=2.0,
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('swarm_slam'),
                    'launch', 'slam.launch.py')),
            launch_arguments={'robot_name': robot_name}.items(),
        ),
    ]

    if enable_nav2.lower() in ('true', '1', 'yes'):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('swarm_navigation'),
                    'launch', 'nav2.launch.py')),
            launch_arguments={'robot_name': robot_name}.items(),
        ))

    if enable_rviz.lower() in ('true', '1', 'yes'):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('swarm_bringup'),
                    'launch', 'rviz.launch.py')),
            launch_arguments={'robot_name': robot_name}.items(),
        ))

    if enable_aruco.lower() in ('true', '1', 'yes'):
        # Derive marker id from the robot name when the caller did not
        # override it: ugv_03 -> 3. This matches the default peer_marker_map
        # so observations are self-consistent with no extra configuration.
        if marker_id_raw and marker_id_raw != '-1':
            marker_id = int(marker_id_raw)
        else:
            digits = ''.join(c for c in robot_name if c.isdigit())
            marker_id = int(digits) if digits else -1
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('swarm_aruco'),
                    'launch', 'aruco.launch.py')),
            launch_arguments={
                'robot_name': robot_name,
                'marker_id': str(marker_id),
            }.items(),
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_name', default_value='ugv_01',
            description='Robot namespace; must match Webots spawn name.'),
        DeclareLaunchArgument(
            'swarm_robot_ids',
            default_value='',
            description='Optional comma-separated allowlist for heartbeat peers. '
                        'Empty (default): discover all swarm/heartbeat publishers. '
                        'Non-empty: only subscribe to these ids when advertised.'),
        DeclareLaunchArgument(
            'origin_x', default_value='0.0',
            description="This robot's map-origin X in the common world frame."),
        DeclareLaunchArgument(
            'origin_y', default_value='0.0',
            description="This robot's map-origin Y in the common world frame."),
        DeclareLaunchArgument(
            'origin_yaw', default_value='0.0',
            description="This robot's map-origin yaw (rad) in the world frame."),
        DeclareLaunchArgument(
            'origin_known', default_value='false',
            description='Set true once origin_{x,y,yaw} are trustworthy, so '
                        'peers can align. Leave false if this robot has no '
                        'global localisation source.'),
        DeclareLaunchArgument(
            'world_anchor_robot_id', default_value='',
            description='Optional. If set and origin_known is false at start, '
                        'swarm_map_merger waits for this robot_id before '
                        'adopting a world anchor from /swarm/state. Empty: '
                        'first peer with origin_known wins (legacy).'),
        DeclareLaunchArgument(
            'enable_nav2', default_value='true',
            description='Bring up Nav2 for this robot.'),
        DeclareLaunchArgument(
            'enable_tf_bridge', default_value='true',
            description='Run a tf_bridge scoped to this robot, relaying '
                        '/<robot>/tf[_static] onto global /tf[_static]. '
                        'Set false if a global tf_bridge is running '
                        'elsewhere (e.g. from swarm_all.launch.py).'),
        DeclareLaunchArgument(
            'enable_rviz', default_value='false',
            description='Open a per-robot RViz2 window. Default off to keep '
                        'headless / multi-robot runs lightweight.'),
        DeclareLaunchArgument(
            'enable_aruco', default_value='true',
            description='Run swarm_aruco detector on this robot. Peer sightings '
                        'are published on /swarm/observations and fed into '
                        'swarm_state to bootstrap origin_{x,y,yaw} even when '
                        "origin_known was false at launch. Set to 'false' if "
                        'the robot has no forward camera.'),
        DeclareLaunchArgument(
            'marker_id', default_value='-1',
            description='ArUco marker id physically attached to this robot. '
                        'When left at -1 the launcher derives it from the '
                        "trailing digits of robot_name (e.g. ugv_03 -> 3)."),
        OpaqueFunction(function=_build),
    ])
