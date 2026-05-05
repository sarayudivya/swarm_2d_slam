"""Spawn the swarm stack for every robot in the swarm.

Fully decentralised: reads NO shared robots.yaml. Robot names come from
one of two sources:

1. ``robots`` argument: comma-separated list, e.g.
   ``robots:=ugv_01,ugv_02,ugv_03``.
2. Live topic graph (``auto_discover_robots:=true``, default): scan
   ``/<ns>/tf_static`` publishers for ``discover_wait_sec`` and launch a
   stack per namespace found. This is the usual path when you don't know
   the fleet size up front -- just run Webots (or the real robot
   publishers), wait for them to be up, then run this launch.

The per-process ``tf_bridge_node`` always runs with ``auto_discover=true``,
so even if per-robot SLAM/Nav2 aren't launched yet, any new robot's TF
topics get bridged the moment they appear.

Args:
    robots (str): comma-separated robot name list; optional.
    auto_discover_robots (bool, default true): scan topic graph when
        ``robots`` is empty.
    discover_wait_sec (float, default 5.0): scan window before launching.
    stagger_sec (float, default 4.0): delay between successive robot
        bring-ups to avoid Nav2 lifecycle race storms.
    enable_nav2 (bool, default true).
    enable_rviz (bool, default false): open one RViz2 window per robot.
    enable_tf_bridge (bool, default true): bridge namespaced /<ns>/tf to /tf.
"""

import os
import re
import time

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory


_TF_TOPIC_RE = re.compile(r'^/(?P<ns>[A-Za-z_][\w/]*)/tf(?:_static)?$')


def _discover_robots_from_topic_graph(wait_sec: float) -> list[str]:
    """Spin a throwaway rclpy node and collect /<ns>/tf[_static] namespaces."""
    try:
        import rclpy
    except ImportError:
        return []

    own_init = False
    if not rclpy.ok():
        rclpy.init()
        own_init = True
    node = rclpy.create_node('swarm_all_discovery')
    try:
        end = time.time() + max(0.5, wait_sec)
        found: set[str] = set()
        while time.time() < end:
            for topic, types in node.get_topic_names_and_types():
                if 'tf2_msgs/msg/TFMessage' not in types:
                    continue
                m = _TF_TOPIC_RE.match(topic)
                if not m:
                    continue
                ns = m.group('ns')
                if ns and ns not in ('tf', 'tf_static'):
                    found.add(ns)
            time.sleep(0.25)
        return sorted(found)
    finally:
        node.destroy_node()
        if own_init:
            rclpy.shutdown()


def _build(context, *args, **kwargs):
    robots_csv = LaunchConfiguration('robots').perform(context).strip()
    auto_discover = LaunchConfiguration('auto_discover_robots').perform(context).lower() in ('true', '1', 'yes')
    discover_wait = float(LaunchConfiguration('discover_wait_sec').perform(context))
    stagger = float(LaunchConfiguration('stagger_sec').perform(context))
    enable_nav2 = LaunchConfiguration('enable_nav2').perform(context)
    enable_rviz = LaunchConfiguration('enable_rviz').perform(context)
    enable_tf_bridge = LaunchConfiguration('enable_tf_bridge').perform(context).lower() in ('true', '1', 'yes')

    robot_names: list[str] = [r.strip() for r in robots_csv.split(',') if r.strip()]
    source = 'robots=' if robot_names else ''

    if not robot_names and auto_discover:
        discovered = _discover_robots_from_topic_graph(discover_wait)
        robot_names = discovered
        if robot_names:
            source = f'auto-discover (topic graph, {discover_wait:.1f}s)'

    swarm_robot_launch = os.path.join(
        get_package_share_directory('swarm_bringup'),
        'launch', 'swarm_robot.launch.py')

    actions: list = []

    # TF bridge runs with auto_discover=true so late-arriving robots still
    # get bridged even if per-robot SLAM/Nav2 aren't launched for them.
    if enable_tf_bridge:
        actions.append(Node(
            package='swarm_bringup',
            executable='tf_bridge_node',
            name='swarm_tf_bridge',
            output='screen',
            parameters=[{
                'robots': robot_names or [''],
                'auto_discover': True,
                'discovery_period_sec': 2.0,
                'use_sim_time': True,
            }],
            respawn=True, respawn_delay=2.0,
        ))

    if not robot_names:
        actions.append(LogInfo(
            msg='[swarm_all] no robots resolved from robots= or topic-graph '
                'discovery. tf_bridge is still running in auto-discover '
                'mode; pass robots:=ugv_01,ugv_02 to launch per-robot '
                'SLAM/Nav2 stacks, or ensure the Webots/robot publishers '
                'come up before discover_wait_sec expires.'))
        return actions

    actions.append(LogInfo(
        msg=f'[swarm_all] launching {len(robot_names)} robot stack(s) '
            f'({", ".join(robot_names)}) via {source}'))

    for idx, name in enumerate(robot_names):
        delay = idx * stagger
        actions.append(TimerAction(
            period=delay,
            actions=[IncludeLaunchDescription(
                PythonLaunchDescriptionSource(swarm_robot_launch),
                launch_arguments={
                    'robot_name': name,
                    'enable_nav2': enable_nav2,
                    'enable_rviz': enable_rviz,
                    # swarm_all already runs one global tf_bridge above;
                    # disable the per-robot one to avoid duplicate work.
                    'enable_tf_bridge': 'false',
                }.items(),
            )],
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robots', default_value='',
            description='Comma-separated robot names, e.g. '
                        '"ugv_01,ugv_02". Optional; auto-discover fills '
                        'in when empty.'),
        DeclareLaunchArgument(
            'auto_discover_robots', default_value='true',
            description='When robots= is empty, scan the live topic graph '
                        'for /<ns>/tf_static publishers and launch one '
                        'stack per namespace.'),
        DeclareLaunchArgument(
            'discover_wait_sec', default_value='5.0',
            description='Seconds to scan the topic graph during '
                        'auto-discovery.'),
        DeclareLaunchArgument(
            'stagger_sec', default_value='4.0',
            description='Delay (seconds) between robot bring-ups.'),
        DeclareLaunchArgument('enable_nav2', default_value='true'),
        DeclareLaunchArgument(
            'enable_rviz', default_value='false',
            description='Open a per-robot RViz2 window.'),
        DeclareLaunchArgument(
            'enable_tf_bridge', default_value='true',
            description="Bridge each robot's /<ns>/tf and /<ns>/tf_static "
                        'onto the global /tf and /tf_static.'),
        OpaqueFunction(function=_build),
    ])
