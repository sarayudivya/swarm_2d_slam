"""Convenience launch: Webots world + robots (from webots_platform) +
swarm SLAM/Nav2 stacks (fully auto-discovered, no robots.yaml in the
swarm layer).

robots.yaml is only read *inside* webots_platform to drive the Webots
spawn sequence. The swarm side never touches it -- it scans the live
topic graph once Webots has populated it.

Sequence:
    t=0                  : webots_platform/simulation.launch.py
                           (internally: world + one robot per yaml entry,
                           staggered by webots_platform's own timing)
    t=swarm_delay_sec    : swarm_bringup/swarm_all.launch.py in
                           auto-discovery mode (``robots`` empty,
                           ``auto_discover_robots=true``)

Args:
    robots_config   (str): passed through to webots_platform as the yaml
        path for sim spawning. Default: the one inside webots_platform.
    swarm_delay_sec (float): delay before swarm stack scans topics and
        launches. Must exceed the last Webots robot spawn time.
    discover_wait_sec (float): how long swarm_all scans the topic graph.
    stagger_sec     (float): delay between swarm_robot stack launches.
    enable_nav2, enable_rviz, enable_tf_bridge (bool): forwarded to
        swarm_all.
"""

import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from ament_index_python.packages import get_package_share_directory


def _build(context, *args, **kwargs):
    robots_config = LaunchConfiguration('robots_config').perform(context)
    swarm_delay = float(
        LaunchConfiguration('swarm_delay_sec').perform(context))
    discover_wait = LaunchConfiguration('discover_wait_sec').perform(context)
    stagger = LaunchConfiguration('stagger_sec').perform(context)
    enable_nav2 = LaunchConfiguration('enable_nav2').perform(context)
    enable_rviz = LaunchConfiguration('enable_rviz').perform(context)
    enable_tf_bridge = LaunchConfiguration('enable_tf_bridge').perform(context)

    webots_share = get_package_share_directory('webots_platform')
    webots_sim = os.path.join(webots_share, 'launch', 'simulation.launch.py')
    default_yaml = os.path.join(webots_share, 'config', 'robots.yaml')

    # A parent-level DeclareLaunchArgument with default_value='' is inherited
    # by included launch files, overriding their own defaults. So when this
    # is empty we explicitly resolve to webots_platform's bundled yaml.
    if not robots_config:
        robots_config = default_yaml
    if not os.path.isfile(robots_config):
        raise FileNotFoundError(
            f'[swarm_world_and_robots] robots_config not found: '
            f'{robots_config!r}. Either pass robots_config:=/abs/path.yaml '
            f'or install webots_platform so {default_yaml} exists.')

    swarm_all = os.path.join(
        get_package_share_directory('swarm_bringup'),
        'launch', 'swarm_all.launch.py')

    actions = [
        LogInfo(msg=f'[swarm_world_and_robots] Webots spawn config: '
                    f'{robots_config}'),
        LogInfo(msg='[swarm_world_and_robots] starting Webots (world + '
                    'robots from webots_platform) then auto-discovering '
                    'the swarm after {:.0f}s'.format(swarm_delay)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(webots_sim),
            launch_arguments={'robots_config': robots_config}.items()),
    ]

    actions.append(TimerAction(
        period=swarm_delay,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(swarm_all),
            launch_arguments={
                # No ``robots`` -> pure topic-graph discovery.
                'auto_discover_robots': 'true',
                'discover_wait_sec': discover_wait,
                'stagger_sec': stagger,
                'enable_nav2': enable_nav2,
                'enable_rviz': enable_rviz,
                'enable_tf_bridge': enable_tf_bridge,
            }.items(),
        )],
    ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        # IMPORTANT: we intentionally do NOT set a default='' here because
        # that would be inherited by simulation.launch.py and override its
        # own default resolution, causing open('') inside _load_robots.
        # _build() resolves the default to webots_platform/config/robots.yaml.
        DeclareLaunchArgument(
            'robots_config',
            default_value=os.path.join(
                get_package_share_directory('webots_platform'),
                'config', 'robots.yaml'),
            description='Path to robots.yaml forwarded to webots_platform '
                        '(ONLY used by the Webots spawn layer).'),
        DeclareLaunchArgument(
            'swarm_delay_sec', default_value='25.0',
            description='Delay before scanning topic graph and launching '
                        'swarm stacks. Must exceed Webots spawn time for '
                        'all robots.'),
        DeclareLaunchArgument(
            'discover_wait_sec', default_value='5.0',
            description='Seconds swarm_all spends scanning the topic graph '
                        'for /<ns>/tf_static publishers.'),
        DeclareLaunchArgument(
            'stagger_sec', default_value='4.0',
            description='Delay between swarm_robot stack launches.'),
        DeclareLaunchArgument('enable_nav2', default_value='true'),
        DeclareLaunchArgument(
            'enable_rviz', default_value='false',
            description='Open one RViz2 window per robot.'),
        DeclareLaunchArgument(
            'enable_tf_bridge', default_value='true',
            description="Bridge each robot's namespaced TF to global /tf "
                        'and /tf_static.'),
        OpaqueFunction(function=_build),
    ])
