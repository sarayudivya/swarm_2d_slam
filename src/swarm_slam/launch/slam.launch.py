"""Launch slam_toolbox per robot.

Two substitutions happen before the node sees its configuration:

1. ``ROBOT_NAME`` placeholder in ``config/slam_toolbox.yaml`` is replaced
   with the live robot name so one template serves N robots (odom/map/base
   frame names, topic remaps, etc.).
2. ``RewrittenYaml(root_key=robot_name, ...)`` wraps the top-level YAML key
   (``slam_toolbox:``) under ``<robot_name>/`` so parameters line up with
   the fully-qualified node name (``/ugv_01/slam_toolbox``) produced by
   ``namespace=robot_name``. Without this the file is silently ignored and
   slam_toolbox falls back to defaults (``odom``/``map``/``base_link``),
   which do not match the prefixed TF frames Webots publishes.

slam_toolbox uses the *global* ``/tf`` out of the box (no remap here), which
is what the Webots driver publishes onto, so the ``ugv_01/odom ->
ugv_01/base_link`` transform is visible without any extra relaying.
"""

import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory
from nav2_common.launch import RewrittenYaml


def _materialize_params(context, *args, **kwargs):
    robot_name = LaunchConfiguration('robot_name').perform(context)
    pkg_share = get_package_share_directory('swarm_slam')
    template_path = os.path.join(pkg_share, 'config', 'slam_toolbox.yaml')

    with open(template_path, 'r') as fh:
        text = fh.read()
    text = text.replace('ROBOT_NAME', robot_name)

    tmp = tempfile.NamedTemporaryFile(
        mode='w', delete=False, suffix='.yaml',
        prefix=f'slam_{robot_name}_')
    tmp.write(text)
    tmp.flush()
    tmp.close()

    params = RewrittenYaml(
        source_file=tmp.name,
        root_key=robot_name,
        param_rewrites={},
        convert_types=True)

    return [
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            namespace=robot_name,
            output='screen',
            parameters=[params],
            respawn=True,
            respawn_delay=2.0,
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_name',
            default_value='ugv_01',
            description='Robot namespace; must match the Webots spawn name.'),
        OpaqueFunction(function=_materialize_params),
    ])
