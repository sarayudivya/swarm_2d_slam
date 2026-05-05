"""Keyframe builder.

Emits a Keyframe on /swarm/keyframe whenever the robot moves more than
``keyframe_distance`` metres or rotates more than ``keyframe_angle`` radians
since the previous keyframe.

Subscribes:
    scan   (LaserScan, namespaced)
    odom   (Odometry,  namespaced)

Publishes:
    /swarm/keyframe
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry

from swarm_interfaces.msg import Keyframe

from swarm_common import StatusReporter, new_session_id


def _yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class KeyframeNode(Node):

    def __init__(self):
        super().__init__('swarm_keyframe')

        self.robot_id = self.declare_parameter(
            'robot_id', 'ugv_01').get_parameter_value().string_value
        self.kf_distance = self.declare_parameter(
            'keyframe_distance', 0.5).get_parameter_value().double_value
        self.kf_angle = self.declare_parameter(
            'keyframe_angle', 0.3).get_parameter_value().double_value
        self.scan_stride = self.declare_parameter(
            'scan_stride', 1).get_parameter_value().integer_value

        self.session_id = new_session_id()
        self.last_scan: LaserScan | None = None
        self.last_pose: tuple[float, float, float] | None = None
        self.last_kf_pose: tuple[float, float, float] | None = None
        self.kf_count = 0

        be_qos = QoSProfile(depth=10,
                            reliability=ReliabilityPolicy.BEST_EFFORT,
                            history=HistoryPolicy.KEEP_LAST)
        kf_qos = QoSProfile(depth=20,
                            reliability=ReliabilityPolicy.RELIABLE,
                            history=HistoryPolicy.KEEP_LAST)

        self.pub_kf = self.create_publisher(
            Keyframe, '/swarm/keyframe', kf_qos)

        self.create_subscription(LaserScan, 'scan', self._on_scan, be_qos)
        self.create_subscription(Odometry, 'odom', self._on_odom, be_qos)

        self.status = StatusReporter(self, self.robot_id, self.session_id,
                                     node_name='swarm_keyframe')
        self.status.set('keyframe_distance_m', f'{self.kf_distance}')
        self.status.set('keyframe_angle_rad', f'{self.kf_angle}')
        self.status.set('scan_stride', str(self.scan_stride))
        self.status.ok('starting')
        self.get_logger().info(
            f'swarm_keyframe up: robot_id={self.robot_id} '
            f'd_thresh={self.kf_distance} a_thresh={self.kf_angle}')

    def _on_scan(self, msg: LaserScan):
        self.last_scan = msg

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose
        yaw = _yaw_from_quaternion(p.orientation)
        self.last_pose = (p.position.x, p.position.y, yaw)
        self._maybe_emit_keyframe(msg)

    def _maybe_emit_keyframe(self, odom: Odometry):
        if self.last_scan is None or self.last_pose is None:
            return
        x, y, yaw = self.last_pose
        if self.last_kf_pose is None:
            should_emit = True
        else:
            dx = x - self.last_kf_pose[0]
            dy = y - self.last_kf_pose[1]
            dth_raw = yaw - self.last_kf_pose[2]
            dth = abs(math.atan2(math.sin(dth_raw), math.cos(dth_raw)))
            should_emit = (math.hypot(dx, dy) > self.kf_distance
                           or dth > self.kf_angle)
        if not should_emit:
            return

        kf = Keyframe()
        kf.header.stamp = self.get_clock().now().to_msg()
        kf.header.frame_id = f'{self.robot_id}/map'
        kf.robot_id = self.robot_id
        kf.session_id = self.session_id
        kf.keyframe_id = self.kf_count

        kf.pose.header = kf.header
        kf.pose.pose = odom.pose.pose

        kf.scan = self._maybe_downsample(self.last_scan)
        kf.covariance = [0.01, 0.0, 0.0,
                         0.0, 0.01, 0.0,
                         0.0, 0.0, 0.01]

        self.pub_kf.publish(kf)
        self.last_kf_pose = (x, y, yaw)
        self.kf_count += 1

        self.status.set('keyframe_count', str(self.kf_count))
        self.status.ok(f'emitted keyframe #{self.kf_count}')

    def _maybe_downsample(self, scan: LaserScan) -> LaserScan:
        if self.scan_stride <= 1:
            return scan
        out = LaserScan()
        out.header = scan.header
        out.angle_min = scan.angle_min
        out.angle_max = scan.angle_max
        out.angle_increment = scan.angle_increment * self.scan_stride
        out.time_increment = scan.time_increment
        out.scan_time = scan.scan_time
        out.range_min = scan.range_min
        out.range_max = scan.range_max
        out.ranges = list(scan.ranges[::self.scan_stride])
        if scan.intensities:
            out.intensities = list(scan.intensities[::self.scan_stride])
        return out


def main(args=None):
    rclpy.init(args=args)
    node = KeyframeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
