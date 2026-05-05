"""Pose sharing + ArUco-based origin bootstrap.

Publishes
---------
    /swarm/state                   RobotState (own pose @ 10 Hz, RELIABLE).
                                   Carries origin_x/y/yaw and origin_known
                                   which :mod:`swarm_map_merger` uses to
                                   align peer keyframes.
    /<robot_id>/swarm/peer_states  geometry_msgs/PoseArray for RViz.

Subscribes
----------
    odom                           Own odometry (namespaced locally).
    /swarm/state                   Every peer's RobotState (and our own
                                   echo, filtered by robot_id).
    /swarm/observations            ArucoObservation: peer-to-peer range+yaw
                                   measurements. When we see an observation
                                   whose ``observed_robot_id`` is us AND
                                   the observer has ``origin_known=true``,
                                   we solve for our own ``origin_{x,y,yaw}``.
                                   The first consistent ``min_fixes`` fixes
                                   promote ``origin_known`` to true and the
                                   map merger picks up our contribution
                                   immediately afterwards -- no launch-time
                                   manifest is required.
"""

import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseArray

from swarm_interfaces.msg import RobotState, ArucoObservation

from swarm_common import StatusReporter, new_session_id


def _yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _se2_compose(a: tuple[float, float, float],
                 b: tuple[float, float, float]) -> tuple[float, float, float]:
    """SE(2) composition: T_a ∘ T_b."""
    ax, ay, ath = a
    bx, by, bth = b
    c, s = math.cos(ath), math.sin(ath)
    return (ax + c * bx - s * by,
            ay + s * bx + c * by,
            _wrap_angle(ath + bth))


def _se2_inverse(a: tuple[float, float, float]) -> tuple[float, float, float]:
    ax, ay, ath = a
    c, s = math.cos(ath), math.sin(ath)
    return (-c * ax - s * ay, s * ax - c * ay, _wrap_angle(-ath))


class StateNode(Node):

    def __init__(self):
        super().__init__('swarm_state')

        self.robot_id = self.declare_parameter(
            'robot_id', 'ugv_01').get_parameter_value().string_value
        self.publish_period = self.declare_parameter(
            'publish_period_sec', 0.1).get_parameter_value().double_value

        # Seed origin from launch. If origin_known=true at startup we treat
        # these as gospel -- the robot has external localisation (GPS, motion
        # capture, known spawn). If false, we stay silent on the common
        # frame until ArUco peer observations arrive and we solve for it.
        self.origin_x = self.declare_parameter(
            'origin_x', 0.0).get_parameter_value().double_value
        self.origin_y = self.declare_parameter(
            'origin_y', 0.0).get_parameter_value().double_value
        self.origin_yaw = self.declare_parameter(
            'origin_yaw', 0.0).get_parameter_value().double_value
        self.origin_known = self.declare_parameter(
            'origin_known', False).get_parameter_value().bool_value
        self._origin_was_seeded = self.origin_known

        # Camera mount: pose of the detector's camera in this robot's
        # base_link frame. Used to back out observations from camera frame
        # to base frame before solving. Defaults to 'camera co-located with
        # base', which is only correct if the detector is wired to a camera
        # that genuinely sits at base_link; override per robot for anything
        # else. Webots' UGV has camera_rgb pitched slightly forward -- set
        # these from the URDF numbers in production.
        self.cam_fwd = self.declare_parameter(
            'camera_forward_offset_m',
            0.0).get_parameter_value().double_value
        self.cam_lat = self.declare_parameter(
            'camera_lateral_offset_m',
            0.0).get_parameter_value().double_value
        self.cam_yaw = self.declare_parameter(
            'camera_yaw_offset_rad',
            0.0).get_parameter_value().double_value

        # Marker mount: pose of this robot's marker in its own base_link
        # frame. Every peer that observes us uses these numbers (sent via
        # /swarm/state) to subtract the mount offset -- so the solver
        # sees base-to-base rather than camera-to-marker geometry.
        self.marker_fwd = self.declare_parameter(
            'marker_forward_offset_m',
            0.0).get_parameter_value().double_value
        self.marker_lat = self.declare_parameter(
            'marker_lateral_offset_m',
            0.0).get_parameter_value().double_value
        self.marker_yaw = self.declare_parameter(
            'marker_yaw_offset_rad',
            0.0).get_parameter_value().double_value

        # Bootstrap logic: accept the ArUco solution only if the observer
        # has origin_known=true, and require N fixes within a small
        # distance/yaw tolerance before promoting our own origin_known.
        self.origin_learn_min_fixes = self.declare_parameter(
            'origin_learn_min_fixes', 3).get_parameter_value().integer_value
        self.origin_learn_xy_tol_m = self.declare_parameter(
            'origin_learn_xy_tol_m',
            0.30).get_parameter_value().double_value
        self.origin_learn_yaw_tol_rad = self.declare_parameter(
            'origin_learn_yaw_tol_rad',
            math.radians(10.0)).get_parameter_value().double_value
        self.origin_ema_alpha = self.declare_parameter(
            'origin_ema_alpha', 0.25).get_parameter_value().double_value

        self.session_id = new_session_id()
        self.last_odom: Odometry | None = None
        self.peer_states: dict[str, RobotState] = {}
        self._last_peer_seen: dict[str, float] = {}
        self._origin_fixes: list[tuple[float, float, float]] = []
        self._last_learn_log = 0.0

        be_qos = QoSProfile(depth=10,
                            reliability=ReliabilityPolicy.BEST_EFFORT,
                            history=HistoryPolicy.KEEP_LAST)
        state_pub_qos = QoSProfile(depth=20,
                                   reliability=ReliabilityPolicy.RELIABLE,
                                   history=HistoryPolicy.KEEP_LAST)
        rel_qos = QoSProfile(depth=20,
                             reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST)

        self.pub_state = self.create_publisher(
            RobotState, '/swarm/state', state_pub_qos)
        self.pub_peer_poses = self.create_publisher(
            PoseArray, f'/{self.robot_id}/swarm/peer_states', 10)

        self.create_subscription(Odometry, 'odom', self._on_odom, be_qos)
        self.create_subscription(
            RobotState, '/swarm/state', self._on_peer_state, be_qos)
        self.create_subscription(
            ArucoObservation, '/swarm/observations',
            self._on_aruco_observation, rel_qos)

        self.create_timer(self.publish_period, self._tick_publish_state)
        self.create_timer(0.5, self._tick_publish_peers)

        self.status = StatusReporter(self, self.robot_id, self.session_id,
                                     node_name='swarm_state')
        self.status.set('origin_known', str(self.origin_known).lower())
        self.status.ok('starting')
        self.get_logger().info(
            f'swarm_state up: robot_id={self.robot_id}, '
            f'origin_known={self.origin_known}, '
            f'origin=({self.origin_x:.2f}, {self.origin_y:.2f}, '
            f'{self.origin_yaw:.2f})')

    # ---------- callbacks -------------------------------------------------
    def _on_odom(self, msg: Odometry):
        self.last_odom = msg

    def _on_peer_state(self, msg: RobotState):
        if msg.robot_id == self.robot_id:
            return
        self.peer_states[msg.robot_id] = msg
        self._last_peer_seen[msg.robot_id] = time.time()

    def _on_aruco_observation(self, obs: ArucoObservation):
        """Derive our own origin from a peer's sighting of our marker.

        We ignore sightings of other robots (those are for *their* solver)
        and sightings from peers whose origin we don't trust yet.
        """
        if obs.observed_robot_id != self.robot_id:
            return
        if obs.observer_robot_id == self.robot_id:
            return  # self-loop via reflection etc.
        if self._origin_was_seeded and self.origin_known:
            # Manually seeded at launch; don't fight the user-provided origin.
            return

        observer = self.peer_states.get(obs.observer_robot_id)
        if observer is None or not observer.origin_known:
            return

        if self.last_odom is None:
            return

        # Observer's pose in world = origin_A ⊕ pose_in_map_A.
        origin_A = (observer.origin_x, observer.origin_y, observer.origin_yaw)
        p_A = (
            observer.pose.pose.position.x,
            observer.pose.pose.position.y,
            _yaw_from_quaternion(observer.pose.pose.orientation),
        )

        # Camera-frame measurement reduced to SE(2): (forward=Z_cam,
        # left=-X_cam) gives us (x, y, yaw) for a horizontally-mounted
        # camera. The detector already folded the 3D pose into these.
        cam_to_marker = (
            obs.distance_m * math.cos(obs.bearing_rad),
            obs.distance_m * math.sin(obs.bearing_rad),
            obs.relative_yaw_rad,
        )

        # Observer base -> observed marker by composing the static mount
        # with the measurement. We use *our own* camera mount config for
        # the observer side as a best-effort default; for heterogeneous
        # fleets you can broadcast the observer's mount via /swarm/state.
        base_A_to_cam_A = (self.cam_fwd, self.cam_lat, self.cam_yaw)
        base_A_to_marker_B = _se2_compose(base_A_to_cam_A, cam_to_marker)

        # Back out our own marker mount to get base_A -> base_B.
        base_B_to_marker_B = (self.marker_fwd, self.marker_lat,
                              self.marker_yaw)
        base_A_to_base_B = _se2_compose(
            base_A_to_marker_B, _se2_inverse(base_B_to_marker_B))

        # Our pose in world = origin_A ⊕ p_A ⊕ (base_A -> base_B).
        world_base_B = _se2_compose(
            _se2_compose(origin_A, p_A), base_A_to_base_B)

        # Our current pose in our own map (from odom).
        p_B = (
            self.last_odom.pose.pose.position.x,
            self.last_odom.pose.pose.position.y,
            _yaw_from_quaternion(self.last_odom.pose.pose.orientation),
        )

        candidate = _se2_compose(world_base_B, _se2_inverse(p_B))
        self._ingest_origin_fix(obs.observer_robot_id, candidate)

    def _ingest_origin_fix(self, observer_id: str,
                           candidate: tuple[float, float, float]) -> None:
        self._origin_fixes.append(candidate)
        if len(self._origin_fixes) > 20:
            self._origin_fixes.pop(0)

        if not self.origin_known:
            # Accept the first fix as the seed, then require subsequent
            # fixes to agree within tolerance before promoting.
            self.origin_x, self.origin_y, self.origin_yaw = candidate
            if self._consistent_fixes() >= self.origin_learn_min_fixes:
                self.origin_known = True
                self.status.set('origin_known', 'true')
                self.status.ok(
                    f'origin learned from ArUco: '
                    f'({self.origin_x:.2f}, {self.origin_y:.2f}, '
                    f'{self.origin_yaw:.2f}) after '
                    f'{self._consistent_fixes()} fixes')
                self.get_logger().info(
                    f'[aruco-bootstrap] origin_known=true via '
                    f'{observer_id}: '
                    f'({self.origin_x:.2f}, {self.origin_y:.2f}, '
                    f'{self.origin_yaw:.2f})')
            return

        # Smooth with exponential moving average to ride out jitter.
        a = max(0.0, min(1.0, self.origin_ema_alpha))
        cx, cy, cth = candidate
        self.origin_x = (1 - a) * self.origin_x + a * cx
        self.origin_y = (1 - a) * self.origin_y + a * cy
        self.origin_yaw = _wrap_angle(
            self.origin_yaw
            + a * _wrap_angle(cth - self.origin_yaw))

        now = time.time()
        if now - self._last_learn_log > 2.0:
            self._last_learn_log = now
            self.get_logger().info(
                f'[aruco-refine] origin <- '
                f'({self.origin_x:.2f}, {self.origin_y:.2f}, '
                f'{self.origin_yaw:.2f}) from {observer_id}')

    def _consistent_fixes(self) -> int:
        """How many of the last fixes agree with the seed within tolerance."""
        if not self._origin_fixes:
            return 0
        seed = (self.origin_x, self.origin_y, self.origin_yaw)
        count = 0
        for fx, fy, fth in self._origin_fixes:
            if (abs(fx - seed[0]) <= self.origin_learn_xy_tol_m
                    and abs(fy - seed[1]) <= self.origin_learn_xy_tol_m
                    and abs(_wrap_angle(fth - seed[2]))
                    <= self.origin_learn_yaw_tol_rad):
                count += 1
        return count

    # ---------- timers -----------------------------------------------------
    def _tick_publish_state(self):
        if self.last_odom is None:
            self.status.warn('no odom yet')
            return
        odom = self.last_odom
        m = RobotState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = f'{self.robot_id}/map'
        m.robot_id = self.robot_id
        m.session_id = self.session_id
        m.map_frame = f'{self.robot_id}/map'
        m.pose.header = m.header
        m.pose.pose = odom.pose.pose
        m.origin_x = self.origin_x
        m.origin_y = self.origin_y
        m.origin_yaw = self.origin_yaw
        m.origin_known = self.origin_known
        m.linear_vel = float(odom.twist.twist.linear.x)
        m.angular_vel = float(odom.twist.twist.angular.z)
        self.pub_state.publish(m)
        self.status.set('peers_known', str(len(self.peer_states)))
        self.status.set('origin_fixes', str(len(self._origin_fixes)))
        self.status.ok('publishing')

    def _tick_publish_peers(self):
        pa = PoseArray()
        pa.header.stamp = self.get_clock().now().to_msg()
        pa.header.frame_id = f'{self.robot_id}/map'
        for st in self.peer_states.values():
            pa.poses.append(st.pose.pose)
        self.pub_peer_poses.publish(pa)


def main(args=None):
    rclpy.init(args=args)
    node = StateNode()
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
