"""ArUco marker detector.

For the swarm stack this node is the **perceptual anchor** that makes the
map merger work in the real world: every robot carries a unique ArUco
marker (physical sticker or a Webots ``Shape`` with a texture) at a known
offset from its ``base_link``. When robot A's camera sees robot B's
marker, this node estimates the 6-DoF pose of the marker in A's camera
frame and broadcasts an :class:`ArucoObservation`. Downstream
:mod:`swarm_aruco.aruco_origin_solver_node` converts a handful of such
observations into an initial ``origin_x/y/yaw`` for the observer robot --
the same field that :mod:`swarm_state` already advertises on
``/swarm/state`` and that :mod:`swarm_map_merger` uses to align peer
scans.

The same node works unchanged in simulation and on real hardware: the
only platform-specific thing is the camera itself (Webots publishes
``/<robot>/camera/rgb/image_raw`` + ``camera_info`` which we consume as-is;
on a real robot you point it at whatever the hardware driver publishes).

Subscribes
----------
    <image_topic>           sensor_msgs/Image (any encoding cv_bridge can
                            turn into bgr8).
    <camera_info_topic>     sensor_msgs/CameraInfo (K, D required).

Publishes
---------
    /swarm/observations                         ArucoObservation, RELIABLE
    /<robot_id>/swarm/peer_distances            PeerDistance, 2 Hz
    /<robot_id>/swarm/aruco/image_annotated     sensor_msgs/Image (optional)

Parameters (all have sensible defaults)
---------------------------------------
    robot_id                 str, this robot's namespace (e.g. ugv_01).
    my_marker_id             int, marker attached to THIS robot. Used to
                             filter self-detections and set the detector's
                             "skip this id" list.
    peer_marker_map          string array "ugv_01:1 ugv_02:2 ...". Maps
                             marker id -> robot_id so observations can be
                             labelled. Missing ids publish with
                             observed_robot_id='' (still useful for
                             distance-only consumers).
    marker_size_m            float, physical edge length of the marker in
                             metres. MUST match the printed/Webots marker
                             for range to be correct.
    aruco_dictionary         str, one of DICT_4X4_50, DICT_5X5_100,
                             DICT_6X6_250, etc. Default DICT_4X4_50 is
                             plenty for up to 50 robots.
    image_topic              str, default '<robot_id>/camera/rgb/image_raw'.
    camera_info_topic        str, default '<robot_id>/camera/rgb/camera_info'.
    publish_annotated        bool, default false. Emits the debug image
                             with detected markers drawn on it.
    publish_tf               bool, default true. Broadcasts the detected
                             marker as a TF frame for RViz.
    peer_distance_rate_hz    float, default 2.0.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import (HistoryPolicy, QoSProfile, ReliabilityPolicy)

from sensor_msgs.msg import CameraInfo, Image
from geometry_msgs.msg import (PoseStamped, TransformStamped)
from std_msgs.msg import Header

from swarm_interfaces.msg import ArucoObservation, PeerDistance
from swarm_common import StatusReporter, new_session_id

try:
    import cv2
    _HAS_ARUCO = hasattr(cv2, 'aruco')
except Exception:  # pragma: no cover - cv2 must exist at runtime
    cv2 = None  # type: ignore
    _HAS_ARUCO = False

try:
    from cv_bridge import CvBridge
    _HAS_CVBRIDGE = True
except Exception:  # pragma: no cover
    CvBridge = None  # type: ignore
    _HAS_CVBRIDGE = False

try:
    from tf2_ros import TransformBroadcaster
    _HAS_TF = True
except Exception:  # pragma: no cover
    TransformBroadcaster = None  # type: ignore
    _HAS_TF = False


# --- math helpers -----------------------------------------------------------

def _rodrigues_to_quat(rvec: np.ndarray) -> Tuple[float, float, float, float]:
    """Convert an OpenCV Rodrigues rotation vector to a (x, y, z, w) quat."""
    rvec = rvec.reshape(3)
    theta = float(np.linalg.norm(rvec))
    if theta < 1e-9:
        return (0.0, 0.0, 0.0, 1.0)
    axis = rvec / theta
    half = 0.5 * theta
    s = math.sin(half)
    return (float(axis[0] * s),
            float(axis[1] * s),
            float(axis[2] * s),
            float(math.cos(half)))


def _rodrigues_to_matrix(rvec: np.ndarray) -> np.ndarray:
    R, _ = cv2.Rodrigues(rvec)
    return R


# --- detector ---------------------------------------------------------------

_DICT_BY_NAME = {
    'DICT_4X4_50':  0,
    'DICT_4X4_100': 1,
    'DICT_4X4_250': 2,
    'DICT_4X4_1000': 3,
    'DICT_5X5_50':  4,
    'DICT_5X5_100': 5,
    'DICT_5X5_250': 6,
    'DICT_5X5_1000': 7,
    'DICT_6X6_50':  8,
    'DICT_6X6_100': 9,
    'DICT_6X6_250': 10,
    'DICT_6X6_1000': 11,
    'DICT_7X7_50':  12,
    'DICT_7X7_100': 13,
    'DICT_7X7_250': 14,
    'DICT_7X7_1000': 15,
}


@dataclass
class _LastObs:
    stamp: float
    distance_m: float
    bearing_rad: float
    relative_yaw_rad: float


class ArucoDetectorNode(Node):

    def __init__(self):
        super().__init__('swarm_aruco_detector')

        self.robot_id = self.declare_parameter(
            'robot_id', 'ugv_01').get_parameter_value().string_value
        self.my_marker_id = int(self.declare_parameter(
            'my_marker_id', -1).get_parameter_value().integer_value)
        self.marker_size = float(self.declare_parameter(
            'marker_size_m', 0.15).get_parameter_value().double_value)
        dict_name = self.declare_parameter(
            'aruco_dictionary', 'DICT_4X4_50').get_parameter_value().string_value

        default_img = f'{self.robot_id}/camera/rgb/image_raw'
        default_info = f'{self.robot_id}/camera/rgb/camera_info'
        self.image_topic = self.declare_parameter(
            'image_topic', default_img).get_parameter_value().string_value
        self.info_topic = self.declare_parameter(
            'camera_info_topic',
            default_info).get_parameter_value().string_value

        self.publish_annotated = self.declare_parameter(
            'publish_annotated', False).get_parameter_value().bool_value
        self.publish_tf = self.declare_parameter(
            'publish_tf', True).get_parameter_value().bool_value
        self.peer_rate_hz = self.declare_parameter(
            'peer_distance_rate_hz',
            2.0).get_parameter_value().double_value

        # peer_marker_map: string array 'ugv_01:1 ugv_02:2 ...' OR
        #                 'ugv_01:1', 'ugv_02:2', ... (both accepted).
        # Convention when unset: marker_id N <-> robot_id ugv_{N:02d}.
        raw_map = self.declare_parameter(
            'peer_marker_map', []).get_parameter_value().string_array_value
        self._id_to_robot: Dict[int, str] = {}
        for entry in raw_map:
            for tok in entry.split():
                if ':' not in tok:
                    continue
                robot, mid = tok.split(':', 1)
                try:
                    self._id_to_robot[int(mid)] = robot.strip()
                except ValueError:
                    continue
        if not self._id_to_robot:
            self.get_logger().info(
                'peer_marker_map empty; using default convention '
                'marker_id N -> ugv_{N:02d}')

        self.session_id = new_session_id()

        if not _HAS_ARUCO or not _HAS_CVBRIDGE:
            self.get_logger().error(
                'OpenCV aruco or cv_bridge is not available. '
                'Install python3-opencv (>=4.7) and ros-humble-cv-bridge.')
            raise RuntimeError('aruco/cv_bridge missing')

        self._bridge = CvBridge()
        dict_id = _DICT_BY_NAME.get(dict_name, _DICT_BY_NAME['DICT_4X4_50'])
        # OpenCV 4.7+ exposes ArucoDetector; older only the free functions.
        # Support both to avoid a hard version pin.
        if hasattr(cv2.aruco, 'ArucoDetector'):
            self._dictionary = cv2.aruco.getPredefinedDictionary(dict_id)
            params = cv2.aruco.DetectorParameters()
            self._detector = cv2.aruco.ArucoDetector(
                self._dictionary, params)
            self._use_detector_object = True
        else:
            self._dictionary = cv2.aruco.Dictionary_get(dict_id)
            self._params = cv2.aruco.DetectorParameters_create()
            self._detector = None
            self._use_detector_object = False

        self._K: Optional[np.ndarray] = None
        self._D: Optional[np.ndarray] = None
        self._camera_frame: Optional[str] = None

        # QoS: RELIABLE on observations because the origin solver needs
        # every consistent pair to converge. Camera image is BEST_EFFORT
        # to avoid back-pressure on the simulator.
        obs_qos = QoSProfile(depth=20,
                             reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST)
        img_qos = QoSProfile(depth=1,
                             reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST)

        self.pub_obs = self.create_publisher(
            ArucoObservation, '/swarm/observations', obs_qos)
        self.pub_peer_dist = self.create_publisher(
            PeerDistance,
            f'/{self.robot_id}/swarm/peer_distances', 10)
        self.pub_annotated = (
            self.create_publisher(
                Image,
                f'/{self.robot_id}/swarm/aruco/image_annotated', 1)
            if self.publish_annotated else None)

        self.create_subscription(
            Image, self.image_topic, self._on_image, img_qos)
        self.create_subscription(
            CameraInfo, self.info_topic, self._on_camera_info, 10)

        self._tf_broadcaster = (
            TransformBroadcaster(self) if self.publish_tf and _HAS_TF
            else None)

        self._last_per_peer: Dict[str, _LastObs] = {}
        peer_period = max(1.0 / max(self.peer_rate_hz, 0.01), 0.05)
        self.create_timer(peer_period, self._tick_publish_peer_distances)

        self.status = StatusReporter(
            self, self.robot_id, self.session_id,
            node_name='swarm_aruco_detector')
        self.status.set('marker_size_m', f'{self.marker_size}')
        self.status.set('my_marker_id', str(self.my_marker_id))
        self.status.set('dictionary', dict_name)
        self.status.ok('starting')
        self.get_logger().info(
            f'swarm_aruco_detector up: robot_id={self.robot_id}, '
            f'my_marker_id={self.my_marker_id}, '
            f'image={self.image_topic}, info={self.info_topic}')

    # ---------- camera info ------------------------------------------------

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if self._K is not None:
            return
        if len(msg.k) != 9:
            return
        self._K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self._D = np.array(msg.d, dtype=np.float64) if msg.d else np.zeros(5)
        self._camera_frame = msg.header.frame_id or f'{self.robot_id}/camera_rgb'
        self.status.ok(f'camera_info latched (frame={self._camera_frame})')

    # ---------- image callback --------------------------------------------

    def _on_image(self, msg: Image) -> None:
        if self._K is None:
            # Camera info not yet received: can't triangulate pose without
            # intrinsics. Keep consuming frames so the detector is ready
            # the instant info arrives.
            return
        try:
            cv_img = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.status.warn(f'cv_bridge decode failed: {exc}')
            return

        gray = cv2.cvtColor(cv_img, cv2.COLOR_BGR2GRAY)
        if self._use_detector_object:
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self._dictionary, parameters=self._params)

        if ids is None or len(ids) == 0:
            if self.pub_annotated is not None:
                self._publish_annotated(cv_img, msg.header)
            return

        half = self.marker_size / 2.0
        obj_pts = np.array([
            [-half,  half, 0.0],
            [ half,  half, 0.0],
            [ half, -half, 0.0],
            [-half, -half, 0.0],
        ], dtype=np.float32)

        now_sec = self.get_clock().now().nanoseconds * 1e-9

        for i, marker_id_arr in enumerate(ids):
            marker_id = int(marker_id_arr[0])
            if marker_id == self.my_marker_id:
                # Don't emit observations of our own marker -- useful when
                # physics lets a robot see its own reflection or a mirror.
                continue

            ok, rvec, tvec = cv2.solvePnP(
                obj_pts, corners[i].reshape(-1, 2),
                self._K, self._D,
                flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            tvec = tvec.reshape(3)
            distance = float(np.linalg.norm(tvec))
            # Camera optical-frame convention: +Z forward, +X right, +Y down.
            # Bearing = atan2(-X, Z) folds it into "angle relative to
            # forward axis, positive left" which is what a robot consumer
            # expects. A robot-horizontal bearing is what the origin solver
            # needs, so we keep it 2D here.
            bearing = math.atan2(-tvec[0], tvec[2])

            R_cm = _rodrigues_to_matrix(rvec)
            # Marker's X axis in camera frame, projected to horizontal
            # plane, gives the relative yaw of the marker (= observed
            # robot) versus the camera (= observer). Atan2 of the X axis
            # projected onto the camera's forward / right plane.
            marker_x_in_cam = R_cm[:, 0]
            rel_yaw = math.atan2(marker_x_in_cam[0], marker_x_in_cam[2])

            peer_robot_id = self._peer_id_for(marker_id)

            obs = ArucoObservation()
            obs.header = Header()
            obs.header.stamp = msg.header.stamp \
                if msg.header.stamp.sec or msg.header.stamp.nanosec \
                else self.get_clock().now().to_msg()
            obs.header.frame_id = self._camera_frame or ''
            obs.observer_robot_id = self.robot_id
            obs.observer_session_id = self.session_id
            obs.observed_robot_id = peer_robot_id
            obs.marker_id = marker_id

            q = _rodrigues_to_quat(rvec)
            pose = PoseStamped()
            pose.header = obs.header
            pose.pose.position.x = float(tvec[0])
            pose.pose.position.y = float(tvec[1])
            pose.pose.position.z = float(tvec[2])
            pose.pose.orientation.x = q[0]
            pose.pose.orientation.y = q[1]
            pose.pose.orientation.z = q[2]
            pose.pose.orientation.w = q[3]
            obs.marker_pose_in_camera = pose

            obs.distance_m = float(distance)
            obs.bearing_rad = float(bearing)
            obs.relative_yaw_rad = float(rel_yaw)

            # Very coarse covariance model: sigma proportional to distance,
            # yaw noise scales with the projected marker size on the image
            # (far markers -> worse yaw). Plenty good for weighted
            # averaging in the origin solver; users can tighten later.
            sigma_xy = max(0.02, 0.02 * distance)
            sigma_yaw = max(math.radians(3.0),
                            math.radians(5.0) * distance / 3.0)
            cov = [0.0] * 36
            cov[0] = sigma_xy * sigma_xy
            cov[7] = sigma_xy * sigma_xy
            cov[14] = (sigma_xy * 2.0) ** 2
            cov[21] = math.radians(10.0) ** 2
            cov[28] = math.radians(10.0) ** 2
            cov[35] = sigma_yaw * sigma_yaw
            obs.covariance = cov

            self.pub_obs.publish(obs)
            if peer_robot_id:
                self._last_per_peer[peer_robot_id] = _LastObs(
                    stamp=now_sec,
                    distance_m=obs.distance_m,
                    bearing_rad=obs.bearing_rad,
                    relative_yaw_rad=obs.relative_yaw_rad,
                )

            if self._tf_broadcaster is not None and self._camera_frame:
                t = TransformStamped()
                t.header = obs.header
                t.child_frame_id = (
                    f'{self.robot_id}/observed/marker_{marker_id}')
                t.transform.translation.x = pose.pose.position.x
                t.transform.translation.y = pose.pose.position.y
                t.transform.translation.z = pose.pose.position.z
                t.transform.rotation = pose.pose.orientation
                self._tf_broadcaster.sendTransform(t)

        self.status.set('last_detection_count', str(len(ids)))
        self.status.ok(f'detected {len(ids)} marker(s)')

        if self.pub_annotated is not None:
            annotated = cv_img.copy()
            cv2.aruco.drawDetectedMarkers(annotated, corners, ids)
            self._publish_annotated(annotated, msg.header)

    # ---------- helpers ----------------------------------------------------

    def _peer_id_for(self, marker_id: int) -> str:
        if marker_id in self._id_to_robot:
            return self._id_to_robot[marker_id]
        if 0 < marker_id < 100:
            return f'ugv_{marker_id:02d}'
        return ''

    def _publish_annotated(self, img: np.ndarray, header: Header) -> None:
        if self.pub_annotated is None:
            return
        try:
            out = self._bridge.cv2_to_imgmsg(img, encoding='bgr8')
            out.header = header
            self.pub_annotated.publish(out)
        except Exception as exc:
            self.status.warn(f'annotated publish failed: {exc}')

    def _tick_publish_peer_distances(self) -> None:
        if not self._last_per_peer:
            return
        now = time.time()
        msg = PeerDistance()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f'{self.robot_id}/base_link'
        msg.observer_robot_id = self.robot_id
        for peer, obs in self._last_per_peer.items():
            msg.peer_robot_ids.append(peer)
            msg.distances_m.append(obs.distance_m)
            msg.bearings_rad.append(obs.bearing_rad)
            msg.relative_yaws_rad.append(obs.relative_yaw_rad)
            msg.ages_sec.append(float(now - obs.stamp))
        self.pub_peer_dist.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetectorNode()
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
