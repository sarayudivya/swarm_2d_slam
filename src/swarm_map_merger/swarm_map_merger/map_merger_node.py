"""Decentralized occupancy-grid merger.

Subscribes:
    /swarm/keyframe                  (Keyframe from any peer including self)
    /swarm/state                     (RobotState: peer pose + advertised
                                      map-origin-in-world for SE(2) alignment;
                                      the ONLY source of peer alignment)
    /<robot_id>/swarm/peers          (PeerTable for ALIVE/DEAD bookkeeping)
    /<robot_id>/swarm/events         (one-shot strings: RESURRECTED ...)

Publishes:
    /<robot_id>/global_map           (OccupancyGrid in <robot_id>/map frame,
                                      consumed by Nav2)

Algorithm:
    Maintain a 2D log-odds grid of size ``size_m`` metres per side at
    ``resolution`` m/cell, centred on the local map origin. For each
    incoming keyframe:
        - Apply the per-peer SE(2) transform that maps the peer's map frame
          into this robot's map frame using advertised ``origin_{x,y,yaw}`` on
          ``/swarm/state`` where ``origin_known=true``. Map point ``p`` in a
          robot's map goes to world as ``R(origin_yaw) @ p + origin``, then
          into the receiver map as ``R(my_origin_yaw)^T @ (... - my_origin)``.
          Body yaw is composed as ``yaw_in_my_map = yaw_peer + peer_yaw
          - my_origin_yaw``. No static manifest: peers are discovered on the
          network. If ``world_anchor_robot_id`` is set and local
          ``origin_known`` is false, the merger waits for that robot's state
          before adopting a world anchor (copying its origin into ``my_*``).
        - Bresenham-trace each LaserScan ray in the receiver map frame.
    Emit the grid every ``publish_period_sec`` seconds.

The merger is purely additive: dead peers do NOT cause cells to be erased;
their previous observations remain valid. Optional: clearing the grid when a
peer's advertised origin jumps beyond thresholds (parameters below).

``origin_{x,y,yaw}`` and ``origin_known`` parameters here must match
``swarm_state`` for this ``robot_id`` (launch passes the same dict).
"""

import math
import threading
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)

from std_msgs.msg import String
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan

from swarm_interfaces.msg import Keyframe, PeerTable, RobotState

from swarm_common import StatusReporter, new_session_id


def _yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _bresenham(x0: int, y0: int, x1: int, y1: int):
    dx = abs(x1 - x0)
    dy = -abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx + dy
    while True:
        yield x0, y0
        if x0 == x1 and y0 == y1:
            return
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x0 += sx
        if e2 <= dx:
            err += dx
            y0 += sy


_ORIGIN_XY_EPS = 1e-3
_ORIGIN_YAW_EPS = 1e-4


class MapMergerNode(Node):

    def __init__(self):
        super().__init__('swarm_map_merger')

        self.robot_id = self.declare_parameter(
            'robot_id', 'ugv_01').get_parameter_value().string_value
        self.resolution = self.declare_parameter(
            'resolution', 0.05).get_parameter_value().double_value
        self.size_m = self.declare_parameter(
            'size_m', 60.0).get_parameter_value().double_value
        self.publish_period = self.declare_parameter(
            'publish_period_sec', 2.0).get_parameter_value().double_value
        self.my_origin_x = self.declare_parameter(
            'origin_x', 0.0).get_parameter_value().double_value
        self.my_origin_y = self.declare_parameter(
            'origin_y', 0.0).get_parameter_value().double_value
        self.my_origin_yaw = self.declare_parameter(
            'origin_yaw', 0.0).get_parameter_value().double_value
        self.my_origin_known = self.declare_parameter(
            'origin_known', False).get_parameter_value().bool_value
        self.world_anchor_robot_id = self.declare_parameter(
            'world_anchor_robot_id', '').get_parameter_value().string_value
        self.hit_log_odds = self.declare_parameter(
            'hit_log_odds', 0.85).get_parameter_value().double_value
        self.miss_log_odds = self.declare_parameter(
            'miss_log_odds', 0.4).get_parameter_value().double_value
        self.clamp = self.declare_parameter(
            'log_odds_clamp', 5.0).get_parameter_value().double_value
        self.max_keyframe_age_sec = self.declare_parameter(
            'max_keyframe_age_sec', 0.0).get_parameter_value().double_value
        self.clear_grid_on_peer_origin_jump_xy_m = self.declare_parameter(
            'clear_grid_on_peer_origin_jump_xy_m', 0.0
        ).get_parameter_value().double_value
        self.clear_grid_on_peer_origin_jump_yaw_rad = self.declare_parameter(
            'clear_grid_on_peer_origin_jump_yaw_rad', 0.0
        ).get_parameter_value().double_value

        self.session_id = new_session_id()
        self._lock = threading.Lock()

        self.n = int(self.size_m / self.resolution)
        self.log_odds = np.zeros((self.n, self.n), dtype=np.float32)
        self.origin_x = -self.size_m / 2.0
        self.origin_y = -self.size_m / 2.0

        # peer_id -> latest (origin_x, origin_y, origin_yaw) from /swarm/state
        self.peer_origins: dict[str, tuple[float, float, float]] = {}
        self.last_kf_id_per_session: dict[tuple[str, str], int] = {}
        self.integrated_count = 0

        kf_qos = QoSProfile(depth=20,
                            reliability=ReliabilityPolicy.RELIABLE,
                            history=HistoryPolicy.KEEP_LAST)
        state_qos = QoSProfile(depth=20,
                               reliability=ReliabilityPolicy.RELIABLE,
                               history=HistoryPolicy.KEEP_LAST)

        self.create_subscription(
            Keyframe, '/swarm/keyframe', self._on_keyframe, kf_qos)
        self.create_subscription(
            RobotState, '/swarm/state', self._on_peer_state, state_qos)
        self.create_subscription(
            PeerTable, f'/{self.robot_id}/swarm/peers',
            self._on_peers, 10)
        self.create_subscription(
            String, f'/{self.robot_id}/swarm/events',
            self._on_event, 10)

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub_map = self.create_publisher(
            OccupancyGrid, f'/{self.robot_id}/global_map', map_qos)

        self._publish_grid(initial=True)

        self.create_timer(self.publish_period, self._tick_publish)

        self.status = StatusReporter(self, self.robot_id, self.session_id,
                                     node_name='swarm_map_merger')
        self.status.set('grid_cells', f'{self.n}x{self.n}')
        self.status.set('resolution_m', f'{self.resolution}')
        self.status.set('peers_aligned', '0')
        self.status.set('my_origin_known', str(self.my_origin_known).lower())
        self.status.ok('starting')
        self.get_logger().info(
            f'swarm_map_merger up: robot_id={self.robot_id} '
            f'grid={self.n}x{self.n}@{self.resolution}m '
            f'my_origin=({self.my_origin_x:.2f},{self.my_origin_y:.2f}) '
            f'known={self.my_origin_known} '
            '(SE(2) from /swarm/state; origin_* must match swarm_state)')

    def _peer_origin_changed(
            self,
            prev: tuple[float, float, float] | None,
            ox: float, oy: float, oyaw: float) -> bool:
        if prev is None:
            return True
        if (abs(prev[0] - ox) > _ORIGIN_XY_EPS
                or abs(prev[1] - oy) > _ORIGIN_XY_EPS):
            return True
        if abs(_wrap_angle(prev[2] - oyaw)) > _ORIGIN_YAW_EPS:
            return True
        return False

    def _peer_origin_jump_exceeds_clear(
            self,
            prev: tuple[float, float, float],
            ox: float, oy: float, oyaw: float) -> bool:
        xy_thr = self.clear_grid_on_peer_origin_jump_xy_m
        yaw_thr = self.clear_grid_on_peer_origin_jump_yaw_rad
        if xy_thr <= 0.0 and yaw_thr <= 0.0:
            return False
        if xy_thr > 0.0:
            if math.hypot(ox - prev[0], oy - prev[1]) > xy_thr:
                return True
        if yaw_thr > 0.0:
            if abs(_wrap_angle(oyaw - prev[2])) > yaw_thr:
                return True
        return False

    def _clear_merged_grid(self) -> None:
        self.log_odds.fill(0.0)
        self.integrated_count = 0
        self.last_kf_id_per_session.clear()
        self.get_logger().warn('cleared merged grid (peer origin jump policy)')

    def _peer_map_to_my_map(self, px_pe: float, py_pe: float, yaw_pe: float,
                            ox_pe: float, oy_pe: float, oyaw_pe: float,
                            ) -> tuple[float, float, float]:
        """Map pose in peer frame -> pose in this robot's map frame (SE(2))."""
        cp, sp = math.cos(oyaw_pe), math.sin(oyaw_pe)
        wx = cp * px_pe - sp * py_pe + ox_pe
        wy = sp * px_pe + cp * py_pe + oy_pe
        cm, sm = math.cos(self.my_origin_yaw), math.sin(self.my_origin_yaw)
        dx = wx - self.my_origin_x
        dy = wy - self.my_origin_y
        px_my = cm * dx + sm * dy
        py_my = -sm * dx + cm * dy
        yaw_my = _wrap_angle(yaw_pe + oyaw_pe - self.my_origin_yaw)
        return px_my, py_my, yaw_my

    def _on_peer_state(self, msg: RobotState):
        """Cache peer advertised origins; optional world anchor adoption."""
        if msg.robot_id == self.robot_id or not msg.origin_known:
            return

        if not self.my_origin_known:
            anchor = self.world_anchor_robot_id.strip()
            if not anchor or msg.robot_id == anchor:
                self.my_origin_x = msg.origin_x
                self.my_origin_y = msg.origin_y
                self.my_origin_yaw = msg.origin_yaw
                self.my_origin_known = True
                self.get_logger().info(
                    f'adopting {msg.robot_id} as world-frame anchor '
                    f'({msg.origin_x:.2f}, {msg.origin_y:.2f}, '
                    f'yaw={msg.origin_yaw:.2f})')

        prev = self.peer_origins.get(msg.robot_id)
        ox, oy, oyaw = msg.origin_x, msg.origin_y, msg.origin_yaw

        if prev is not None and self._peer_origin_jump_exceeds_clear(
                prev, ox, oy, oyaw):
            with self._lock:
                self._clear_merged_grid()

        if self._peer_origin_changed(prev, ox, oy, oyaw):
            self.peer_origins[msg.robot_id] = (ox, oy, oyaw)
            self.get_logger().info(
                f'peer {msg.robot_id} origin '
                f'(x={ox:.2f}, y={oy:.2f}, yaw={oyaw:.2f})')
            self.status.set('peers_aligned', str(len(self.peer_origins)))

    def _on_peers(self, msg: PeerTable):
        pass

    def _on_event(self, msg: String):
        text = msg.data
        if text.startswith('RESURRECTED'):
            self.get_logger().info(
                f'map_merger noted event: {text} '
                '(historical cells retained, new session integrates fresh)')

    def _on_keyframe(self, kf: Keyframe):
        if self.max_keyframe_age_sec > 0.0:
            now = self.get_clock().now().nanoseconds * 1e-9
            scan_t = (kf.scan.header.stamp.sec
                      + kf.scan.header.stamp.nanosec * 1e-9)
            if scan_t > 0.0 and (now - scan_t) > self.max_keyframe_age_sec:
                self.status.warn(
                    f'dropping stale kf {kf.robot_id}#{kf.keyframe_id} '
                    f'(age={now - scan_t:.2f}s)')
                return

        if kf.robot_id == self.robot_id:
            px = kf.pose.pose.position.x
            py = kf.pose.pose.position.y
            yaw = _yaw_from_quaternion(kf.pose.pose.orientation)
        else:
            if kf.robot_id not in self.peer_origins:
                self.status.warn(
                    f'kf from {kf.robot_id} but peer not aligned yet; '
                    'waiting for /swarm/state with origin_known=true')
                return
            ox_pe, oy_pe, oyaw_pe = self.peer_origins[kf.robot_id]
            px_pe = kf.pose.pose.position.x
            py_pe = kf.pose.pose.position.y
            yaw_pe = _yaw_from_quaternion(kf.pose.pose.orientation)
            px, py, yaw = self._peer_map_to_my_map(
                px_pe, py_pe, yaw_pe, ox_pe, oy_pe, oyaw_pe)

        with self._lock:
            self._integrate_at_pose(kf, px, py, yaw)
            key = (kf.robot_id, kf.session_id)
            self.last_kf_id_per_session[key] = kf.keyframe_id
            self.integrated_count += 1

        self.status.set('integrated_keyframes',
                        str(self.integrated_count))
        self.status.set('sessions_seen',
                        str(len(self.last_kf_id_per_session)))
        self.status.ok(
            f'integrated kf {kf.robot_id}#{kf.keyframe_id} '
            f'(session {kf.session_id})')

    def _world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        cx = int((x - self.origin_x) / self.resolution)
        cy = int((y - self.origin_y) / self.resolution)
        return cx, cy

    def _integrate_at_pose(
            self, kf: Keyframe, px: float, py: float, yaw: float) -> None:
        scan: LaserScan = kf.scan
        if not scan.ranges:
            return

        rx, ry = self._world_to_cell(px, py)
        if not (0 <= rx < self.n and 0 <= ry < self.n):
            return

        angle = scan.angle_min
        rmin, rmax = scan.range_min, scan.range_max
        for r in scan.ranges:
            ca = math.cos(yaw + angle)
            sa = math.sin(yaw + angle)
            angle += scan.angle_increment

            if not math.isfinite(r):
                continue
            if r <= rmin:
                continue
            r_eff = min(r, rmax)
            hit_x = px + r_eff * ca
            hit_y = py + r_eff * sa
            hx, hy = self._world_to_cell(hit_x, hit_y)
            if not (0 <= hx < self.n and 0 <= hy < self.n):
                continue

            for cx, cy in _bresenham(rx, ry, hx, hy):
                if 0 <= cx < self.n and 0 <= cy < self.n:
                    self.log_odds[cy, cx] -= self.miss_log_odds
            if r < rmax:
                self.log_odds[hy, hx] += (self.hit_log_odds
                                          + self.miss_log_odds)

        np.clip(self.log_odds, -self.clamp, self.clamp, out=self.log_odds)

    def _tick_publish(self) -> None:
        if self.integrated_count == 0:
            self.status.warn('no keyframes integrated yet; '
                             're-publishing empty grid')
            self._publish_grid(initial=True)
            return
        self._publish_grid(initial=False)

    def _publish_grid(self, initial: bool) -> None:
        if initial:
            occ = np.full((self.n, self.n), -1, dtype=np.int8)
        else:
            with self._lock:
                prob = 1.0 - 1.0 / (1.0 + np.exp(self.log_odds))
            occ = np.full(prob.shape, -1, dtype=np.int8)
            occ[prob > 0.65] = 100
            occ[prob < 0.35] = 0

        m = OccupancyGrid()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = f'{self.robot_id}/map'
        m.info.resolution = self.resolution
        m.info.width = self.n
        m.info.height = self.n
        m.info.origin.position.x = self.origin_x
        m.info.origin.position.y = self.origin_y
        m.info.origin.orientation.w = 1.0
        m.data = occ.flatten().tolist()
        self.pub_map.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = MapMergerNode()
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
