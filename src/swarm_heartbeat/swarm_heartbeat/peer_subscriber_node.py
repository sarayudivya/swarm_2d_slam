"""Discovers ``/<peer_id>/.../heartbeat`` topics and tracks alive peers (heartbeat=true)."""

import re
import time
from typing import Any

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from std_msgs.msg import String, UInt32

from swarm_interfaces.msg import Heartbeat, PeerInfo, PeerTable

from swarm_common import StatusReporter, new_session_id

HB_TYPE = 'swarm_interfaces/msg/Heartbeat'


class PeerRecord:
    __slots__ = ('robot_id', 'session_id', 'last_seen', 'status')

    def __init__(self, robot_id, session_id, now):
        self.robot_id = robot_id
        self.session_id = session_id
        self.last_seen = now
        self.status = Heartbeat.ALIVE


class PeerSubscriberNode(Node):

    def __init__(self):
        super().__init__('swarm_heartbeat_peers')

        self.robot_id = self.declare_parameter(
            'robot_id', 'ugv_01').get_parameter_value().string_value
        self.peer_timeout = self.declare_parameter(
            'peer_timeout_sec', 3.0).get_parameter_value().double_value
        self.peers_period = self.declare_parameter(
            'peers_publish_period_sec', 0.5).get_parameter_value().double_value
        self.discovery_period = self.declare_parameter(
            'heartbeat_discovery_period_sec', 1.0).get_parameter_value().double_value
        
        suffix = self.declare_parameter('heartbeat_topic_suffix', 'swarm/heartbeat').get_parameter_value().string_value
        
        self._topic_suffix = suffix.strip().strip('/')
        self.swarm_robot_ids = self.declare_parameter(
            'swarm_robot_ids', ['']).get_parameter_value().string_array_value

        self.session_id = new_session_id()

        self._hb_qos = QoSProfile(depth=20,reliability=ReliabilityPolicy.RELIABLE,history=HistoryPolicy.KEEP_LAST)

        self._topic_re = re.compile(r'^/([^/]+)/' + re.escape(self._topic_suffix) + r'$')

        _allow = [r for r in self.swarm_robot_ids if r]
        self._allowlist = frozenset(_allow) if _allow else None

        self.pub_peers = self.create_publisher(PeerTable, f'/{self.robot_id}/swarm/peers', 10)
        self.pub_peers_alive_count = self.create_publisher(UInt32, f'/{self.robot_id}/swarm/peers_alive_count', 10)
        self.pub_events = self.create_publisher(String, f'/{self.robot_id}/swarm/events', 10)

        self.peers: dict[str, PeerRecord] = {}
        self._peer_subs: dict[str, Any] = {}

        self.create_timer(self.discovery_period, self._tick_discover)
        self._tick_discover()
        self.create_timer(self.peers_period, self._tick_peers)
        self.create_timer(1.0, self._tick_liveness)

        self.status = StatusReporter(self, self.robot_id, self.session_id,node_name='swarm_heartbeat_peers')
        self.status.set('session_id', self.session_id)
        self.status.ok('peer subscriber running')

        mode = (f'allowlist {sorted(self._allowlist)}'if self._allowlist else 'discover all heartbeat topics')
        self.get_logger().info(f'peer subscriber: robot_id={self.robot_id} suffix={self._topic_suffix} ({mode})')

    def _tick_discover(self):
        for topic, types in self.get_topic_names_and_types():
            if HB_TYPE not in types:
                continue
            m = self._topic_re.match(topic)
            if not m:
                continue
            rid = m.group(1)
            if rid == self.robot_id:
                continue
            if self._allowlist is not None and rid not in self._allowlist:
                continue
            if rid in self._peer_subs:
                continue
            self.get_logger().info(f'subscribing to peer heartbeat {topic}')
            self._peer_subs[rid] = self.create_subscription(
                Heartbeat,
                topic,
                lambda msg, pid=rid: self._on_peer_heartbeat(pid, msg),
                self._hb_qos)

    def _is_alive(self, msg: Heartbeat) -> bool:
        return msg.heartbeat and msg.status == Heartbeat.ALIVE

    def _on_peer_heartbeat(self, peer_id: str, msg: Heartbeat):
        now = time.time()
        rid = msg.robot_id if msg.robot_id else peer_id

        rec = self.peers.get(rid)
        if rec is None:
            self.peers[rid] = PeerRecord(rid, msg.session_id or '', now)
            rec = self.peers[rid]
            self._emit_event(f'JOINED {rid}')
            self.get_logger().info(f'peer JOINED: {rid}')

        if msg.session_id and rec.session_id != msg.session_id:
            rec.session_id = msg.session_id

        if self._is_alive(msg):
            if rec.status != Heartbeat.ALIVE:
                self._emit_event(f'ALIVE {rid}')
                self.get_logger().info(f'peer ALIVE: {rid}')
            rec.last_seen = now
            rec.status = Heartbeat.ALIVE
            return

        if rec.status == Heartbeat.ALIVE:
            rec.status = Heartbeat.DEAD
            self._emit_event(f'DEAD {rid}')
            self.get_logger().warn(f'peer DEAD (heartbeat false): {rid}')
        rec.last_seen = now

    def _tick_peers(self):
        table = PeerTable()
        table.header.stamp = self.get_clock().now().to_msg()
        table.owner_robot_id = self.robot_id
        for rec in self.peers.values():
            info = PeerInfo()
            info.robot_id = rec.robot_id
            info.session_id = rec.session_id
            info.status = rec.status
            table.peers.append(info)
        self.pub_peers.publish(table)

        alive = sum(1 for p in self.peers.values()
                    if p.status == Heartbeat.ALIVE)
        self.pub_peers_alive_count.publish(UInt32(data=alive))

        self.status.set('peers_total', str(len(self.peers)))
        self.status.set('peers_alive', str(alive))
        self.status.ok(f'{alive} peer(s) alive (of {len(self.peers)} tracked)')

    def _tick_liveness(self):
        now = time.time()
        for rec in list(self.peers.values()):
            age = now - rec.last_seen
            if rec.status == Heartbeat.ALIVE and age > self.peer_timeout:
                rec.status = Heartbeat.DEAD
                self._emit_event(f'DEAD {rec.robot_id}')
                self.get_logger().warn(
                    f'peer DEAD: {rec.robot_id} (silent {age:.1f}s)')

    def _emit_event(self, text: str) -> None:
        self.pub_events.publish(String(data=text))


def main(args=None):
    rclpy.init(args=args)
    node = PeerSubscriberNode()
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
