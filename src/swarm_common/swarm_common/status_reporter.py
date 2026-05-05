"""StatusReporter: a tiny mixin every swarm_* node uses to publish NodeStatus.

Goal: each per-robot process emits a self-report on
``/<robot_id>/swarm/process_status`` so an operator can see who is alive even
when the node's primary output is silent (e.g. a keyframe node that hasn't
moved enough to emit a Keyframe yet).
"""

from __future__ import annotations

import os
from typing import Dict, Optional

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from swarm_interfaces.msg import NodeStatus

try:
    import psutil
    _HAVE_PSUTIL = True
    _PROC = psutil.Process(os.getpid())
except Exception:
    _HAVE_PSUTIL = False
    _PROC = None


class StatusReporter:
    """Mixin-style helper. Compose, do not inherit, to keep node MRO simple.

    Usage:
        class MyNode(Node):
            def __init__(self):
                super().__init__('my_node')
                self.status = StatusReporter(self, robot_id, session_id,
                                             node_name='swarm_state')
                # later
                self.status.set('peers', '3')
                self.status.ok('running normally')
    """

    def __init__(self,
                 node: Node,
                 robot_id: str,
                 session_id: str,
                 node_name: str,
                 topic: Optional[str] = None,
                 period: float = 1.0):
        self._node = node
        self._robot_id = robot_id
        self._session_id = session_id
        self._node_name = node_name
        self._level = NodeStatus.LEVEL_OK
        self._message = 'starting'
        self._kv: Dict[str, str] = {}
        self._publish_count = 0

        topic = topic or f'/{robot_id}/swarm/process_status'
        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST)
        self._pub = node.create_publisher(NodeStatus, topic, qos)
        self._timer = node.create_timer(period, self._tick)

    # ------- public API --------------------------------------------------
    def ok(self, message: str = 'ok') -> None:
        self._level = NodeStatus.LEVEL_OK
        self._message = message

    def warn(self, message: str) -> None:
        self._level = NodeStatus.LEVEL_WARN
        self._message = message
        self._node.get_logger().warn(f'[{self._node_name}] {message}')

    def error(self, message: str) -> None:
        self._level = NodeStatus.LEVEL_ERROR
        self._message = message
        self._node.get_logger().error(f'[{self._node_name}] {message}')

    def stale(self, message: str) -> None:
        self._level = NodeStatus.LEVEL_STALE
        self._message = message

    def set(self, key: str, value) -> None:
        self._kv[str(key)] = str(value)

    # ------- internals ---------------------------------------------------
    def _tick(self) -> None:
        msg = NodeStatus()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.robot_id = self._robot_id
        msg.node_name = self._node_name
        msg.session_id = self._session_id
        msg.level = self._level
        msg.message = self._message

        if _HAVE_PSUTIL and _PROC is not None:
            try:
                msg.cpu_percent = float(_PROC.cpu_percent(interval=None))
                msg.mem_mb = float(_PROC.memory_info().rss) / (1024.0 * 1024.0)
            except Exception:
                msg.cpu_percent = -1.0
                msg.mem_mb = -1.0
        else:
            msg.cpu_percent = -1.0
            msg.mem_mb = -1.0

        msg.publish_count = self._publish_count
        self._publish_count += 1

        msg.keys = list(self._kv.keys())
        msg.values = [self._kv[k] for k in msg.keys]

        self._pub.publish(msg)
