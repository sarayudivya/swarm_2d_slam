"""Bridge each robot's namespaced TF topics onto the global TF topics.

Why this exists
---------------
The Webots-side setup namespaces ``robot_state_publisher`` under each robot
(``/ugv_01/tf_static``, ``/ugv_02/tf_static`` ...) but configures it with
``frame_prefix: '<robot_name>/'`` so the *frame_ids* are already prefixed
(e.g. ``ugv_01/base_link -> ugv_01/lidar_2d``). On some machines a secondary
prefix broadcaster then re-prefixes when republishing to global
``/tf_static`` (``ugv_01/ugv_01/lidar_2d`` -- broken). On other machines the
namespaced TF is simply never forwarded to global ``/tf_static`` at all.

This node sidesteps both failure modes without touching ``webots_platform``
by subscribing to every robot's namespaced TF topics and republishing each
``TransformStamped`` to global ``/tf`` / ``/tf_static`` **verbatim**,
deduplicated by (parent_frame, child_frame) on the static stream.

Discovery
---------
Fully decentralised: no shared robots.yaml is read. Robots are picked up
two ways and you can combine them:

1. ``robots`` parameter (list of strings), e.g. ``[ugv_01, ugv_02]`` --
   bridge these immediately without waiting for discovery.
2. ``auto_discover: true`` (default) scans the live topic graph for any
   ``/<ns>/tf`` or ``/<ns>/tf_static`` topic at ``discovery_period_sec``
   intervals. Robots that appear late (spawned after the bridge started,
   resurrected with a new session_id, or never pre-declared) are picked
   up without restarting the bridge.

Assumptions about the frame naming convention
---------------------------------------------
* ``robot_state_publisher`` is configured with ``frame_prefix: '<name>/'``
  so the static TF it publishes already has the ``ugv_XX/`` prefix on both
  ``frame_id`` and ``child_frame_id``.
* ``UGV_Driver.cpp`` publishes dynamic TF (``ugv_XX/odom ->
  ugv_XX/base_link``) directly to the *global* ``/tf`` -- that is already
  correct and the bridge simply republishes an identical copy (tf2 dedupes).

If your URDF is not using ``frame_prefix``, the frames coming from the
namespaced topic will be bare (``base_link``); in that case the bridge
would publish bare frames globally, which collides between robots. The
node warns once per namespace on startup if it observes this.
"""
from __future__ import annotations

import re
from typing import Dict, Set

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from tf2_msgs.msg import TFMessage


# Matches "/ugv_01/tf", "/a/b/tf_static" etc. Namespace = everything between
# the leading "/" and "/tf"[/tf_static], collapsed to its immediate parent so
# we bridge per-robot rather than once for the global topic.
_TF_TOPIC_RE = re.compile(r'^/(?P<ns>[A-Za-z_][\w/]*)/tf(?:_static)?$')


class TFBridge(Node):
    def __init__(self) -> None:
        super().__init__('swarm_tf_bridge')

        self.declare_parameter('robots', [''])
        self.declare_parameter('auto_discover', True)
        self.declare_parameter('discovery_period_sec', 2.0)
        self.declare_parameter('warn_bare_frames', True)

        seed = [r for r in self.get_parameter('robots').get_parameter_value().string_array_value if r]
        self._auto_discover = self.get_parameter('auto_discover').get_parameter_value().bool_value
        discovery_period = self.get_parameter('discovery_period_sec').get_parameter_value().double_value
        self._warn_bare = self.get_parameter('warn_bare_frames').get_parameter_value().bool_value

        # QoS profiles must match the publishers we bridge from.
        self._dyn_qos = QoSProfile(
            depth=100,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self._static_qos = QoSProfile(
            depth=100,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._tf_pub = self.create_publisher(TFMessage, '/tf', self._dyn_qos)
        self._tf_static_pub = self.create_publisher(TFMessage, '/tf_static', self._static_qos)

        # Per-namespace subscription state, so late-spawned robots can be
        # added without restarting the bridge.
        self._dyn_subs: Dict[str, object] = {}
        self._static_subs: Dict[str, object] = {}
        self._static_seen: Set[tuple] = set()
        self._warned_bare_per_ns: Set[str] = set()

        # Seed from the explicit ``robots`` param (fast path).
        for ns in seed:
            self._ensure_bridged(ns, origin='seed')

        if self._auto_discover:
            self.create_timer(discovery_period, self._rediscover)
            self.get_logger().info(
                f'auto-discovery on: scanning topic graph every '
                f'{discovery_period:.1f} s for /<ns>/tf[_static]')
        elif not seed:
            self.get_logger().error(
                'swarm_tf_bridge has no robots and auto_discover=false; '
                'pass robots:=[ugv_01,ugv_02] or enable auto_discover.')
            raise SystemExit(2)

        self.get_logger().info(
            f'swarm_tf_bridge up '
            f'(seeded {len(seed)} robot(s): {", ".join(seed) or "<none>"})')

    # ---------- discovery ------------------------------------------------
    def _rediscover(self) -> None:
        """Scan the topic graph and add namespaces we haven't bridged yet."""
        # get_topic_names_and_types() returns a list of (topic, [types]).
        live_ns: Set[str] = set()
        for topic, types in self.get_topic_names_and_types():
            if 'tf2_msgs/msg/TFMessage' not in types:
                continue
            m = _TF_TOPIC_RE.match(topic)
            if not m:
                continue
            ns = m.group('ns')
            if not ns or ns in ('tf', 'tf_static'):
                continue
            live_ns.add(ns)

        for ns in sorted(live_ns):
            if ns not in self._dyn_subs and ns not in self._static_subs:
                self._ensure_bridged(ns, origin='discovery')

    def _ensure_bridged(self, ns: str, origin: str) -> None:
        """Subscribe to /<ns>/tf and /<ns>/tf_static if not already bridged."""
        if ns in self._dyn_subs and ns in self._static_subs:
            return

        dyn_topic = f'/{ns}/tf'
        static_topic = f'/{ns}/tf_static'

        if ns not in self._dyn_subs:
            self._dyn_subs[ns] = self.create_subscription(
                TFMessage, dyn_topic,
                lambda msg, ns=ns: self._on_dynamic(msg, ns),
                self._dyn_qos)
        if ns not in self._static_subs:
            self._static_subs[ns] = self.create_subscription(
                TFMessage, static_topic,
                lambda msg, ns=ns: self._on_static(msg, ns),
                self._static_qos)

        self.get_logger().info(
            f'[{origin}] bridging {dyn_topic} and {static_topic} '
            f'-> /tf, /tf_static')

    # ---------- quality checks --------------------------------------------
    def _check_prefix(self, ns: str, transforms) -> None:
        if not self._warn_bare or ns in self._warned_bare_per_ns or not transforms:
            return
        fid = transforms[0].header.frame_id
        cid = transforms[0].child_frame_id
        prefix = f'{ns}/'
        if not (fid.startswith(prefix) or cid.startswith(prefix)):
            self.get_logger().warn(
                f'namespace /{ns} is publishing TF with bare frames '
                f'({fid!r} -> {cid!r}); this will collide with other robots. '
                f'Configure robot_state_publisher with frame_prefix: "{ns}/".')
            self._warned_bare_per_ns.add(ns)

    # ---------- bridging --------------------------------------------------
    def _on_dynamic(self, msg: TFMessage, ns: str) -> None:
        if not msg.transforms:
            return
        self._check_prefix(ns, msg.transforms)
        self._tf_pub.publish(msg)

    def _on_static(self, msg: TFMessage, ns: str) -> None:
        if not msg.transforms:
            return
        self._check_prefix(ns, msg.transforms)
        fresh = []
        for t in msg.transforms:
            key = (t.header.frame_id, t.child_frame_id)
            if key in self._static_seen:
                continue
            self._static_seen.add(key)
            fresh.append(t)
        if fresh:
            out = TFMessage()
            out.transforms = fresh
            self._tf_static_pub.publish(out)
            for t in fresh:
                self.get_logger().info(
                    f'[{ns}][static] {t.header.frame_id} -> {t.child_frame_id}')


def main() -> None:
    rclpy.init()
    node = TFBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
