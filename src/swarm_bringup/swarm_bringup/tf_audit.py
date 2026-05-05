"""Diagnose swarm TF state -- prints every frame_id currently on /tf_static
and /tf for both the global topics and the per-robot namespaced topics.

Purely decentralised: no robots.yaml is consulted. Either pass a list or
let the tool auto-discover from the live topic graph.

Run alongside a live swarm for ~3 s:

    # explicit robot list
    ros2 run swarm_bringup tf_audit --robots ugv_01,ugv_02

    # auto-discover from the live topic graph (default)
    ros2 run swarm_bringup tf_audit
"""
from __future__ import annotations

import argparse
import re
import sys
import time
from collections import defaultdict
from typing import Dict, List, Set, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from tf2_msgs.msg import TFMessage


_TF_TOPIC_RE = re.compile(r'^/(?P<ns>[A-Za-z_][\w/]*)/tf(?:_static)?$')


def _parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--robots', default='',
                   help='comma-separated robot names, e.g. ugv_01,ugv_02')
    p.add_argument('--seconds', type=float, default=3.0,
                   help='collection window before reporting')
    p.add_argument('--no-auto-discover', action='store_true',
                   help='do not scan the topic graph for /<ns>/tf topics')
    return p.parse_args()


class Auditor(Node):
    def __init__(self, robots: List[str], auto_discover: bool = True) -> None:
        super().__init__('swarm_tf_audit')
        self.dynamic_edges: Dict[str, Set[Tuple[str, str]]] = defaultdict(set)
        self.static_edges: Dict[str, Set[Tuple[str, str]]] = defaultdict(set)
        self._subscribed: Set[str] = set()

        self._dyn_qos = QoSProfile(depth=100, history=QoSHistoryPolicy.KEEP_LAST,
                                   reliability=QoSReliabilityPolicy.RELIABLE,
                                   durability=QoSDurabilityPolicy.VOLATILE)
        self._static_qos = QoSProfile(depth=100, history=QoSHistoryPolicy.KEEP_LAST,
                                      reliability=QoSReliabilityPolicy.RELIABLE,
                                      durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)

        self.create_subscription(TFMessage, '/tf',
                                 lambda m: self._ingest(m, 'GLOBAL', 'dynamic'),
                                 self._dyn_qos)
        self.create_subscription(TFMessage, '/tf_static',
                                 lambda m: self._ingest(m, 'GLOBAL', 'static'),
                                 self._static_qos)
        for name in robots:
            self._subscribe_ns(name)

        if auto_discover:
            self.create_timer(0.5, self._rediscover)

    def _subscribe_ns(self, ns: str) -> None:
        if ns in self._subscribed:
            return
        self._subscribed.add(ns)
        self.create_subscription(
            TFMessage, f'/{ns}/tf',
            lambda m, ns=ns: self._ingest(m, ns, 'dynamic'), self._dyn_qos)
        self.create_subscription(
            TFMessage, f'/{ns}/tf_static',
            lambda m, ns=ns: self._ingest(m, ns, 'static'), self._static_qos)

    def _rediscover(self) -> None:
        for topic, types in self.get_topic_names_and_types():
            if 'tf2_msgs/msg/TFMessage' not in types:
                continue
            m = _TF_TOPIC_RE.match(topic)
            if not m:
                continue
            ns = m.group('ns')
            if ns and ns not in ('tf', 'tf_static'):
                self._subscribe_ns(ns)

    def _ingest(self, msg: TFMessage, source: str, kind: str) -> None:
        bucket = self.dynamic_edges if kind == 'dynamic' else self.static_edges
        for t in msg.transforms:
            bucket[source].add((t.header.frame_id, t.child_frame_id))

    def report(self) -> None:
        print('\n================ SWARM TF AUDIT ================')
        for kind, bucket in (('STATIC', self.static_edges),
                             ('DYNAMIC', self.dynamic_edges)):
            print(f'\n--- {kind} ---')
            if not bucket:
                print('  (no transforms observed)')
                continue
            for source, edges in sorted(bucket.items()):
                print(f'  [{source}]  ({len(edges)} edges)')
                for parent, child in sorted(edges):
                    warn = ''
                    for p in ('ugv_', 'uav_'):
                        if f'/{p}' in parent or f'/{p}' in child:
                            warn = '  <-- DOUBLE-PREFIX, BROKEN'
                            break
                    print(f'    {parent:35s} -> {child}{warn}')
        print('\n================================================')
        print('What to look for:')
        print('  * slam_toolbox needs   <ns>/lidar_2d -> <ns>/base_link')
        print('    via STATIC on GLOBAL. Missing here = cause of the')
        print('    "Message Filter dropping message" queue-full errors.')
        print('  * Any "DOUBLE-PREFIX" line means tf_static_prefix_broadcaster')
        print('    is re-prefixing already-prefixed frames.')
        print('  * Edges only under [ugv_XX] and not under [GLOBAL] are not')
        print('    being forwarded; start swarm_tf_bridge_node to fix that.\n')


def main() -> None:
    args = _parse_args()
    robots = [r.strip() for r in args.robots.split(',') if r.strip()]
    auto_discover = not args.no_auto_discover

    if not robots and not auto_discover:
        print('ERROR: no robots specified and auto-discover disabled. '
              'Use --robots, or drop --no-auto-discover.',
              file=sys.stderr)
        sys.exit(2)

    mode = ', '.join(robots) if robots else '<auto-discover>'
    print(f'collecting TF for {args.seconds:.1f} s from robots: {mode}',
          file=sys.stderr)

    rclpy.init()
    node = Auditor(robots, auto_discover=auto_discover)
    end = time.time() + args.seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.report()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
