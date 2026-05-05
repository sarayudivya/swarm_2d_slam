"""Single-shot swarm health probe.

Prints per-robot pass/fail for the things that typically break in a
multi-robot bring-up:

    * scan stream alive            (lidar publishing at all)
    * odom -> base_link in TF      (Webots dynamic driver publishing)
    * map -> odom in TF            (slam_toolbox alive)
    * global_map publishing        (swarm_map_merger alive)
    * Nav2 lifecycles active       (controller, planner, bt_navigator)

Usage::

    # Auto-discover from the topic graph (no robots.yaml)
    ros2 run swarm_bringup swarm_health

    # Explicit list
    ros2 run swarm_bringup swarm_health --robots ugv_01,ugv_02,ugv_03

    # Wait window in seconds for each scan rate measurement (default 1.5)
    ros2 run swarm_bringup swarm_health --window 2.0

When something is RED you can use the right column ("hint") to copy the
exact recovery command.
"""

from __future__ import annotations

import argparse
import re
import sys
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from tf2_msgs.msg import TFMessage
from lifecycle_msgs.srv import GetState


_TF_TOPIC_RE = re.compile(r'^/(?P<ns>[A-Za-z_][\w/]*)/tf(?:_static)?$')

GREEN = '\033[32m'
RED = '\033[31m'
YELLOW = '\033[33m'
RESET = '\033[0m'
BOLD = '\033[1m'


def _ok(msg: str) -> str: return f'{GREEN}OK{RESET}    {msg}'
def _fail(msg: str) -> str: return f'{RED}FAIL{RESET}  {msg}'
def _warn(msg: str) -> str: return f'{YELLOW}WARN{RESET}  {msg}'


@dataclass
class RobotReport:
    name: str
    scan_hz: float = 0.0
    odom_to_base: bool = False
    map_to_odom: bool = False
    global_map_hz: float = 0.0
    lifecycle: Dict[str, str] = field(default_factory=dict)

    def render(self) -> List[str]:
        out = [f'{BOLD}--- {self.name} ---{RESET}']

        if self.scan_hz > 0:
            out.append(_ok(f'/{self.name}/scan @ {self.scan_hz:.1f} Hz'))
        else:
            out.append(_fail(f'no /{self.name}/scan messages -> Webots '
                             'lidar device for this robot is silent'))

        if self.odom_to_base:
            out.append(_ok(f'TF {self.name}/odom -> {self.name}/base_link'))
        else:
            out.append(_fail(
                f'no TF {self.name}/odom -> {self.name}/base_link  '
                f'-> Webots driver for {self.name} did not start. '
                f'Restart this robot in Webots before relaunching its '
                f'swarm stack.'))

        if self.map_to_odom:
            out.append(_ok(f'TF {self.name}/map -> {self.name}/odom'))
        else:
            if self.odom_to_base:
                hint = (f'slam_toolbox stuck (queue full from sim_time '
                        f'jump). Recover with: '
                        f'ros2 lifecycle set /{self.name}/slam_toolbox '
                        f'shutdown')
            else:
                hint = ('blocked on missing odom; fix odom first')
            out.append(_fail(f'no TF {self.name}/map -> {self.name}/odom '
                             f'-> {hint}'))

        if self.global_map_hz > 0:
            out.append(_ok(
                f'/{self.name}/global_map @ {self.global_map_hz:.2f} Hz'))
        else:
            out.append(_warn(
                f'/{self.name}/global_map silent  '
                f'-> swarm_map_merger never started, or no keyframes yet '
                f'(needs slam working + the robot actually moving)'))

        for srv, state in self.lifecycle.items():
            label = f'/{self.name}/{srv} lifecycle = {state}'
            if state == 'active':
                out.append(_ok(label))
            elif state in ('inactive', 'unconfigured'):
                out.append(_warn(label + '  -> still bringing up'))
            else:
                out.append(_fail(
                    label + (f'  -> ros2 lifecycle set /{self.name}/{srv} '
                             f'shutdown   (respawn=true will restart it)')))

        return out


class HealthProbe(Node):
    def __init__(self, robots: List[str], window: float):
        super().__init__('swarm_health')
        self._robots = robots
        self._window = window
        self._scan_counts: Dict[str, int] = {r: 0 for r in robots}
        self._global_map_counts: Dict[str, int] = {r: 0 for r in robots}
        self._tf_static: List = []
        self._tf_dynamic: List = []

        self._tf_static_qos = QoSProfile(
            depth=100, history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self._tf_qos = QoSProfile(
            depth=100, history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE)
        self._map_qos = QoSProfile(
            depth=1, history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self._scan_qos = QoSProfile(
            depth=10, history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.BEST_EFFORT)

        self.create_subscription(TFMessage, '/tf',
                                 self._on_tf_dynamic, self._tf_qos)
        self.create_subscription(TFMessage, '/tf_static',
                                 self._on_tf_static, self._tf_static_qos)

        for r in robots:
            self.create_subscription(
                LaserScan, f'/{r}/scan',
                lambda _m, name=r: self._scan_counts.__setitem__(
                    name, self._scan_counts[name] + 1),
                self._scan_qos)
            self.create_subscription(
                OccupancyGrid, f'/{r}/global_map',
                lambda _m, name=r: self._global_map_counts.__setitem__(
                    name, self._global_map_counts[name] + 1),
                self._map_qos)

    def _on_tf_dynamic(self, msg: TFMessage):
        for t in msg.transforms:
            self._tf_dynamic.append((t.header.frame_id, t.child_frame_id))

    def _on_tf_static(self, msg: TFMessage):
        for t in msg.transforms:
            self._tf_static.append((t.header.frame_id, t.child_frame_id))

    def has_tf(self, parent: str, child: str) -> bool:
        e = (parent, child)
        return e in self._tf_static or e in self._tf_dynamic

    def lifecycle_state(self, robot: str, srv: str,
                        timeout: float = 1.0) -> str:
        cli = self.create_client(GetState, f'/{robot}/{srv}/get_state')
        if not cli.wait_for_service(timeout_sec=timeout):
            return 'unreachable'
        req = GetState.Request()
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if not fut.done() or fut.result() is None:
            return 'unreachable'
        return fut.result().current_state.label


def _discover(robots_arg: str, timeout: float = 3.0) -> List[str]:
    if robots_arg:
        return [r.strip() for r in robots_arg.split(',') if r.strip()]
    own_init = False
    if not rclpy.ok():
        rclpy.init()
        own_init = True
    n = rclpy.create_node('swarm_health_disco')
    found: set = set()
    end = time.time() + timeout
    while time.time() < end:
        for topic, types in n.get_topic_names_and_types():
            if 'tf2_msgs/msg/TFMessage' not in types:
                continue
            m = _TF_TOPIC_RE.match(topic)
            if not m:
                continue
            ns = m.group('ns')
            if ns and ns not in ('tf', 'tf_static'):
                found.add(ns)
        time.sleep(0.25)
    n.destroy_node()
    if own_init:
        rclpy.shutdown()
    return sorted(found)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--robots', default='',
                   help='Comma-separated list (default: auto-discover)')
    p.add_argument('--window', type=float, default=1.5,
                   help='Seconds to count scan/map messages')
    p.add_argument('--no-lifecycle', action='store_true',
                   help='Skip Nav2 lifecycle queries (faster).')
    args = p.parse_args()

    robots = _discover(args.robots)
    if not robots:
        print(_fail('no robots found in topic graph; pass --robots ...'),
              file=sys.stderr)
        sys.exit(2)

    print(f'probing {len(robots)} robot(s): {", ".join(robots)} '
          f'(window={args.window:.1f}s)\n')

    if not rclpy.ok():
        rclpy.init()
    probe = HealthProbe(robots, args.window)
    end = time.time() + args.window
    while time.time() < end:
        rclpy.spin_once(probe, timeout_sec=0.1)

    nav2_services = [] if args.no_lifecycle else [
        'controller_server', 'planner_server', 'bt_navigator',
        'behavior_server']

    reports: List[RobotReport] = []
    for r in robots:
        rep = RobotReport(name=r)
        rep.scan_hz = probe._scan_counts[r] / args.window
        rep.global_map_hz = probe._global_map_counts[r] / args.window
        rep.odom_to_base = probe.has_tf(f'{r}/odom', f'{r}/base_link')
        rep.map_to_odom = probe.has_tf(f'{r}/map', f'{r}/odom')
        for srv in nav2_services:
            rep.lifecycle[srv] = probe.lifecycle_state(r, srv)
        reports.append(rep)

    for rep in reports:
        print()
        for line in rep.render():
            print('  ' + line)

    probe.destroy_node()
    rclpy.shutdown()

    fails = sum(
        1 for r in reports
        if r.scan_hz == 0 or not r.odom_to_base or not r.map_to_odom)
    print(f'\n{BOLD}summary{RESET}: {len(reports) - fails}/{len(reports)} '
          'robots healthy (scan + odom + map all green)')
    sys.exit(0 if fails == 0 else 1)


if __name__ == '__main__':
    main()
