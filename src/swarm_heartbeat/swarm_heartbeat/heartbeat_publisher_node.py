"""Publishes liveness: ``heartbeat=true`` and ``status=ALIVE`` while this node runs.

Topic: ``/<robot_id>/<heartbeat_topic_suffix>`` (default ``.../swarm/heartbeat``).
When the node stops, nothing is published (peers infer dead via timeout).
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from swarm_interfaces.msg import Heartbeat

from swarm_common import StatusReporter, new_session_id


class HeartbeatPublisherNode(Node):

    def __init__(self):
        super().__init__('swarm_heartbeat_pub')

        self.robot_id = self.declare_parameter('robot_id', 'ugv_01').get_parameter_value().string_value
        self.heartbeat_period = self.declare_parameter('heartbeat_period_sec', 1.0).get_parameter_value().double_value
        suffix = self.declare_parameter('heartbeat_topic_suffix', 'swarm/heartbeat').get_parameter_value().string_value
        self._topic_suffix = suffix.strip().strip('/')

        self.session_id = new_session_id()

        hb_qos = QoSProfile(
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST)

        topic = f'/{self.robot_id}/{self._topic_suffix}'
        self._pub = self.create_publisher(Heartbeat, topic, hb_qos)

        self.create_timer(self.heartbeat_period, self._tick_alive)

        self.status = StatusReporter(self, self.robot_id, self.session_id,node_name='swarm_heartbeat_pub')
        self.status.set('heartbeat_topic', topic)
        self.status.ok('alive publisher running')
        self.get_logger().info(f'heartbeat publisher: robot_id={self.robot_id} topic={topic}')

    def _tick_alive(self):
        m = Heartbeat()
        m.header.stamp = self.get_clock().now().to_msg()
        m.robot_id = self.robot_id
        m.session_id = self.session_id
        m.heartbeat = True
        m.status = Heartbeat.ALIVE
        self._pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = HeartbeatPublisherNode()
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
