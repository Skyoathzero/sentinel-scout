#!/usr/bin/env python3
import sys

from nav_msgs.msg import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformException, TransformListener

from sentinel_tether import tether_core

REPORT_PERIOD_S = 0.5
POSE_FRESH_S = 2.0
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class TetherNode(Node):
    def __init__(self):
        super().__init__('sentinel_tether')
        self.declare_parameter('installed', False)
        self.declare_parameter('slack_factor', 1.1)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.installed = bool(self.get_parameter('installed').value)
        self.slack_factor = float(self.get_parameter('slack_factor').value)
        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.trail = []
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.estimate = self.create_publisher(Float32, '/tether/paid_out_estimate_m', 10)
        self.status = self.create_publisher(String, '/tether/status', LATCHED)
        self.status.publish(String(data=tether_core.status_text(self.installed)))
        self.create_subscription(Path, '/mission/trail', self.on_trail, LATCHED)
        self.create_timer(REPORT_PERIOD_S, self.report)
        self.get_logger().info('Tether: %s. The length is an estimate from the path driven, not a measurement.'
                               % tether_core.status_text(self.installed))

    def on_trail(self, message):
        self.trail = [(pose.pose.position.x, pose.pose.position.y) for pose in message.poses]

    def pose_on_map(self):
        try:
            transform = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        if (self.get_clock().now() - Time.from_msg(transform.header.stamp)).nanoseconds / 1e9 > POSE_FRESH_S:
            return None
        return (transform.transform.translation.x, transform.transform.translation.y)

    def report(self):
        value = tether_core.paid_out_estimate_m(self.installed, self.slack_factor, self.trail, self.pose_on_map())
        if value is not None:
            self.estimate.publish(Float32(data=float(value)))


def main():
    rclpy.init()
    node = None
    try:
        node = TetherNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
