"""Throttle Gazebo clock messages without requiring topic_tools."""
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock


class ClockThrottle(Node):
    def __init__(self):
        super().__init__('clock_throttle')
        input_topic = self.declare_parameter('input_topic', '/sim/clock_raw').value
        output_topic = self.declare_parameter('output_topic', '/clock').value
        rate_hz = float(self.declare_parameter('rate_hz', 100.0).value)
        self._period = (1.0 / rate_hz) if rate_hz > 0.0 else 0.0
        self._last_pub = 0.0

        sub_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        pub_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._pub = self.create_publisher(Clock, output_topic, pub_qos)
        self.create_subscription(Clock, input_topic, self._on_clock, sub_qos)

    def _on_clock(self, msg: Clock):
        now = time.monotonic()
        if self._period <= 0.0 or now - self._last_pub >= self._period:
            self._last_pub = now
            self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ClockThrottle()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
