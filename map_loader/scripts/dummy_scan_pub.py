#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class DummyScanPublisher(Node):
    """Publishes a synthetic 360-deg LaserScan (room walls + obstacle + near self-hits) for testing map_tools."""

    def __init__(self):
        super().__init__('dummy_scan_publisher')
        self.declare_parameter('topic', '/test/scan')
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('rate_hz', 10.0)

        topic = self.get_parameter('topic').get_parameter_value().string_value
        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        rate_hz = max(0.5, self.get_parameter('rate_hz').get_parameter_value().double_value)

        self.pub = self.create_publisher(LaserScan, topic, 10)
        self.timer = self.create_timer(1.0 / rate_hz, self._on_timer)
        self.get_logger().info(f'Publishing synthetic LaserScan on {topic} ({rate_hz:.1f} Hz, frame={self.frame_id})')

    def _on_timer(self):
        n_rays = 360
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.angle_min = -math.pi
        msg.angle_max = math.pi - (2.0 * math.pi / n_rays)
        msg.angle_increment = 2.0 * math.pi / n_rays
        msg.scan_time = 0.1
        msg.range_min = 0.05
        msg.range_max = 15.0

        ranges = []
        half_room = 4.0
        for i in range(n_rays):
            ang = msg.angle_min + i * msg.angle_increment
            c = math.cos(ang)
            s = math.sin(ang)

            # Intersection with 8m x 8m square room walls
            tx = (half_room / abs(c)) if abs(c) > 1e-6 else 1e9
            ty = (half_room / abs(s)) if abs(s) > 1e-6 else 1e9
            r = min(tx, ty)

            # Inner obstacle pillar near +X (+1.8m, 0.0m)
            if abs(ang) < 0.18:
                r = min(r, 1.8)

            # Synthetic self-hit points near the robot at +/-90 deg (to verify pointcloud_removal)
            if abs(abs(ang) - math.pi / 2.0) < 0.12:
                r = 0.25

            ranges.append(float(r))

        msg.ranges = ranges
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DummyScanPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
