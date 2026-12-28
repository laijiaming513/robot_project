"""Publish a second LaserScan with chassis and rear speaker returns marked invalid."""

from copy import copy

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from .scan_geometry import chassis_ranges


class ScanFilter(Node):
    def __init__(self):
        super().__init__("c1_scan_filter")
        self.transforms = Buffer()
        self.listener = TransformListener(self.transforms, self)
        self.publisher = self.create_publisher(LaserScan, "/scan_filtered", 5)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)

    def on_scan(self, scan):
        try:
            transform = self.transforms.lookup_transform(
                "base_link", scan.header.frame_id, Time.from_msg(scan.header.stamp)
            ).transform
        except TransformException as error:
            self.get_logger().warning(f"等待雷达坐标变换：{error}", throttle_duration_sec=2.0)
            return
        filtered = copy(scan)
        filtered.ranges = chassis_ranges(scan, transform)
        self.publisher.publish(filtered)


def main():
    rclpy.init()
    node = ScanFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
