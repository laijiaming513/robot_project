"""Publish calibrated joint positions without exposing arm control interfaces."""

import json
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .serial_reader import PORT, PositionReader


class JointStateNode(Node):
    def __init__(self, reader, joints):
        super().__init__("jetarm_joint_reader")
        self.reader = reader
        self.joints = joints
        self.publisher = self.create_publisher(JointState, "/arm/joint_states", 5)
        self.create_timer(0.5, self.poll_positions)

    def poll_positions(self):
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        for servo_id, joint in self.joints.items():
            position = self.reader.read_position(int(servo_id))
            if not 0 <= position <= 1000:
                raise ValueError(f"Invalid position {position} for JetArm servo {servo_id}")
            message.name.append(joint["name"])
            degrees = joint["sign"] * (position - joint["zero"]) / joint["units_per_deg"]
            message.position.append(math.radians(degrees))
        self.publisher.publish(message)


def main():
    rclpy.init()
    node = None
    try:
        config = Path(get_package_share_directory("jetarm_arm")) / "config" / "robot.json"
        joints = json.loads(config.read_text())["joints"]
        with PositionReader() as reader:
            node = JointStateNode(reader, joints)
            node.get_logger().info(f"Reading positions only: {PORT} at 1000000 baud")
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    except (OSError, ValueError) as error:
        rclpy.logging.get_logger("jetarm_joint_reader").error(str(error))
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0
