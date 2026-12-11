#!/usr/bin/env python3
"""Publish the odom-to-base transform from Gazebo odometry."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class OdomTfBroadcaster(Node):
    def __init__(self) -> None:
        super().__init__('odom_tf_broadcaster')
        self._broadcaster = TransformBroadcaster(self)
        self._subscription = self.create_subscription(
            Odometry, '/odom', self._on_odom, 30)

    def _on_odom(self, msg: Odometry) -> None:
        transform = msg_to_transform(msg)
        self._broadcaster.sendTransform(transform)


def msg_to_transform(msg: Odometry):
    from geometry_msgs.msg import TransformStamped

    transform = TransformStamped()
    transform.header = msg.header
    transform.header.frame_id = msg.header.frame_id or 'odom'
    transform.child_frame_id = msg.child_frame_id or 'base_link'
    transform.transform.translation.x = msg.pose.pose.position.x
    transform.transform.translation.y = msg.pose.pose.position.y
    transform.transform.translation.z = msg.pose.pose.position.z
    transform.transform.rotation = msg.pose.pose.orientation
    return transform


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OdomTfBroadcaster()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

