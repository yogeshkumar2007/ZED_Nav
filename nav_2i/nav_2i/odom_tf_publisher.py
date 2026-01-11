#!/usr/bin/env python3
"""
Odom TF Publisher Node
Publishes TF transform from odom to base_footprint using ZED 2i odometry.
This bridges the ZED 2i visual odometry to the navigation stack.
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import math


class OdomTFPublisher(Node):
    """
    Node that subscribes to ZED 2i odometry and publishes TF transforms.
    """

    def __init__(self):
        super().__init__("odom_tf_publisher")

        # Parameters
        self.declare_parameter("odom_topic", "/zed/zed_node/odom")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("publish_tf", True)

        self.odom_topic = (
            self.get_parameter("odom_topic").get_parameter_value().string_value
        )
        self.odom_frame = (
            self.get_parameter("odom_frame").get_parameter_value().string_value
        )
        self.base_frame = (
            self.get_parameter("base_frame").get_parameter_value().string_value
        )
        self.publish_tf = (
            self.get_parameter("publish_tf").get_parameter_value().bool_value
        )

        # TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # Odometry publisher (re-publish with correct frame IDs if needed)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)

        # Subscribe to ZED odometry
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_callback, 10
        )

        self.get_logger().info(f"Odom TF Publisher started")
        self.get_logger().info(f"  Subscribing to: {self.odom_topic}")
        self.get_logger().info(
            f"  Publishing TF: {self.odom_frame} -> {self.base_frame}"
        )

    def odom_callback(self, msg):
        """Handle incoming odometry from ZED 2i."""
        # Publish TF transform
        if self.publish_tf:
            t = TransformStamped()
            t.header.stamp = msg.header.stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame

            t.transform.translation.x = msg.pose.pose.position.x
            t.transform.translation.y = msg.pose.pose.position.y
            t.transform.translation.z = msg.pose.pose.position.z

            t.transform.rotation = msg.pose.pose.orientation

            self.tf_broadcaster.sendTransform(t)

        # Re-publish odometry with standard frame IDs
        odom_msg = Odometry()
        odom_msg.header = msg.header
        odom_msg.header.frame_id = self.odom_frame
        odom_msg.child_frame_id = self.base_frame
        odom_msg.pose = msg.pose
        odom_msg.twist = msg.twist

        self.odom_pub.publish(odom_msg)


def main(args=None):
    rclpy.init(args=args)
    node = OdomTFPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
