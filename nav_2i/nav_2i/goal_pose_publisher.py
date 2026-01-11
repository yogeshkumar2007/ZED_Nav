#!/usr/bin/env python3
"""
Goal Pose Publisher Node
Publishes goal poses for Nav2 navigation from local coordinates.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
import json
import math


class GoalPosePublisher(Node):
    """
    Node that publishes goal poses for Nav2 navigation.
    """

    def __init__(self):
        super().__init__("goal_pose_publisher")

        # Publisher for goal pose
        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)

        # Subscriber for local goal pose
        self.local_goal_sub = self.create_subscription(
            PoseStamped, "/goal_pose_local", self.local_goal_callback, 10
        )

        # Subscriber for JSON goal input
        self.json_goal_sub = self.create_subscription(
            String, "/goal_pose_json", self.json_goal_callback, 10
        )

        self.get_logger().info("Goal Pose Publisher Node started")

    def local_goal_callback(self, msg):
        """Forward local goal to Nav2."""
        self.goal_pub.publish(msg)
        self.get_logger().info(
            f"Published goal pose: x={msg.pose.position.x:.3f}, y={msg.pose.position.y:.3f}"
        )

    def json_goal_callback(self, msg):
        """Parse JSON goal and publish."""
        try:
            data = json.loads(msg.data)
            x = float(data["x"])
            y = float(data["y"])
            yaw = float(data.get("yaw", 0.0))

            goal_pose = PoseStamped()
            goal_pose.header.frame_id = "map"
            goal_pose.header.stamp = self.get_clock().now().to_msg()
            goal_pose.pose.position.x = x
            goal_pose.pose.position.y = y
            goal_pose.pose.position.z = 0.0
            goal_pose.pose.orientation.x = 0.0
            goal_pose.pose.orientation.y = 0.0
            goal_pose.pose.orientation.z = math.sin(yaw / 2.0)
            goal_pose.pose.orientation.w = math.cos(yaw / 2.0)

            self.goal_pub.publish(goal_pose)
            self.get_logger().info(f"Published goal pose: x={x:.3f}, y={y:.3f}")

        except (json.JSONDecodeError, KeyError, ValueError) as e:
            self.get_logger().error(f"Invalid goal format: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = GoalPosePublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
