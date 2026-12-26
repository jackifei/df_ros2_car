#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 /odometry/filtered 累积成 /odom_path 轨迹，供 RViz Path 显示。"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped


class OdomToPath(Node):
    def __init__(self):
        super().__init__('odom_to_path')
        self.sub = self.create_subscription(
            Odometry, '/odometry/filtered', self.cb, 10)
        self.pub = self.create_publisher(Path, '/odom_path', 10)
        self.path = Path()
        self.path.header.frame_id = 'odom'

    def cb(self, msg: Odometry):
        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = 'odom'
        pose.pose = msg.pose.pose

        self.path.header.stamp = self.get_clock().now().to_msg()
        self.path.poses.append(pose)

        if len(self.path.poses) > 10000:
            self.path.poses = self.path.poses[-10000:]

        self.pub.publish(self.path)


def main(args=None):
    rclpy.init(args=args)
    node = OdomToPath()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()