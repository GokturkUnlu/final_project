#!/usr/bin/env python3
"""
PuduBot 2 - Odometry Topic Relay
Subscribes to /pudu/odom (published by pudu_mcu_publisher.py)
and re-publishes it on /odom so that slam_toolbox can subscribe
to the standard topic name without modifying pudu_mcu_publisher.py.

The frame_id fields (header.frame_id='odom', child_frame_id='base_link')
are passed through unchanged — slam_toolbox needs them to match its
odom_frame and base_frame parameters in slam_params.yaml.

Usage:
    source /opt/ros/jazzy/setup.bash
    python3 pudu_odom_relay.py
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


class OdomRelay(Node):
    def __init__(self):
        super().__init__('pudu_odom_relay')

        self.pub = self.create_publisher(Odometry, '/odom', 10)
        self.sub = self.create_subscription(
            Odometry, '/pudu/odom', self._cb, 10
        )
        self.get_logger().info('Odom relay running: /pudu/odom → /odom')

    def _cb(self, msg: Odometry):
        # Ensure frame IDs match slam_toolbox expectations
        msg.header.frame_id = 'odom'
        msg.child_frame_id  = 'base_link'
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = OdomRelay()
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
