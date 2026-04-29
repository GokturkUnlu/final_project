#!/usr/bin/env python3
"""
PuduBot 2 - WebSocket Odometry Relay

Connects to the PuduBot's Android tablet via WebSocket to receive the
highly accurate fused odometry/pose (wheels + IMU). 
It then translates this `{ "type": "pose", "x": ..., "y": ..., "angle": ... }`
packet into a continuous ROS 2 Transform (odom -> base_link).

This allows slam_toolbox to use the robot's real odometry instead of relying purely on LiDAR.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import websocket
import json
import threading
import time
import math
import os

class WebSocketOdomNode(Node):
    def __init__(self, ip="192.168.3.6", port=8765):
        super().__init__('pudu_websocket_odom')
        self.ip = ip
        self.port = port
        self.ws_url = f"ws://{ip}:{port}"
        
        # TF Broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # State variables to continuously publish
        self.last_x = 0.0
        self.last_y = 0.0
        self.last_theta = 0.0
        
        # Connect to WebSocket in a background thread
        self.ws_thread = threading.Thread(target=self.run_websocket, daemon=True)
        self.ws_thread.start()
        
        self.get_logger().info(f"🟢 Started WebSocket Odom Node. Connecting to {self.ws_url} ...")

    def run_websocket(self):
        while rclpy.ok():
            try:
                ws = websocket.WebSocketApp(
                    self.ws_url,
                    on_message=self.on_message,
                    on_error=self.on_error,
                    on_close=self.on_close
                )
                ws.run_forever()
            except Exception as e:
                self.get_logger().error(f"WebSocket Exception: {e}")
            
            # Reconnect delay
            time.sleep(2.0)

    def on_message(self, ws, message):
        try:
            data = json.loads(message)
            if data.get("type") == "pose":
                pose = data.get("data", {})
                
                # Extract X, Y, and Angle (degrees -> radians)
                x = float(pose.get("x", 0.0))
                y = float(pose.get("y", 0.0))
                
                if "orientation" in pose:
                    # Some versions send radians natively in 'orientation'
                    raw_theta = float(pose["orientation"])
                else:
                    # Others send degrees in 'angle'
                    raw_theta = math.radians(float(pose.get("angle", 0.0)))
                
                # Apply 90-degree Coordinate Transformation
                # Android UI Coords: X=Right, Y=Forward, Angle=0 is Right
                # ROS Standard Coords: X=Forward, Y=Left, Angle=0 is Forward
                self.last_x = y
                self.last_y = -x
                self.last_theta = raw_theta - (math.pi / 2.0)
                
                # Publish the TF immediately when fresh data arrives
                self.publish_tf()
                
        except json.JSONDecodeError:
            pass
        except Exception as e:
            self.get_logger().error(f"Error processing pose JSON: {e}")

    def on_error(self, ws, error):
        self.get_logger().warn(f"WebSocket Error: {error}")

    def on_close(self, ws, close_status_code, close_msg):
        self.get_logger().warn("WebSocket Disconnected. Reconnecting...")

    def publish_tf(self):
        t = TransformStamped()
        
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        
        t.transform.translation.x = self.last_x
        t.transform.translation.y = self.last_y
        t.transform.translation.z = 0.0
        
        theta = self.last_theta
        
        # Convert yaw to quaternion (roll=0, pitch=0)
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = math.sin(theta / 2.0)
        t.transform.rotation.w = math.cos(theta / 2.0)
        
        self.tf_broadcaster.sendTransform(t)

def main(args=None):
    # Fetch IP from environment variable to match the docker-compose setup
    robot_ip = os.environ.get("ROBOT_IP", "192.168.3.6")
    
    rclpy.init(args=args)
    node = WebSocketOdomNode(ip=robot_ip)
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
