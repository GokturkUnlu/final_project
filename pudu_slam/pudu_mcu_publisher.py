#!/usr/bin/env python3
"""
PuduBot 2 - MCU Data ROS2 Publisher
Reads the STM32 MCU serial stream (ttyACM2, bridged via pudu_bridge.py)
and publishes:
  /pudu/imu   → sensor_msgs/Imu   (accelerometer + gyroscope)
  /pudu/odom  → nav_msgs/Odometry (wheel odometry, integrated pose)

Packet format (15 bytes):
  [0-4]  : 08 a8 a7 57 58  (sync)
  [5]    : 00
  [6]    : 0d
  [7]    : type byte
  [8-13] : 6 bytes payload (3 × int16 LE)
  [14]   : checksum

Type map (discovered by analysis):
  0x10 → accelerometer XYZ  (scale: /8192 * 9.81  m/s²)
  0x11 → gyroscope XYZ      (scale: /1024 * 0.001 rad/s, needs calibration)
  0xC7 → left wheel data
  0xC8 → right wheel data

Usage:
    # Terminal 1
    python3 pudu_bridge.py /dev/ttyACM2 --baud 115200

    # Terminal 2
    source /opt/ros/jazzy/setup.bash
    python3 pudu_mcu_publisher.py
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, AccelStamped
from tf2_ros import TransformBroadcaster
import serial
import struct
import math
import argparse
import os

# ── Packet constants ──────────────────────────────────────────────────────────
SYNC      = bytes([0x08, 0xa8, 0xa7, 0x57, 0x58])
PKT_SIZE  = 15

TYPE_ACCEL = 0x10
TYPE_GYRO  = 0x11
TYPE_WHEEL_L = 0xC7
TYPE_WHEEL_R = 0xC8

# Scale factors (approximate — refine by moving robot at known speed)
ACCEL_SCALE = 9.81 / 8192.0   # m/s² per LSB
GYRO_SCALE  = 0.001 / 1024.0  # rad/s per LSB (placeholder)

# Robot geometry (meters)
WHEEL_RADIUS  = 0.075   # 7.5 cm — adjust to actual wheel radius
WHEEL_BASE    = 0.45    # 45 cm between wheel centres — adjust to actual


def parse_packet(pkt: bytes):
    """Return (type, x, y, z) or None for invalid packet."""
    if len(pkt) != PKT_SIZE or pkt[:5] != SYNC:
        return None
    typ = pkt[7]
    x, y, z = struct.unpack_from('<hhh', pkt, 8)
    return typ, x, y, z


class McuPublisher(Node):
    def __init__(self, port_path: str):
        super().__init__('mcu_publisher')

        self.imu_pub   = self.create_publisher(Imu,          '/pudu/imu',   10)
        self.accel_pub = self.create_publisher(AccelStamped, '/pudu/accel', 10)
        self.odom_pub  = self.create_publisher(Odometry,     '/pudu/odom',  10)
        self.tf_br     = TransformBroadcaster(self)

        # Latest IMU data
        self._accel = (0.0, 0.0, 0.0)
        self._gyro  = (0.0, 0.0, 0.0)
        self._have_accel = False
        self._have_gyro  = False

        # Odometry state
        self._x     = 0.0
        self._y     = 0.0
        self._theta = 0.0
        self._last_wheel_l = None
        self._last_wheel_r = None
        self._last_odom_time = None

        try:
            self.ser = serial.Serial(port_path, baudrate=115200, timeout=0.1)
        except serial.SerialException as e:
            self.get_logger().error(f"Cannot open {port_path}: {e}")
            raise

        self.get_logger().info(f"MCU publisher started on {port_path}")
        self._buf = bytearray()
        self.create_timer(0.002, self._read_cb)

    # ── Serial reader ─────────────────────────────────────────────────────────
    def _read_cb(self):
        try:
            data = self.ser.read(512)
        except Exception:
            return
        if not data:
            return
        self._buf.extend(data)
        self._process_buf()

    def _process_buf(self):
        buf = self._buf
        while len(buf) >= PKT_SIZE:
            # Locate sync
            idx = 0
            while idx <= len(buf) - 5:
                if buf[idx:idx+5] == SYNC:
                    break
                idx += 1
            if idx > 0:
                del buf[:idx]
            if len(buf) < PKT_SIZE:
                break

            pkt = bytes(buf[:PKT_SIZE])
            result = parse_packet(pkt)
            if result is None:
                del buf[:1]
                continue
            del buf[:PKT_SIZE]
            self._handle_packet(*result)

    # ── Packet handler ────────────────────────────────────────────────────────
    def _handle_packet(self, typ: int, x: int, y: int, z: int):
        now = self.get_clock().now().to_msg()

        # Throttled log so user can see data is flowing
        if not hasattr(self, '_pkt_count'):
            self._pkt_count = 0
        self._pkt_count += 1
        if self._pkt_count % 200 == 0:
            self.get_logger().info(
                f"MCU packets received: {self._pkt_count}  "
                f"last type=0x{typ:02X} xyz=({x},{y},{z})"
            )

        if typ == TYPE_ACCEL:
            ax = x * ACCEL_SCALE
            ay = y * ACCEL_SCALE
            az = z * ACCEL_SCALE
            self._accel = (ax, ay, az)
            self._have_accel = True
            if self._have_gyro:
                self._publish_imu(now)

        elif typ == TYPE_GYRO:
            gx = x * GYRO_SCALE
            gy = y * GYRO_SCALE
            gz = z * GYRO_SCALE
            self._gyro = (gx, gy, gz)
            self._have_gyro = True

        elif typ in (TYPE_WHEEL_L, TYPE_WHEEL_R):
            self._handle_wheel(typ, x, y, z, now)

    def _publish_imu(self, stamp):
        msg = Imu()
        msg.header.stamp    = stamp
        msg.header.frame_id = 'imu'

        ax, ay, az = self._accel
        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az

        gx, gy, gz = self._gyro
        msg.angular_velocity.x = gx
        msg.angular_velocity.y = gy
        msg.angular_velocity.z = gz

        # Orientation unknown — set covariance to -1 (not provided)
        msg.orientation_covariance[0]            = -1.0
        msg.linear_acceleration_covariance[0]    =  0.01
        msg.angular_velocity_covariance[0]       =  0.01

        self.imu_pub.publish(msg)

        # Also publish as AccelStamped for RViz2 built-in display
        accel_msg = AccelStamped()
        accel_msg.header.stamp    = stamp
        accel_msg.header.frame_id = 'imu'
        accel_msg.accel.linear.x  = ax
        accel_msg.accel.linear.y  = ay
        accel_msg.accel.linear.z  = az
        accel_msg.accel.angular.x = gx
        accel_msg.accel.angular.y = gy
        accel_msg.accel.angular.z = gz
        self.accel_pub.publish(accel_msg)

    def _handle_wheel(self, typ, x, y, z, stamp):
        # ── Wheel packet interpretation ──────────────────────────────────────
        # y field carries encoder-tick speed for the wheel.
        # When the robot is stationary the MCU sends y=2048 (0x800) as an
        # idle / keep-alive value — this is NOT real velocity.  Ignore it.
        IDLE_SENTINEL = 2048
        MAX_SPEED_MPS = 2.0          # physically impossible above this
        TICKS_PER_REV = 1000
        SPEED_SCALE = (2 * math.pi * WHEEL_RADIUS) / TICKS_PER_REV  # m per tick

        raw_vel = y * SPEED_SCALE

        # Discard idle sentinel and physically impossible values
        if abs(y) == IDLE_SENTINEL or abs(raw_vel) > MAX_SPEED_MPS:
            return

        now_sec = stamp.sec + stamp.nanosec * 1e-9

        if typ == TYPE_WHEEL_L:
            self._vel_l = raw_vel
        elif typ == TYPE_WHEEL_R:
            self._vel_r = raw_vel

        # Integrate when we have both velocities fresh
        if not hasattr(self, '_vel_l') or not hasattr(self, '_vel_r'):
            return

        if self._last_odom_time is None:
            self._last_odom_time = now_sec
            return

        dt = now_sec - self._last_odom_time
        if dt <= 0 or dt > 0.5:
            self._last_odom_time = now_sec
            return
        self._last_odom_time = now_sec

        vl = self._vel_l
        vr = self._vel_r
        v     = (vr + vl) / 2.0
        omega = (vr - vl) / WHEEL_BASE

        self._x     += v * math.cos(self._theta) * dt
        self._y     += v * math.sin(self._theta) * dt
        self._theta += omega * dt

        self._publish_odom(stamp, v, omega)

    def _publish_odom(self, stamp, v, omega):
        msg = Odometry()
        msg.header.stamp    = stamp
        msg.header.frame_id = 'odom'
        msg.child_frame_id  = 'base_link'

        msg.pose.pose.position.x = self._x
        msg.pose.pose.position.y = self._y

        half = self._theta / 2.0
        msg.pose.pose.orientation.z = math.sin(half)
        msg.pose.pose.orientation.w = math.cos(half)

        msg.twist.twist.linear.x  = v
        msg.twist.twist.angular.z = omega

        msg.pose.covariance[0]  = 0.1
        msg.pose.covariance[7]  = 0.1
        msg.pose.covariance[35] = 0.1

        self.odom_pub.publish(msg)

        # NOTE: We intentionally do NOT broadcast odom→base_link TF here.
        # The MCU's wheel packet interpretation (y-field scale) is not yet
        # calibrated. Broadcasting a jittery TF causes slam_toolbox to place
        # each scan at a different pose → spiral/duplicate map artefact.
        # The static odom→base_link identity TF in start_slam.sh holds the
        # frame chain. When wheel calibration is confirmed correct, re-enable
        # the block below:
        #
        # tf = TransformStamped()
        # tf.header.stamp    = stamp
        # tf.header.frame_id = 'odom'
        # tf.child_frame_id  = 'base_link'
        # tf.transform.translation.x = self._x
        # tf.transform.translation.y = self._y
        # tf.transform.rotation.z    = math.sin(self._theta / 2.0)
        # tf.transform.rotation.w    = math.cos(self._theta / 2.0)
        # self.tf_br.sendTransform(tf)


# ── Entry point ───────────────────────────────────────────────────────────────
def main():
    parser = argparse.ArgumentParser(description="PuduBot 2 MCU ROS2 Publisher")
    script_dir = os.path.dirname(os.path.abspath(__file__))
    default_port = os.path.join(script_dir, "vttyACM2")
    parser.add_argument("--port", default=default_port,
                        help=f"Virtual serial port from pudu_bridge.py (default: {default_port})")
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    try:
        node = McuPublisher(args.port)
        rclpy.spin(node)
    except (KeyboardInterrupt, serial.SerialException, Exception):
        pass
    finally:
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
