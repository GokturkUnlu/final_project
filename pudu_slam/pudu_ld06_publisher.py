#!/usr/bin/env python3
"""
PuduBot 2 - LD06 Lidar ROS2 Publisher
Reads LD06 lidar data from a virtual serial port (created by pudu_bridge.py)
and publishes sensor_msgs/LaserScan to /scan.

Usage:
    # Terminal 1: start the bridge
    python3 pudu_bridge.py /dev/ttyACM1

    # Terminal 2: start this node
    source /opt/ros/jazzy/setup.bash
    python3 pudu_ld06_publisher.py

    # Or specify a different port:
    python3 pudu_ld06_publisher.py --port ./vttyACM1
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import serial
import struct
import math
import argparse
import sys
import os

# LD06 packet constants
LD06_HEADER   = 0x54
LD06_DATALEN  = 0x2C  # 12 data points per packet
LD06_PKT_SIZE = 47

# CRC table for LD06 (CRC-8/Maxim)
_CRC_TABLE = [
    0x00, 0x4d, 0x9a, 0xd7, 0x79, 0x34, 0xe3, 0xae,
    0xf2, 0xbf, 0x68, 0x25, 0x8b, 0xc6, 0x11, 0x5c,
    0xa9, 0xe4, 0x33, 0x7e, 0xd0, 0x9d, 0x4a, 0x07,
    0x5b, 0x16, 0xc1, 0x8c, 0x22, 0x6f, 0xb8, 0xf5,
    0x1f, 0x52, 0x85, 0xc8, 0x66, 0x2b, 0xfc, 0xb1,
    0xed, 0xa0, 0x77, 0x3a, 0x94, 0xd9, 0x0e, 0x43,
    0xb6, 0xfb, 0x2c, 0x61, 0xcf, 0x82, 0x55, 0x18,
    0x44, 0x09, 0xde, 0x93, 0x3d, 0x70, 0xa7, 0xea,
    0x3e, 0x73, 0xa4, 0xe9, 0x47, 0x0a, 0xdd, 0x90,
    0xcc, 0x81, 0x56, 0x1b, 0xb5, 0xf8, 0x2f, 0x62,
    0x97, 0xda, 0x0d, 0x40, 0xee, 0xa3, 0x74, 0x39,
    0x65, 0x28, 0xff, 0xb2, 0x1c, 0x51, 0x86, 0xcb,
    0x21, 0x6c, 0xbb, 0xf6, 0x58, 0x15, 0xc2, 0x8f,
    0xd3, 0x9e, 0x49, 0x04, 0xaa, 0xe7, 0x30, 0x7d,
    0x88, 0xc5, 0x12, 0x5f, 0xf1, 0xbc, 0x6b, 0x26,
    0x7a, 0x37, 0xe0, 0xad, 0x03, 0x4e, 0x99, 0xd4,
    0x7c, 0x31, 0xe6, 0xab, 0x05, 0x48, 0x9f, 0xd2,
    0x8e, 0xc3, 0x14, 0x59, 0xf7, 0xba, 0x6d, 0x20,
    0xd5, 0x98, 0x4f, 0x02, 0xac, 0xe1, 0x36, 0x7b,
    0x27, 0x6a, 0xbd, 0xf0, 0x5e, 0x13, 0xc4, 0x89,
    0x63, 0x2e, 0xf9, 0xb4, 0x1a, 0x57, 0x80, 0xcd,
    0x91, 0xdc, 0x0b, 0x46, 0xe8, 0xa5, 0x72, 0x3f,
    0xca, 0x87, 0x50, 0x1d, 0xb3, 0xfe, 0x29, 0x64,
    0x38, 0x75, 0xa2, 0xef, 0x41, 0x0c, 0xdb, 0x96,
    0x42, 0x0f, 0xd8, 0x95, 0x3b, 0x76, 0xa1, 0xec,
    0xb0, 0xfd, 0x2a, 0x67, 0xc9, 0x84, 0x53, 0x1e,
    0xeb, 0xa6, 0x71, 0x3c, 0x92, 0xdf, 0x08, 0x45,
    0x19, 0x54, 0x83, 0xce, 0x60, 0x2d, 0xfa, 0xb7,
    0x5d, 0x10, 0xc7, 0x8a, 0x24, 0x69, 0xbe, 0xf3,
    0xaf, 0xe2, 0x35, 0x78, 0xd6, 0x9b, 0x4c, 0x01,
    0xf4, 0xb9, 0x6e, 0x23, 0x8d, 0xc0, 0x17, 0x5a,
    0x06, 0x4b, 0x9c, 0xd1, 0x7f, 0x32, 0xe5, 0xa8,
]


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc = _CRC_TABLE[(crc ^ b) & 0xFF]
    return crc


def parse_ld06_packet(pkt: bytes):
    """Parse a 47-byte LD06 packet. Returns (start_angle_deg, end_angle_deg, points) or None."""
    if len(pkt) != LD06_PKT_SIZE:
        return None
    if pkt[0] != LD06_HEADER or pkt[1] != LD06_DATALEN:
        return None
    if crc8(pkt[:46]) != pkt[46]:
        return None

    speed      = struct.unpack_from('<H', pkt, 2)[0] / 100.0   # deg/s
    start_ang  = struct.unpack_from('<H', pkt, 4)[0] / 100.0   # degrees
    end_ang    = struct.unpack_from('<H', pkt, 42)[0] / 100.0  # degrees
    # timestamp= struct.unpack_from('<H', pkt, 44)[0]           # ms

    points = []
    for i in range(12):
        offset = 6 + i * 3
        dist_mm   = struct.unpack_from('<H', pkt, offset)[0]
        intensity = pkt[offset + 2]
        points.append((dist_mm, intensity))

    return start_ang, end_ang, points


class Ld06Publisher(Node):
    def __init__(self, port_path: str, frame_id: str = 'laser'):
        super().__init__('ld06_publisher')
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.frame_id = frame_id

        # Accumulate one full 360° scan worth of packets
        self._scan_ranges  = {}  # angle_deg (int*10) → distance_m
        self._scan_intens  = {}
        self._last_start   = None

        try:
            self.ser = serial.Serial(port_path, baudrate=230400, timeout=0.1)
        except serial.SerialException as e:
            self.get_logger().error(f"Cannot open {port_path}: {e}")
            raise

        self.get_logger().info(f"LD06 publisher started on {port_path}")
        self._buf = bytearray()
        self.create_timer(0.002, self._read_cb)  # poll at 500 Hz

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
        while len(buf) >= LD06_PKT_SIZE:
            # Find next header
            idx = 0
            while idx < len(buf) - 1:
                if buf[idx] == LD06_HEADER and buf[idx + 1] == LD06_DATALEN:
                    break
                idx += 1

            if idx > 0:
                del buf[:idx]

            if len(buf) < LD06_PKT_SIZE:
                break

            pkt = bytes(buf[:LD06_PKT_SIZE])
            result = parse_ld06_packet(pkt)
            if result is None:
                # Bad CRC or wrong header — skip one byte and try again
                del buf[:1]
                continue

            del buf[:LD06_PKT_SIZE]
            self._handle_packet(*result)

    def _handle_packet(self, start_ang: float, end_ang: float, points):
        # Detect new revolution: start angle wraps back near 0°
        if self._last_start is not None and start_ang < self._last_start - 90.0:
            self._publish_scan()
            self._scan_ranges.clear()
            self._scan_intens.clear()

        self._last_start = start_ang

        # Interpolate angles for each of the 12 points
        if end_ang >= start_ang:
            angle_span = end_ang - start_ang
        else:
            angle_span = (360.0 - start_ang) + end_ang  # wrap

        for i, (dist_mm, intensity) in enumerate(points):
            if dist_mm == 0:
                continue
            frac = i / 11.0 if len(points) > 1 else 0.0
            ang = start_ang + frac * angle_span
            ang = ang % 360.0

            # Convert LD06 clockwise angle to ROS counter-clockwise angle
            ros_ang = 360.0 - ang
            if ros_ang == 360.0:
                ros_ang = 0.0

            # ── Rear blind-zone filter ────────────────────────────────────────
            # The LiDAR only covers the robot's front hemisphere.
            # Readings from 90° to 270° see the robot's own chassis and would
            # appear as a persistent wall arc in the SLAM map — discard them.
            if 90.0 <= ros_ang <= 270.0:
                continue

            key = int(ros_ang * 10)  # store in 0.1° bins
            self._scan_ranges[key] = dist_mm / 1000.0  # mm → m
            self._scan_intens[key] = float(intensity)

    def _publish_scan(self):
        if len(self._scan_ranges) < 100:
            return  # too few points for a valid scan

        now = self.get_clock().now()
        
        msg = LaserScan()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.frame_id
        msg.angle_min    = 0.0
        msg.angle_max    = 2.0 * math.pi
        msg.angle_increment = math.radians(0.1)   # 0.1° bins
        msg.time_increment  = 0.0
        msg.scan_time    = 0.1  # ~10 Hz
        msg.range_min    = 0.02
        msg.range_max    = 12.0

        n_bins = 3600  # 360° / 0.1°
        ranges     = [float('inf')] * n_bins
        intensities = [0.0] * n_bins

        for key, dist in self._scan_ranges.items():
            if 0 <= key < n_bins and msg.range_min <= dist <= msg.range_max:
                ranges[key]      = dist
                intensities[key] = self._scan_intens.get(key, 0.0)

        msg.ranges      = ranges
        msg.intensities = intensities
        self.pub.publish(msg)
        self.get_logger().info(
            f"Published scan: {sum(r < float('inf') for r in ranges)} valid points",
            throttle_duration_sec=2.0
        )


def main():
    parser = argparse.ArgumentParser(description="PuduBot 2 LD06 Lidar ROS2 Publisher")
    script_dir = os.path.dirname(os.path.abspath(__file__))
    default_port = os.path.join(script_dir, "vttyACM1")
    parser.add_argument("--port", default=default_port,
                        help=f"Virtual serial port from pudu_bridge.py (default: {default_port})")
    parser.add_argument("--frame-id", default="laser",
                        help="TF frame id for the scan (default: laser)")

    # Strip ROS args before argparse
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    try:
        node = Ld06Publisher(args.port, frame_id=args.frame_id)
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
