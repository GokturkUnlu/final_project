#!/usr/bin/env python3
"""
PuduBot 2 - slam_toolbox Lifecycle Activator

slam_toolbox's async_slam_toolbox_node is a lifecycle node that starts in
"unconfigured" state. This script sends the CONFIGURE and ACTIVATE transitions
so the node actually starts processing scans and publishing the map.

The official slam_toolbox launch file does this automatically; this script
replicates that behaviour when running the binary directly.

Usage (called automatically by start_slam.sh after starting slam_toolbox):
    python3 pudu_slam_activate.py
"""

import sys
import time
import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import ChangeState, GetState
from lifecycle_msgs.msg import Transition, State


NODE_NAME = 'slam_toolbox'
TIMEOUT   = 15.0   # seconds to wait for the service to appear


class LifecycleActivator(Node):
    def __init__(self):
        super().__init__('slam_lifecycle_activator')
        self.change_state = self.create_client(
            ChangeState, f'/{NODE_NAME}/change_state')
        self.get_state = self.create_client(
            GetState, f'/{NODE_NAME}/get_state')

    def wait_for_node(self) -> bool:
        """Wait until slam_toolbox lifecycle services are available."""
        self.get_logger().info(
            f'Waiting for /{NODE_NAME}/change_state service...')
        if not self.change_state.wait_for_service(timeout_sec=TIMEOUT):
            self.get_logger().error(
                f'slam_toolbox lifecycle service not found after {TIMEOUT}s')
            return False
        return True

    def transition(self, transition_id: int, label: str) -> bool:
        req = ChangeState.Request()
        req.transition.id = transition_id
        future = self.change_state.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() and future.result().success:
            self.get_logger().info(f'slam_toolbox: {label} ✓')
            return True
        self.get_logger().error(f'slam_toolbox: {label} FAILED')
        return False

    def activate(self) -> bool:
        if not self.wait_for_node():
            return False

        # State machine: unconfigured → (configure) → inactive → (activate) → active
        ok = self.transition(Transition.TRANSITION_CONFIGURE, 'CONFIGURE')
        if not ok:
            return False
        time.sleep(0.5)
        ok = self.transition(Transition.TRANSITION_ACTIVATE, 'ACTIVATE')
        return ok


def main():
    rclpy.init()
    node = LifecycleActivator()
    try:
        success = node.activate()
        if not success:
            sys.exit(1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
