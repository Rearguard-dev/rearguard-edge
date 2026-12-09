from __future__ import annotations

import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from .units import JOINT_ORDER


class TeleopNode(Node):
    """Relay calibrated leader positions into the follower command contract."""

    def __init__(self) -> None:
        super().__init__("so101_leader_follower_teleop")
        self.declare_parameter("leader_timeout", 0.25)
        self.timeout = float(self.get_parameter("leader_timeout").value)
        self.last_rx = 0.0
        self.last_positions = None
        self.stale_warned = False
        self.publisher = self.create_publisher(Float64MultiArray, "/arm_controller/commands", 10)
        self.create_subscription(JointState, "/leader/joint_states", self._on_leader, 10)
        self.create_timer(0.05, self._watchdog)

    def _on_leader(self, msg: JointState) -> None:
        positions = dict(zip(msg.name, msg.position))
        if not all(joint in positions for joint in JOINT_ORDER):
            self.get_logger().error("leader state is missing one or more SO-101 joints", throttle_duration_sec=1.0)
            return
        self.last_rx = time.monotonic()
        self.stale_warned = False
        self.last_positions = [positions[joint] for joint in JOINT_ORDER]
        self.publisher.publish(Float64MultiArray(data=self.last_positions))

    def _watchdog(self) -> None:
        if self.last_rx and time.monotonic() - self.last_rx > self.timeout and not self.stale_warned:
            self.get_logger().warning("leader stream stale; stopped publishing follower commands")
            self.stale_warned = True


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
