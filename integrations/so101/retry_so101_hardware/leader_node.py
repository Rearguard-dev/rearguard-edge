from __future__ import annotations

from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .units import JOINT_ORDER, lerobot_to_radians


class LeaderNode(Node):
    """Read-only ROS 2 publisher for the back-drivable SO-101 leader."""

    def __init__(self) -> None:
        super().__init__("so101_leader")
        self.declare_parameter("port", "")
        self.declare_parameter("teleop_id", "retry_so101_leader")
        self.declare_parameter("calibration_dir", "")
        self.declare_parameter("publish_rate", 30.0)
        self.declare_parameter("num_read_retries", 5)
        port = self.get_parameter("port").value
        if not port:
            raise RuntimeError("parameter 'port' is required")

        from lerobot.teleoperators.so_leader.config_so_leader import SO101LeaderConfig
        from lerobot.teleoperators.so_leader.so_leader import SO101Leader

        calibration_dir = self.get_parameter("calibration_dir").value
        num_read_retries = int(self.get_parameter("num_read_retries").value)
        if num_read_retries < 1:
            raise RuntimeError("num_read_retries must be at least 1")
        config = SO101LeaderConfig(
            port=port,
            id=self.get_parameter("teleop_id").value,
            calibration_dir=Path(calibration_dir) if calibration_dir else None,
            use_degrees=True,
            num_read_retries=num_read_retries,
        )
        self.teleop = SO101Leader(config)
        self.teleop.connect(calibrate=False)
        if not self.teleop.is_calibrated:
            self.teleop.disconnect()
            raise RuntimeError(
                f"no valid calibration for leader id {config.id!r}; run 03_calibrate.sh leader"
            )
        self.publisher = self.create_publisher(JointState, "/leader/joint_states", 10)
        rate = float(self.get_parameter("publish_rate").value)
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(
            "leader connected read-only; publishing /leader/joint_states; "
            f"serial read retries={num_read_retries}"
        )

    def _tick(self) -> None:
        try:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(JOINT_ORDER)
            msg.position = lerobot_to_radians(self.teleop.get_action())
            self.publisher.publish(msg)
        except Exception as exc:
            self.get_logger().error(f"leader bus read failed: {exc}", throttle_duration_sec=1.0)

    def destroy_node(self):
        try:
            if getattr(self, "teleop", None) is not None and self.teleop.is_connected:
                self.teleop.disconnect()
        finally:
            return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = LeaderNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
