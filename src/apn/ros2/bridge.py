"""Optional ROS 2 bridge for APN velocity commands and sensor streams.

Install inside a ROS 2 Python environment. The core APN package intentionally
does not import rclpy at module import time.
"""
from __future__ import annotations

from typing import Callable, Any


class APNROS2Bridge:
    """Thin ROS 2 node exposing typed callbacks to the APN application."""

    def __init__(self, on_scan: Callable[[Any], None] | None = None,
                 on_odom: Callable[[Any], None] | None = None,
                 on_image: Callable[[Any], None] | None = None) -> None:
        try:
            import rclpy
            from geometry_msgs.msg import Twist
            from nav_msgs.msg import Odometry
            from sensor_msgs.msg import Image, LaserScan
            from rclpy.node import Node
        except ImportError as exc:
            raise RuntimeError("ROS 2 adapter requires rclpy and standard ROS messages") from exc

        class BridgeNode(Node):
            def __init__(self):
                super().__init__("apn_bridge")
                self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)
                self.create_subscription(LaserScan, "/scan", lambda msg: on_scan and on_scan(msg), 10)
                self.create_subscription(Odometry, "/odom", lambda msg: on_odom and on_odom(msg), 10)
                self.create_subscription(Image, "/camera/image_raw", lambda msg: on_image and on_image(msg), 10)

            def send_velocity(self, linear: float, angular: float) -> None:
                msg = Twist()
                msg.linear.x = float(linear)
                msg.angular.z = float(angular)
                self.publisher.publish(msg)

        self._rclpy = rclpy
        self.node = BridgeNode()

    def spin(self) -> None:
        self._rclpy.spin(self.node)

    def close(self) -> None:
        self.node.destroy_node()
        self._rclpy.shutdown()


def main() -> None:
    import rclpy
    rclpy.init()
    bridge = APNROS2Bridge()
    try:
        bridge.spin()
    finally:
        bridge.close()


if __name__ == "__main__":
    main()
