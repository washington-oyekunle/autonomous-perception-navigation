"""Closed-loop ROS 2 goal follower with online SLAM mapping."""
from __future__ import annotations

from math import atan2, cos, hypot, sin


def main() -> None:
    try:
        import rclpy
        from geometry_msgs.msg import PoseStamped, Twist
        from nav_msgs.msg import OccupancyGrid as OccupancyGridMsg, Odometry
        from rclpy.node import Node
        from sensor_msgs.msg import LaserScan as LaserScanMsg
        from tf_transformations import euler_from_quaternion
    except ImportError as exc:
        raise RuntimeError("apn-navigation requires ROS 2 rclpy, standard messages, and tf_transformations") from exc

    from apn.mapping.occupancy_grid import OccupancyGrid
    from apn.models import LaserScan, Pose2D
    from apn.slam.pipeline import LidarSlam2D

    class NavigationNode(Node):
        def __init__(self):
            super().__init__("apn_navigation")
            self.declare_parameter("map_width", 200)
            self.declare_parameter("map_height", 200)
            self.declare_parameter("map_resolution", 0.1)
            self.declare_parameter("max_linear_speed", 0.25)
            self.declare_parameter("max_angular_speed", 0.8)
            self.declare_parameter("sensor_timeout", 0.5)
            self.grid = OccupancyGrid(
                int(self.get_parameter("map_width").value),
                int(self.get_parameter("map_height").value),
                float(self.get_parameter("map_resolution").value),
                origin_x=-10.0, origin_y=-10.0,
            )
            self.slam = LidarSlam2D()
            self.pose = None
            self.odom_pose = None
            self.goal = None
            self.scan = None
            self.last_scan = self.get_clock().now()
            self.last_odom = self.get_clock().now()
            self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
            self.map_pub = self.create_publisher(OccupancyGridMsg, "/map", 1)
            self.pose_pub = self.create_publisher(PoseStamped, "/apn/pose", 10)
            self.create_subscription(LaserScanMsg, "/scan", self.on_scan, 10)
            self.create_subscription(Odometry, "/odom", self.on_odom, 10)
            self.create_subscription(PoseStamped, "/goal", self.on_goal, 10)
            self.create_timer(0.05, self.control)
            self.create_timer(1.0, self.publish_map)

        def on_odom(self, msg):
            q = msg.pose.pose.orientation
            _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
            self.odom_pose = Pose2D(msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
            if self.pose is None:
                self.pose = self.odom_pose
            self.last_odom = self.get_clock().now()

        def on_goal(self, msg):
            q = msg.pose.orientation
            _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
            self.goal = Pose2D(msg.pose.position.x, msg.pose.position.y, yaw)

        def on_scan(self, msg):
            self.last_scan = self.get_clock().now()
            self.scan = msg
            if self.odom_pose is None:
                return
            ranges = tuple(float(v) if v == v else float(msg.range_max) for v in msg.ranges)
            scan = LaserScan(ranges, float(msg.angle_min), float(msg.angle_increment),
                             float(msg.range_min), float(msg.range_max))
            frame = self.slam.add_scan(scan, self.odom_pose)
            self.pose = frame.pose
            out = PoseStamped()
            out.header = msg.header
            out.header.frame_id = "map"
            out.pose.position.x = frame.pose.x
            out.pose.position.y = frame.pose.y
            out.pose.orientation.z = sin(frame.pose.yaw / 2.0)
            out.pose.orientation.w = cos(frame.pose.yaw / 2.0)
            self.pose_pub.publish(out)
            self.grid.integrate_scan(frame.pose, scan)

        def publish_map(self):
            msg = OccupancyGridMsg()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "map"
            msg.info.resolution = float(self.grid.resolution)
            msg.info.width = self.grid.width
            msg.info.height = self.grid.height
            msg.info.origin.position.x = self.grid.origin_x
            msg.info.origin.position.y = self.grid.origin_y
            msg.info.origin.orientation.w = 1.0
            msg.data = []
            for row in self.grid.cells:
                for value in row:
                    if abs(value) < 0.1:
                        msg.data.append(-1)
                    else:
                        probability = 1.0 / (1.0 + __import__("math").exp(-value))
                        msg.data.append(max(0, min(100, round(probability * 100))))
            self.map_pub.publish(msg)

        def control(self):
            cmd = Twist()
            now = self.get_clock().now()
            timeout = float(self.get_parameter("sensor_timeout").value)
            scan_age = (now - self.last_scan).nanoseconds / 1e9
            odom_age = (now - self.last_odom).nanoseconds / 1e9
            if (self.pose is None or self.goal is None or self.scan is None
                    or scan_age > timeout or odom_age > timeout):
                self.cmd_pub.publish(cmd)
                return
            dx = self.goal.x - self.pose.x
            dy = self.goal.y - self.pose.y
            distance = hypot(dx, dy)
            if distance < 0.15:
                self.cmd_pub.publish(cmd)
                return
            heading = atan2(dy, dx)
            error = atan2(sin(heading - self.pose.yaw), cos(heading - self.pose.yaw))
            front_ranges = [
                r for i, r in enumerate(self.scan.ranges)
                if self.scan.range_min <= r < self.scan.range_max
                and abs(self.scan.angle_min + i * self.scan.angle_increment) < 0.45
            ]
            front = min(front_ranges, default=float("inf"))
            max_angular = float(self.get_parameter("max_angular_speed").value)
            if front < 0.55:
                cmd.angular.z = max_angular if error >= 0 else -max_angular
            else:
                cmd.angular.z = max(-max_angular, min(max_angular, 2.0 * error))
                cmd.linear.x = min(float(self.get_parameter("max_linear_speed").value),
                                   0.8 * distance) * max(0.0, cos(error))
                if front < 1.0:
                    cmd.linear.x = min(cmd.linear.x, 0.08)
            self.cmd_pub.publish(cmd)

    rclpy.init()
    node = NavigationNode()
    try:
        rclpy.spin(node)
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
