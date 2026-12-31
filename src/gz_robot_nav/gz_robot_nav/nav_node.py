#!/usr/bin/env python3
"""
ROS 2 node: waypoint navigation with lidar obstacle avoidance.

Subscribes:  /odom (nav_msgs/Odometry)   - robot pose from the Gazebo diff-drive plugin
             /imu  (sensor_msgs/Imu)       - gyro, corrects the heading from the wheels
             /scan (sensor_msgs/LaserScan) - 360 deg lidar
             /goal_pose (geometry_msgs/PoseStamped) - optional: send a new goal any time
Publishes:   /cmd_vel (geometry_msgs/Twist)
             /nav_state (std_msgs/String)  - GO_TO_GOAL / AVOID / CLEAR / DONE
             /estimated_pose (geometry_msgs/PoseStamped) - where the robot thinks it is

Parameters (config/nav_params.yaml): waypoints as a flat list [x1, y1, x2, y2, ...],
speeds, gains and obstacle distances.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String

from gz_robot_nav.dead_reckoning import DeadReckoner
from gz_robot_nav.navigator import Navigator, NavParams, scan_to_sectors


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class NavNode(Node):
    def __init__(self):
        super().__init__("nav_node")
        defaults = NavParams()
        self.declare_parameter("waypoints", [3.5, 0.0, 3.5, 3.5, -3.0, 3.0, -3.0, -3.0, 0.0, 0.0])
        for field, value in vars(defaults).items():
            self.declare_parameter(field, value)

        self.declare_parameter("use_imu", True)

        params = NavParams(**{f: float(self.get_parameter(f).value) for f in vars(defaults)})
        flat = list(self.get_parameter("waypoints").value)
        waypoints = list(zip(flat[0::2], flat[1::2]))
        self.nav = Navigator(waypoints, params)

        self.reckoner = DeadReckoner()
        self.pose = None
        self.sectors = None
        self.last_state = None

        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        if self.get_parameter("use_imu").value:
            self.create_subscription(Imu, "/imu", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.state_pub = self.create_publisher(String, "/nav_state", 10)
        self.pose_pub = self.create_publisher(PoseStamped, "/estimated_pose", 10)
        self.create_timer(0.05, self.control_loop)   # 20 Hz

        self.get_logger().info(f"Navigating {len(waypoints)} waypoints: {waypoints}")

    # -------------------------------------------------------------- callbacks
    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = self.reckoner.update_odom(p.position.x, p.position.y, yaw_from_quaternion(p.orientation))

        est = PoseStamped()
        est.header = msg.header
        est.pose.position.x, est.pose.position.y = self.pose[:2]
        est.pose.orientation.z = math.sin(self.pose[2] / 2)
        est.pose.orientation.w = math.cos(self.pose[2] / 2)
        self.pose_pub.publish(est)

    def on_imu(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.reckoner.update_gyro(msg.angular_velocity.z, t)

    def on_scan(self, msg):
        self.sectors = scan_to_sectors(msg.ranges, msg.angle_min, msg.angle_increment,
                                       msg.range_max, msg.range_min)

    def on_goal(self, msg):
        goal = (msg.pose.position.x, msg.pose.position.y)
        self.nav.set_goals([goal])
        self.get_logger().info(f"New goal received: ({goal[0]:.2f}, {goal[1]:.2f})")

    # ---------------------------------------------------------------- control
    def control_loop(self):
        if self.pose is None or self.sectors is None:
            return  # wait for first odom + scan
        t = self.get_clock().now().nanoseconds * 1e-9
        prev_index = self.nav.index
        v, w = self.nav.step(*self.pose, self.sectors, t)

        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.cmd_pub.publish(cmd)

        if self.nav.index != prev_index:
            self.get_logger().info(f"Reached waypoint {prev_index + 1}/{len(self.nav.waypoints)}")
        if self.nav.state != self.last_state:
            self.get_logger().info(f"State -> {self.nav.state}")
            self.last_state = self.nav.state
        self.state_pub.publish(String(data=self.nav.state))


def main():
    rclpy.init()
    node = NavNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())  # stop the robot
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
