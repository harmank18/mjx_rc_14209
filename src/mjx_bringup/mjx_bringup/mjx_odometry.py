#!/usr/bin/env python3
"""
mjx_odometry.py
Dead reckoning odometry from /cmd_vel for autonomous navigation.
Subscribes : /cmd_vel  (geometry_msgs/Twist)
Publishes  : /odom     (nav_msgs/Odometry)
Broadcasts : odom → base_footprint TF
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
import math

WHEELBASE = 0.235

class MjxOdometry(Node):
    def __init__(self):
        super().__init__('mjx_odometry')
        self.x     = 0.0
        self.y     = 0.0
        self.theta = 0.0

        self.linear_vel  = 0.0
        self.angular_vel = 0.0

        self.last_time = self.get_clock().now()

        self.odom_pub       = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(Twist, '/cmd_vel', self.cmdvel_callback, 10)
        self.create_timer(0.02, self.update_odometry)  # 50 Hz

        self.get_logger().info('MJX Odometry node started (cmd_vel mode)')

    def cmdvel_callback(self, msg):
        self.linear_vel  = msg.linear.x
        self.angular_vel = msg.angular.z

    def update_odometry(self):
        now = self.get_clock().now()
        dt  = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now

        linear_vel  = self.linear_vel
        angular_vel = self.angular_vel

        # Bicycle model integration (midpoint method)
        dtheta = angular_vel * dt
        dx = linear_vel * math.cos(self.theta + dtheta / 2.0) * dt
        dy = linear_vel * math.sin(self.theta + dtheta / 2.0) * dt

        self.x     += dx
        self.y     += dy
        self.theta  = math.atan2(
            math.sin(self.theta + dtheta),
            math.cos(self.theta + dtheta)
        )

        # Quaternion (2D — only qz and qw needed)
        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        # --- TF broadcast: odom → base_footprint ---
        tf_msg = TransformStamped()
        tf_msg.header.stamp    = now.to_msg()
        tf_msg.header.frame_id = 'odom'
        tf_msg.child_frame_id  = 'base_footprint'
        tf_msg.transform.translation.x = self.x
        tf_msg.transform.translation.y = self.y
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.x    = 0.0
        tf_msg.transform.rotation.y    = 0.0
        tf_msg.transform.rotation.z    = qz
        tf_msg.transform.rotation.w    = qw
        self.tf_broadcaster.sendTransform(tf_msg)

        # --- Odometry message ---
        odom = Odometry()
        odom.header.stamp    = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id  = 'base_footprint'

        odom.pose.pose.position.x    = self.x
        odom.pose.pose.position.y    = self.y
        odom.pose.pose.position.z    = 0.0
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        # Higher covariance = tell SLAM not to trust dead reckoning blindly
        odom.pose.covariance[0]  = 0.2   # x
        odom.pose.covariance[7]  = 0.2   # y
        odom.pose.covariance[35] = 0.4   # yaw (drifts most)

        odom.twist.twist.linear.x  = linear_vel
        odom.twist.twist.angular.z = angular_vel

        odom.twist.covariance[0]  = 0.2
        odom.twist.covariance[7]  = 0.2
        odom.twist.covariance[35] = 0.4

        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = MjxOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
