#!/usr/bin/env python3
"""
mjx_odometry.py
Dead reckoning odometry from /sopmst throttle and steer commands.
Subscribes : /sopmst  (std_msgs/Int32MultiArray)
Publishes  : /odom    (nav_msgs/Odometry)
Broadcasts : odom → base_footprint TF
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import math

MAX_SPEED_MS    = 1.5
WHEELBASE       = 0.235
MAX_STEER_ANGLE = 0.45
DEADZONE        = 3

class MjxOdometry(Node):
    def __init__(self):
        super().__init__('mjx_odometry')
        self.x     = 0.0
        self.y     = 0.0
        self.theta = 0.0
        self.last_time         = self.get_clock().now()
        self.current_steer    = 0
        self.current_throttle = 0

        self.odom_pub       = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Int32MultiArray, '/sopmst', self.sopmst_callback, 10)
        self.create_timer(0.02, self.update_odometry)
        self.get_logger().info('Odometry node started')

    def sopmst_callback(self, msg):
        if len(msg.data) < 2:
            return
        self.current_steer    = msg.data[0]
        self.current_throttle = msg.data[1]

    def update_odometry(self):
        now = self.get_clock().now()
        dt  = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now

        throttle = self.current_throttle if abs(self.current_throttle) >= DEADZONE else 0
        steer    = self.current_steer    if abs(self.current_steer)    >= DEADZONE else 0

        linear_vel  = (throttle / 50.0) * MAX_SPEED_MS
        steer_angle = -(steer   / 50.0) * MAX_STEER_ANGLE

        if abs(steer_angle) < 0.001:
            angular_vel = 0.0
            dx     = linear_vel * math.cos(self.theta) * dt
            dy     = linear_vel * math.sin(self.theta) * dt
            dtheta = 0.0
        else:
            angular_vel = (linear_vel * math.tan(steer_angle)) / WHEELBASE
            dtheta = angular_vel * dt
            dx = linear_vel * math.cos(self.theta + dtheta / 2) * dt
            dy = linear_vel * math.sin(self.theta + dtheta / 2) * dt

        self.x     += dx
        self.y     += dy
        self.theta  = math.atan2(math.sin(self.theta + dtheta),
                                  math.cos(self.theta + dtheta))

        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        # TF broadcast
        tf_msg = TransformStamped()
        tf_msg.header.stamp    = now.to_msg()
        tf_msg.header.frame_id = 'odom'
        tf_msg.child_frame_id  = 'base_footprint'
        tf_msg.transform.translation.x = self.x
        tf_msg.transform.translation.y = self.y
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.z    = qz
        tf_msg.transform.rotation.w    = qw
        self.tf_broadcaster.sendTransform(tf_msg)

        # Odometry message
        odom = Odometry()
        odom.header.stamp    = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id  = 'base_footprint'
        odom.pose.pose.position.x    = self.x
        odom.pose.pose.position.y    = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.pose.covariance[0]  = 0.1
        odom.pose.covariance[7]  = 0.1
        odom.pose.covariance[35] = 0.2
        odom.twist.twist.linear.x  = linear_vel
        odom.twist.twist.angular.z = angular_vel
        odom.twist.covariance[0]  = 0.1
        odom.twist.covariance[7]  = 0.1
        odom.twist.covariance[35] = 0.2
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
