#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Int32MultiArray

class MappingNode(Node):
    def __init__(self):
        super().__init__('mapping_node')
        self.publisher_ = self.create_publisher(Int32MultiArray, '/sopmst', 10)
        self.subscription = self.create_subscription(Joy, '/joy', self.joy_callback, 10)
        self.motor_data = Int32MultiArray()
        self.motor_data.data = [0, 0]
        self.create_timer(0.2, self.heartbeat)
        self.get_logger().info('sop_mapper started')

    def joy_callback(self, msg):
        steer    = int(-msg.axes[0] * 50)
        throttle = int( msg.axes[4] * 50)
        if abs(steer)    < 3: steer    = 0
        if abs(throttle) < 3: throttle = 0
        steer    = max(-50, min(50, steer))
        throttle = max(-50, min(50, throttle))
        if steer == self.motor_data.data[0] and throttle == self.motor_data.data[1]:
            return
        self.motor_data.data[0] = steer
        self.motor_data.data[1] = throttle
        self.publisher_.publish(self.motor_data)
        self.get_logger().info(f'Steer: {steer}  Throttle: {throttle}')

    def heartbeat(self):
        self.publisher_.publish(self.motor_data)

def main(args=None):
    rclpy.init(args=args)
    node = MappingNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
