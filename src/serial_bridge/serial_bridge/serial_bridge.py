#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
import serial
import time

class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge')
        self.ser = serial.Serial('/dev/ttyACM0', 115200, timeout=0.1)
        time.sleep(2)
        self.subscription = self.create_subscription(
            Int32MultiArray, '/sopmst', self.callback, 10)
        self.get_logger().info('Serial bridge started')

    def callback(self, msg):
        if len(msg.data) < 2:
            return
        steer    = max(-50, min(50, int(msg.data[0])))
        throttle = max(-50, min(50, int(msg.data[1])))
        try:
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            self.ser.write(f'{steer},{throttle}\n'.encode())
            self.get_logger().info(f'Sent: {steer},{throttle}')
        except serial.SerialException as e:
            self.get_logger().error(f'Serial write failed: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = SerialBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
