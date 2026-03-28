#!/usr/bin/env python3
"""
twist_bridge.py
Converts Nav2 geometry_msgs/Twist → "steer,throttle\n" serial to Arduino.
Subscribes : /cmd_vel
Writes     : /dev/ttyACM0 @ 115200 baud
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial
import time

MAX_LINEAR  = 1.0
MAX_ANGULAR = 1.5
OUTPUT_MAX  = 50
SERIAL_PORT = '/dev/ttyACM0'
BAUD_RATE   = 115200
TIMEOUT_SEC = 0.5

class TwistBridge(Node):
    def __init__(self):
        super().__init__('twist_bridge')
        try:
            self.ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
            time.sleep(2)
            self.get_logger().info(f'Serial opened at {BAUD_RATE} baud')
        except serial.SerialException as e:
            self.get_logger().error(f'Failed to open serial: {e}')
            raise

        self.subscription = self.create_subscription(
            Twist, '/cmd_vel', self.twist_callback, 10)
        self.last_cmd_time = self.get_clock().now()
        self.last_steer    = 0
        self.last_throttle = 0
        self.create_timer(0.1, self.failsafe_check)
        self.get_logger().info('Twist bridge started')

    def twist_callback(self, msg):
        self.last_cmd_time = self.get_clock().now()
        throttle = int((msg.linear.x  / MAX_LINEAR)  * OUTPUT_MAX)
        steer    = int(-(msg.angular.z / MAX_ANGULAR) * OUTPUT_MAX)
        throttle = max(-OUTPUT_MAX, min(OUTPUT_MAX, throttle))
        steer    = max(-OUTPUT_MAX, min(OUTPUT_MAX, steer))
        self.send_command(steer, throttle)

    def failsafe_check(self):
        elapsed = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if elapsed > TIMEOUT_SEC:
            self.send_command(0, 0)

    def send_command(self, steer, throttle):
        try:
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            self.ser.write(f'{steer},{throttle}\n'.encode())
            self.last_steer    = steer
            self.last_throttle = throttle
        except serial.SerialException as e:
            self.get_logger().error(f'Serial write failed: {e}')

    def destroy_node(self):
        self.send_command(0, 0)
        time.sleep(0.1)
        if self.ser.is_open:
            self.ser.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = TwistBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
