#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import sys
import tty
import termios

class MotorTestNode(Node):
    def __init__(self):
        super().__init__('motor_test_node')
        self.publisher = self.create_publisher(
            Float64MultiArray, 
            '/forward_position_controller/commands', 
            10
        )
        self.get_logger().info('Motor test node started')
        self.get_logger().info('Commands:')
        self.get_logger().info('  1-5 : Select motor 1-5')
        self.get_logger().info('  +   : Increase position by 0.1 rad')
        self.get_logger().info('  -   : Decrease position by 0.1 rad')
        self.get_logger().info('  r   : Reset to 0')
        self.get_logger().info('  q   : Quit')
        
        # 当前目标位置（弧度）
        self.positions = [0.0, 0.0, 0.0, 0.0, 0.0]
        self.selected_motor = 1  # 默认选择电机1
        
    def publish_positions(self):
        msg = Float64MultiArray()
        msg.data = self.positions
        self.publisher.publish(msg)
        self.get_logger().info(f'Motor1:{self.positions[0]:.2f} M2:{self.positions[1]:.2f} M3:{self.positions[2]:.2f} M4:{self.positions[3]:.2f} M5:{self.positions[4]:.2f}')
    
    def run(self):
        # 设置终端为非缓冲模式
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            while rclpy.ok():
                ch = sys.stdin.read(1)
                if ch == 'q':
                    break
                elif ch in ['1', '2', '3', '4', '5']:
                    self.selected_motor = int(ch)
                    self.get_logger().info(f'Selected motor {self.selected_motor}')
                elif ch == '+':
                    idx = self.selected_motor - 1
                    self.positions[idx] += 0.1
                    self.publish_positions()
                elif ch == '-':
                    idx = self.selected_motor - 1
                    self.positions[idx] -= 0.1
                    self.publish_positions()
                elif ch == 'r':
                    self.positions = [0.0, 0.0, 0.0, 0.0, 0.0]
                    self.publish_positions()
                # 忽略其他按键
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

def main(args=None):
    rclpy.init(args=args)
    node = MotorTestNode()
    node.run()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
