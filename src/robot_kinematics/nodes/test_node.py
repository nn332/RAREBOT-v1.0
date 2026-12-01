#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
import numpy as np

class TestNode(Node):
    def __init__(self):
        super().__init__('test_node')
        
        # 订阅测试关节角度
        self.subscription = self.create_subscription(
            Float64MultiArray,
            'test_joint_angles',
            self.test_angles_callback,
            10)
        
        # 创建发布者 - 发布关节状态
        self.publisher = self.create_publisher(
            JointState,
            'joint_states',
            10)
        
        self.get_logger().info("测试节点已启动")

    def test_angles_callback(self, msg):
        """测试关节角度回调函数"""
        if len(msg.data) > 0:
            # 创建JointState消息
            joint_msg = JointState()
            joint_msg.header.stamp = self.get_clock().now().to_msg()
            joint_msg.name = [f'joint{i+1}' for i in range(len(msg.data))]
            joint_msg.position = msg.data
            
            # 发布关节状态
            self.publisher.publish(joint_msg)
            self.get_logger().info(f"发布关节状态: {np.round(msg.data, 3)}")

def main(args=None):
    rclpy.init(args=args)
    node = TestNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
