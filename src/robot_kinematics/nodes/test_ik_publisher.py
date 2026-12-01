#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
import numpy as np
import math

class TestIKPublisher(Node):
    def __init__(self):
        super().__init__('test_ik_publisher')
        
        # 创建发布者 - 发布测试位姿
        self.pose_publisher = self.create_publisher(
            Pose,
            'target_pose',
            10)
        
        # 创建定时器 - 定期发布测试位姿
        self.timer = self.create_timer(5.0, self.publish_test_pose)
        
        self.test_count = 0
        self.get_logger().info("逆运动学测试节点已启动")

    def publish_test_pose(self):
        """发布测试位姿"""
        pose = Pose()
        
        # 生成不同的测试位姿
        if self.test_count == 0:
            # 位姿1：简单位置
            pose.position.x = 1.358
            pose.position.y = 0.0
            pose.position.z = -0.796
            #pose.orientation.w = 0.0
            self.get_logger().info("发布测试位姿 #1: 简单位置")
            
        elif self.test_count == 1:
            # 位姿2：不同方向
            pose.position.x = -0.039
            pose.position.y = -0.054
            pose.position.z = -0.064
            pose.orientation.w = 0.303
            pose.orientation.x = -0.599
            pose.orientation.y = 0.348
            pose.orientation.z = 0.654
            self.get_logger().info("发布测试位姿 #2: 不同方向")
            
        elif self.test_count == 2:
            # 位姿3：复杂方向
            pose.position.x = 0.3
            pose.position.y = 0.6
            pose.position.z = -0.5
            pose.orientation.w = 1.0
            pose.orientation.x = 0.0
            pose.orientation.y = 0.0
            pose.orientation.z = 0.0
            self.get_logger().info("发布测试位姿 #3: 复杂方向")
        
        elif self.test_count == 3:
            # 位姿4：边界位置
            pose.position.x = 0.0
            pose.position.y = 1.146
            pose.position.z = 1.008
            #pose.orientation.w = 1.0
            self.get_logger().info("发布测试位姿 #4: 边界位置")
        
        elif self.test_count == 4:
            # 位姿5：奇异点附近
            pose.position.x = 0.35
            pose.position.y = 0.0
            pose.position.z = 0.796
            pose.orientation.w = 1.0
            self.get_logger().info("发布测试位姿 #5: 奇异点附近")
        
        self.pose_publisher.publish(pose)
        self.test_count += 1
        
        # 重置计数器
        if self.test_count > 4:
            self.test_count = 0

def main(args=None):
    rclpy.init(args=args)
    node = TestIKPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
