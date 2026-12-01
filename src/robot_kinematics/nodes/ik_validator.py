#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import Pose
from robot_kinematics.srv import ComputeFK
from std_msgs.msg import Float64MultiArray

class IKValidator(Node):
    def __init__(self):
        super().__init__('ik_validator')
        
        # 订阅计算出的关节角度
        self.subscription = self.create_subscription(
            Float64MultiArray,
            'target_joint_angles_array',
            self.angles_callback,
            10)
        
        # 创建正向运动学服务客户端
        self.fk_client = self.create_client(ComputeFK, 'compute_forward_kinematics')
        
        # 存储原始位姿和目标位姿
        self.target_pose = None
        self.tolerance = 0.01  # 位置容差 (米)
        self.angular_tolerance = 0.1  # 角度容差 (弧度)
        
        # 初始化时设置一个默认目标位姿
        self.set_default_target_pose()
        
        self.get_logger().info("逆运动学验证节点已启动")

    def set_default_target_pose(self):
        """设置默认目标位姿"""
        pose = Pose()
        pose.position.x = 1.0
        pose.position.y = 0.5
        pose.position.z = 0.3
        pose.orientation.w = 1.0  # 无旋转
        self.target_pose = pose
        self.get_logger().info("已设置默认目标位姿")

    def set_target_pose(self, pose):
        """设置目标位姿"""
        self.target_pose = pose
        self.get_logger().info("已更新目标位姿")

    # 其余方法保持不变...
    # angles_callback和fk_response_callback保持不变

def main(args=None):
    rclpy.init(args=args)
    node = IKValidator()
    
    # 可以在这里设置自定义目标位姿
    custom_pose = Pose()
    custom_pose.position.x = 0.8
    custom_pose.position.y = 0.6
    custom_pose.position.z = 0.4
    custom_pose.orientation.w = 0.707
    custom_pose.orientation.x = 0.0
    custom_pose.orientation.y = 0.707
    custom_pose.orientation.z = 0.0
    node.set_target_pose(custom_pose)
    
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
