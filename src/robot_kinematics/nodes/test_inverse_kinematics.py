#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
import numpy as np

class PosePublisher(Node):
    def __init__(self):
        super().__init__('pose_publisher')
        self.publisher = self.create_publisher(Pose, 'target_pose', 10)
        self.timer = self.create_timer(3.0, self.publish_pose)
        self.get_logger().info("位姿发布节点已启动")
        
        # 测试位姿列表
        self.test_poses = [
            {'position': {'x': 0.5, 'y': 0.0, 'z': 0.5}, 'orientation': {'w': 1.0}},
            {'position': {'x': 0.4, 'y': 0.2, 'z': 0.6}, 'orientation': {'w': 0.707, 'x': 0.0, 'y': 0.707, 'z': 0.0}},
            {'position': {'x': 0.3, 'y': -0.3, 'z': 0.7}, 'orientation': {'w': 0.5, 'x': 0.5, 'y': 0.5, 'z': 0.5}}
        ]
        self.current_pose = 0
        
    def publish_pose(self):
        pose = Pose()
        data = self.test_poses[self.current_pose]
        
        # 设置位置
        pose.position.x = data['position']['x']
        pose.position.y = data['position']['y']
        pose.position.z = data['position']['z']
        
        # 设置方向
        pose.orientation.w = data['orientation']['w']
        pose.orientation.x = data['orientation'].get('x', 0.0)
        pose.orientation.y = data['orientation'].get('y', 0.0)
        pose.orientation.z = data['orientation'].get('z', 0.0)
        
        self.publisher.publish(pose)
        self.get_logger().info(f"发布位姿 #{self.current_pose+1}: "
                              f"[{pose.position.x:.3f}, {pose.position.y:.3f}, {pose.position.z:.3f}]")
        
        # 更新到下一位姿
        self.current_pose = (self.current_pose + 1) % len(self.test_poses)

def main(args=None):
    rclpy.init(args=args)
    node = PosePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()