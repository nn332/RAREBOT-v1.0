#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
from std_msgs.msg import Float64MultiArray
from robot_kinematics.srv import ComputeFK

class IKSolutionTester(Node):
    def __init__(self):
        super().__init__('ik_solution_tester')
        
        # 订阅所有逆运动学解
        self.subscription = self.create_subscription(
            Float64MultiArray,
            'all_ik_solutions',
            self.solutions_callback,
            10)
        
        # 创建正向运动学服务客户端
        self.fk_client = self.create_client(ComputeFK, 'compute_forward_kinematics')
        while not self.fk_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('正向运动学服务不可用，等待中...')
        
        self.target_pose = None  # 存储目标位姿
        self.tolerance = 0.01  # 位置容差 (米)
        
        self.get_logger().info("逆运动学解测试节点已启动")

    def set_target_pose(self, pose):
        """设置目标位姿"""
        self.target_pose = pose

    def solutions_callback(self, msg):
        """所有解回调函数"""
        if self.target_pose is None:
            self.get_logger().warn("尚未设置目标位姿")
            return
        
        # 解析所有解 (假设每个解有6个关节角度)
        num_joints = 6
        solutions = []
        num_solutions = len(msg.data) // num_joints
        for i in range(num_solutions):
            start_index = i * num_joints
            solution = msg.data[start_index:start_index + num_joints]
            solutions.append(solution)
        
        self.get_logger().info(f"收到 {len(solutions)} 组解，开始验证...")
        
        valid_solutions = 0
        for i, solution in enumerate(solutions):
            # 调用正向运动学服务
            request = ComputeFK.Request()
            request.joint_angles = solution
            
            future = self.fk_client.call_async(request)
            future.add_done_callback(lambda future, sol_idx=i: self.fk_response_callback(future, sol_idx))
    
    def fk_response_callback(self, future, solution_index):
        """正向运动学服务响应回调"""
        try:
            response = future.result()
            if not response.success:
                self.get_logger().error(f"解 {solution_index+1} 的正向运动学计算失败")
                return
            
            # 获取计算出的位姿
            calc_pose = response.end_effector_pose
            target = self.target_pose
            
            # 位置误差
            pos_error = np.sqrt(
                (calc_pose.position.x - target.position.x)**2 +
                (calc_pose.position.y - target.position.y)**2 +
                (calc_pose.position.z - target.position.z)**2
            )
            
            # 方向误差（使用四元数点积）
            dot_product = (
                calc_pose.orientation.w * target.orientation.w +
                calc_pose.orientation.x * target.orientation.x +
                calc_pose.orientation.y * target.orientation.y +
                calc_pose.orientation.z * target.orientation.z
            )
            # 角度误差 (弧度)
            angular_error = 2 * np.arccos(min(1.0, abs(dot_product)))
            
            if pos_error < self.tolerance:
                self.get_logger().info(
                    f"解 {solution_index+1} 验证通过! "
                    f"位置误差: {pos_error:.4f}m, 角度误差: {angular_error:.4f}rad"
                )
            else:
                self.get_logger().warn(
                    f"解 {solution_index+1} 验证失败! "
                    f"位置误差: {pos_error:.4f}m (容差: {self.tolerance})"
                )
                
        except Exception as e:
            self.get_logger().error(f"服务调用错误: {str(e)}")

def main(args=None):
    rclpy.init(args=args)
    node = IKSolutionTester()
    
    # 设置目标位姿（这里需要从外部获取）
    # node.set_target_pose(pose)
    
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()