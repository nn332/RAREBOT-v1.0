#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
import numpy as np
import os
import sys

# 添加路径以确保能找到模块
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'install', 'robot_kinematics', 'lib', 'python3.10', 'site-packages'))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from robot_kinematics.srv import ComputeFK, ComputeIK
from forward_kinematics import ForwardKinematicsSolver
from inverse_kinematics import InverseKinematicsSolver

from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState

class KinematicsServer(Node):
    def __init__(self):
        super().__init__('kinematics_server')
        
        self.get_logger().info("正在启动运动学服务...")
        
        # 机器人参数配置
        self.robot_params = {
            'a1': 0.35,     # 基座到第一关节的X偏移
            'a2': 0.85,     # 第二关节的X偏移
            'a3': 0.158,    # 第三关节的X偏移
            'd4': 0.796,    # 第四关节的Z偏移
        }
        
        # 使用可重入回调组允许并发服务调用
        cb_group = ReentrantCallbackGroup()
        
        # 初始化正解求解器
        try:
            self.fk_solver = ForwardKinematicsSolver()
            self.get_logger().info("正解求解器已初始化")
        except Exception as e:
            self.get_logger().error(f"正解求解器初始化失败: {str(e)}")
            raise
        
        # 初始化逆解求解器
        try:
            self.ik_solver = InverseKinematicsSolver(self.robot_params)
            self.get_logger().info("逆解求解器已初始化")
        except Exception as e:
            self.get_logger().error(f"逆解求解器初始化失败: {str(e)}")
            raise
        
        # 创建服务
        self.fk_service = self.create_service(
            ComputeFK, 
            'compute_forward_kinematics',
            self.fk_callback,
            callback_group=cb_group)
        self.get_logger().info("正解服务已创建: /compute_forward_kinematics")
            
        self.ik_service = self.create_service(
            ComputeIK, 
            'compute_inverse_kinematics',
            self.ik_callback,
            callback_group=cb_group)
        self.get_logger().info("逆解服务已创建: /compute_inverse_kinematics")
        
        self.get_logger().info(f"运动学服务已启动: 需要 {self.fk_solver.num_active_joints} 个活动关节")
    
    def fk_callback(self, request, response):
        """正解服务回调函数"""
        self.get_logger().info(f"收到正解请求: {len(request.joint_angles)} 个关节角度")
        
        try:
            # 检查关节角度数量
            if len(request.joint_angles) < self.fk_solver.num_active_joints:
                error_msg = f"收到 {len(request.joint_angles)} 个关节角度，但需要 {self.fk_solver.num_active_joints} 个"
                self.get_logger().error(error_msg)
                response.success = False
                return response
            
            # 计算正向运动学
            T = self.fk_solver.compute(request.joint_angles)
            position, orientation = self.fk_solver.transform_to_pose(T)
            
            # 创建响应
            response.end_effector_pose = Pose()
            response.end_effector_pose.position.x = position[0]
            response.end_effector_pose.position.y = position[1]
            response.end_effector_pose.position.z = position[2]
            response.end_effector_pose.orientation.x = orientation[0]
            response.end_effector_pose.orientation.y = orientation[1]
            response.end_effector_pose.orientation.z = orientation[2]
            response.end_effector_pose.orientation.w = orientation[3]
            response.success = True
            
            self.get_logger().info(
                f"正解计算成功: "
                f"位置: [{position[0]:.4f}, {position[1]:.4f}, {position[2]:.4f}]"
            )
        except Exception as e:
            self.get_logger().error(f"正解计算错误: {str(e)}")
            response.success = False
        
        return response
    
    def ik_callback(self, request, response):
        """逆解服务回调函数"""
        self.get_logger().info("收到逆解请求")
        
        try:
            # 转换位姿为变换矩阵
            T = self.pose_to_matrix(request.target_pose)
            
            # 检查种子状态
            if not request.seed_state.position:
                self.get_logger().warn("未提供种子状态，将使用默认种子")
                seed_state = self.ik_solver.last_joint_positions
            else:
                seed_state = np.array(request.seed_state.position[:6])
            
            # 计算逆解
            all_solutions = self.ik_solver.compute(T)
            
            if all_solutions:
                # 选择最优解
                best_solution = self.ik_solver.select_best_solution(all_solutions, seed_state)
                
                if best_solution is not None:
                    # 更新上一次关节角度
                    self.ik_solver.last_joint_positions = np.array(best_solution)
                    
                    # 设置响应
                    response.solution = JointState()
                    response.solution.position = best_solution
                    response.success = True
                    
                    self.get_logger().info("逆解计算成功")
                    return response
            
            # 如果没有有效解
            self.get_logger().warn("无法找到有效的逆解")
            response.success = False
        
        except Exception as e:
            self.get_logger().error(f"逆解计算错误: {str(e)}")
            response.success = False
        
        return response

    def pose_to_matrix(self, pose):
        """将位姿消息转换为齐次变换矩阵"""
        T = np.eye(4)
        
        # 位置
        T[0, 3] = pose.position.x
        T[1, 3] = pose.position.y
        T[2, 3] = pose.position.z
        
        # 方向（四元数转换为旋转矩阵）
        qx, qy, qz, qw = pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w
        
        # 计算旋转矩阵
        T[0, 0] = 1 - 2*qy**2 - 2*qz**2
        T[0, 1] = 2*qx*qy - 2*qz*qw
        T[0, 2] = 2*qx*qz + 2*qy*qw
        
        T[1, 0] = 2*qx*qy + 2*qz*qw
        T[1, 1] = 1 - 2*qx**2 - 2*qz**2
        T[1, 2] = 2*qy*qz - 2*qx*qw
        
        T[2, 0] = 2*qx*qz - 2*qy*qw
        T[2, 1] = 2*qy*qz + 2*qx*qw
        T[2, 2] = 1 - 2*qx**2 - 2*qy**2
        
        return T

def main(args=None):
    rclpy.init(args=args)
    
    try:
        server = KinematicsServer()
        
        # 使用多线程执行器处理并发服务
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(server)
        
        try:
            # 输出节点信息
            server.get_logger().info("开始旋转运动学服务节点...")
            executor.spin()
        finally:
            executor.shutdown()
            server.destroy_node()
            
    except Exception as e:
        # 捕获初始化错误
        rclpy.get_logger().fatal(f"启动失败: {str(e)}")
        rclpy.shutdown()
        sys.exit(1)

if __name__ == '__main__':
    main()