#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from moveit_msgs.msg import RobotState, PositionIKRequest
from geometry_msgs.msg import PoseStamped
from builtin_interfaces.msg import Duration
import time
import random
import copy

class MultiIKTest(Node):
    def __init__(self):
        super().__init__('multi_ik_test')
        self.get_logger().info("多解逆运动学测试节点启动 (多次调用 IK 服务)")

        # 创建服务客户端
        self.fk_client = self.create_client(GetPositionFK, '/compute_fk')
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        
        # 等待服务可用
        while not self.fk_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('等待 /compute_fk 服务...')
        while not self.ik_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('等待 /compute_ik 服务...')
        self.get_logger().info('已连接到 FK 和 IK 服务')

        # 关节配置
        self.joint_names = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
        self.link_names = ['link6']          # 末端连杆
        self.group_name = "arm"              # 规划组名

        # 六组测试关节角度 (弧度)
        self.test_joint_angles = [
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.5, -0.3, 0.8, -0.2, 0.4, 0.1],
            [1.0, -0.8, 1.2, 0.5, -0.6, 0.3],
            [-0.5, 0.6, -1.0, 0.7, -0.4, -0.2],
            [0.2, -0.4, 0.6, -0.8, 1.0, -0.5],
            [0.8, 0.3, -0.7, 1.2, -0.9, 0.4],
        ]

    def forward_kinematics(self, joint_angles):
        """正向运动学：返回末端位姿 (Pose)"""
        fk_req = GetPositionFK.Request()
        fk_req.header.frame_id = "base_link"
        fk_req.fk_link_names = self.link_names
        fk_req.robot_state.joint_state.name = self.joint_names
        fk_req.robot_state.joint_state.position = joint_angles
        future = self.fk_client.call_async(fk_req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None and future.result().error_code.val == future.result().error_code.SUCCESS:
            return future.result().pose_stamped[0].pose
        else:
            return None

    def inverse_kinematics(self, target_pose, seed_angles):
        """给定目标位姿和初始猜测，调用 IK 服务，返回解或 None"""
        ik_req = GetPositionIK.Request()
        ik_req.ik_request.group_name = self.group_name
        ik_req.ik_request.robot_state.joint_state.name = self.joint_names
        ik_req.ik_request.robot_state.joint_state.position = seed_angles
        ik_req.ik_request.avoid_collisions = True
        ik_req.ik_request.pose_stamped = PoseStamped()
        ik_req.ik_request.pose_stamped.header.frame_id = "base_link"
        ik_req.ik_request.pose_stamped.pose = target_pose
        ik_req.ik_request.timeout = Duration(sec=0, nanosec=500000000) # 较短超时以快速尝试
        
        future = self.ik_client.call_async(ik_req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
        if future.result() is not None and future.result().error_code.val == future.result().error_code.SUCCESS:
            return list(future.result().solution.joint_state.position)
        else:
            return None

    def get_all_ik_solutions(self, target_pose, num_attempts=20, tolerance=1e-3):
        """通过多次随机初始猜测收集所有不同的 IK 解"""
        solutions = []
        # 定义关节限位（根据你的 URDF 修改，这里给出示例范围）
        joint_limits = [
            (-1.57, 1.57),  # j1
            (-1.57, 1.57),  # j2
            (0.0, 3.14),    # j3
            (-1.57, 1.57),  # j4
            (-1.57, 1.57),  # j5
            (-3.14, 3.14),  # j6 (continuous)
        ]
        
        for attempt in range(num_attempts):
            # 生成随机初始猜测（在关节限位内均匀分布）
            seed = []
            for lim in joint_limits:
                seed.append(random.uniform(lim[0], lim[1]))
            # 也可添加基于已知解的扰动，这里简单随机
            ik_solution = self.inverse_kinematics(target_pose, seed)
            if ik_solution is None:
                continue
            # 检查是否已存在相似解（误差小于 tolerance）
            is_new = True
            for sol in solutions:
                diff = sum(abs(ik_solution[i] - sol[i]) for i in range(len(ik_solution)))
                if diff < tolerance:
                    is_new = False
                    break
            if is_new:
                solutions.append(ik_solution)
        return solutions

    def run_test(self):
        self.get_logger().info("========== 开始多解逆运动学测试 ==========")
        self.get_logger().info("注意：IK 服务默认只返回一个解，本节点通过多次随机初始猜测尝试获取多个解。")
        self.get_logger().info("可能无法穷尽所有解，但能展示不同收敛结果。")

        for i, target_angles in enumerate(self.test_joint_angles):
            self.get_logger().info(f"\n--- 测试组 {i+1} ---")
            self.get_logger().info(f"原始关节角度: {[round(angle, 3) for angle in target_angles]}")
            
            # 1. 正向运动学
            pose = self.forward_kinematics(target_angles)
            if pose is None:
                self.get_logger().error("正向运动学失败，跳过")
                continue
            self.get_logger().info(f"正向运动学末端位姿:")
            self.get_logger().info(f"  位置: x={pose.position.x:.4f}, y={pose.position.y:.4f}, z={pose.position.z:.4f}")
            self.get_logger().info(f"  姿态: x={pose.orientation.x:.4f}, y={pose.orientation.y:.4f}, z={pose.orientation.z:.4f}, w={pose.orientation.w:.4f}")
            
            # 2. 多次 IK 求解
            solutions = self.get_all_ik_solutions(pose, num_attempts=30)
            if not solutions:
                self.get_logger().warn("未找到任何逆解")
                continue
            
            self.get_logger().info(f"找到 {len(solutions)} 个不同的逆解:")
            for idx, sol in enumerate(solutions):
                self.get_logger().info(f"  解 {idx+1}: {[round(angle, 3) for angle in sol]}")
                # 可选：计算与原始角度的误差
                if i == 5:  # 对第6组输出误差
                    err = [abs(target_angles[j] - sol[j]) for j in range(len(target_angles))]
                    self.get_logger().info(f"       与原始角度误差: {[round(e, 3) for e in err]}")
            
            time.sleep(0.5)

        self.get_logger().info("========== 测试完成 ==========")

def main(args=None):
    rclpy.init(args=args)
    node = MultiIKTest()
    node.run_test()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
