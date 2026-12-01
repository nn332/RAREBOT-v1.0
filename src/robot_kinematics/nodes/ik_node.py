#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from robot_kinematics.msg import FKSolutionArray
from moveit_ros_planning_interface import RobotModelLoader
from geometry_msgs.msg import Pose
import numpy as np

class IKNode(Node):
    def __init__(self):
        super().__init__('ik_node')

        # 加载机器人模型
        self.robot_model_loader = RobotModelLoader('robot_description')
        self.kinematic_model = self.robot_model_loader.getModel()
        if not self.kinematic_model:
            self.get_logger().error("无法加载机器人模型")
            return

        # 运动组
        try:
            self.joint_model_group = self.kinematic_model.getJointModelGroup('arm')
        except RuntimeError:
            self.get_logger().error("运动组 'arm' 不存在")
            return

        # 获取关节限位信息
        self.joint_names = self.joint_model_group.getVariableNames()
        self.lower_limits = self.joint_model_group.getVariableLimitsLower()
        self.upper_limits = self.joint_model_group.getVariableLimitsUpper()
        self.get_logger().info(f"关节: {self.joint_names}")
        self.get_logger().info(f"下限: {self.lower_limits}")
        self.get_logger().info(f"上限: {self.upper_limits}")

        # IK 求解器
        self.ik_solver = self.joint_model_group.getSolverInstance()
        if not self.ik_solver:
            self.get_logger().error("无法获取 IK 求解器实例")
            return

        # 订阅 FK 解
        self.subscription = self.create_subscription(
            FKSolutionArray,
            'fk_solutions',
            self.fk_callback,
            10
        )

        self.ee_link_name = "tool0"

    def fk_callback(self, msg: FKSolutionArray):
        self.get_logger().info(f"收到 {len(msg.solutions)} 组正解")

        for idx, fk_sol in enumerate(msg.solutions):
            self.get_logger().info(f"处理第 {idx+1} 个位姿")
            pose = fk_sol.pose

            # 调用 IK 求解器获取所有可行解
            solutions = self.get_all_ik_solutions(pose)

            # 过滤在关节限位内的解
            valid_solutions = []
            for sol in solutions:
                if self.check_joint_limits(sol):
                    valid_solutions.append(sol)

            if valid_solutions:
                self.get_logger().info(f"  找到 {len(valid_solutions)} 组有效逆解:")
                for i, sol in enumerate(valid_solutions):
                    angles_str = ', '.join([f"{a:.3f}" for a in sol])
                    self.get_logger().info(f"    解{i+1}: [{angles_str}]")
            else:
                self.get_logger().warn(f"  未找到有效逆解")

    def get_all_ik_solutions(self, pose: Pose):
        """
        通过多次调用 getPositionIK 并扰动种子状态来收集多解。
        若你的 IK 求解器支持 searchPositionIK，可直接使用它返回多个解。
        这里提供基于种子轮询的通用方法。
        """
        solutions = []

        # 转换为 Eigen 格式（通过 geometry_msgs 直接传递，求解器接受 Pose）
        # 准备查询选项
        from moveit_msgs.msg import MoveItErrorCodes
        from kinematics_msgs.srv import GetPositionIK

        # 由于 moveit_ros_planning_interface 的 Python 绑定在 Humble 中较有限，
        # 这里使用 getPositionIK 的简化调用方式。
        # 具体实现：我们需要生成一组种子角度，调用求解器。
        num_seeds = 20  # 尝试的种子数量
        joint_count = len(self.joint_names)

        for i in range(num_seeds):
            # 生成随机种子（在限位范围内均匀采样）
            seed = np.random.uniform(self.lower_limits, self.upper_limits).tolist()

            # 调用求解器
            result = self.ik_solver.getPositionIK(
                [pose],
                seed,
                0.005,  # timeout
                [0.0] * joint_count,  # consistency_limits（可选）
                MoveItErrorCodes()
            )

            if result.error_code.val == MoveItErrorCodes.SUCCESS:
                # 将解添加到列表（去重逻辑可自行添加）
                solutions.append(result.solution.joint_state.position[:joint_count])

        # 简单去重（基于四舍五入到小数点后4位）
        unique_solutions = []
        tolerance = 1e-3
        for sol in solutions:
            if not any(np.allclose(sol, us, atol=tolerance) for us in unique_solutions):
                unique_solutions.append(sol)

        return unique_solutions

    def check_joint_limits(self, angles):
        """检查关节角度是否在限位内（带微小容差）"""
        if len(angles) != len(self.lower_limits):
            return False
        for a, low, high in zip(angles, self.lower_limits, self.upper_limits):
            if a < low - 1e-5 or a > high + 1e-5:
                return False
        return True

def main(args=None):
    rclpy.init(args=args)
    node = IKNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
