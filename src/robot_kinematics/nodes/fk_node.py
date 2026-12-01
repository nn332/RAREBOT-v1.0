#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from robot_kinematics.msg import FKSolution, FKSolutionArray
from moveit_ros_planning_interface import RobotModelLoader
import numpy as np

class FKNode(Node):
    def __init__(self):
        super().__init__('fk_node')

        # 加载机器人模型（通过参数 robot_description）
        self.robot_model_loader = RobotModelLoader('robot_description')
        self.kinematic_model = self.robot_model_loader.getModel()
        if not self.kinematic_model:
            self.get_logger().error("无法加载机器人模型")
            return

        # 获取运动组（请根据你的 SRDF 中的组名修改，默认为 "arm"）
        try:
            self.joint_model_group = self.kinematic_model.getJointModelGroup('arm')
        except RuntimeError:
            self.get_logger().error("运动组 'arm' 不存在，请检查 URDF/SRDF")
            return

        # 发布者
        self.publisher = self.create_publisher(FKSolutionArray, 'fk_solutions', 10)

        # 定义六组测试关节角度（单位：弧度，请按实际限位修改）
        self.test_joint_angles = [
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.5, -0.5, 0.3, 0.2, -0.3, 0.4],
            [-0.5, 0.5, -0.3, -0.2, 0.3, -0.4],
            [1.0, 0.0, 0.8, 0.5, -0.7, 0.9],
            [-1.0, 0.0, -0.8, -0.5, 0.7, -0.9],
            [0.2, 0.8, -0.4, 0.6, 0.1, -0.2]
        ]

        # 获取关节名称（应与 URDF 中 j1..j6 一致）
        self.joint_names = self.joint_model_group.getVariableNames()
        self.get_logger().info(f"运动组关节: {self.joint_names}")

        # 末端连杆名称（请根据 URDF 修改，常见为 tool0 或 link_6）
        self.ee_link_name = "tool0"

        # 计算并发布
        self.compute_and_publish()

    def compute_and_publish(self):
        fk_array = FKSolutionArray()
        fk_array.header.stamp = self.get_clock().now().to_msg()
        fk_array.header.frame_id = self.kinematic_model.getModelFrame()

        from moveit_ros_planning_interface import RobotState
        robot_state = RobotState(self.kinematic_model)

        for angles in self.test_joint_angles:
            if len(angles) != len(self.joint_names):
                self.get_logger().error(f"关节角度数量不匹配: 期望 {len(self.joint_names)}，实际 {len(angles)}")
                continue

            # 设置关节值
            robot_state.setJointGroupPositions(self.joint_model_group, angles)
            robot_state.update()

            # 获取末端位姿
            ee_pose = robot_state.getGlobalLinkTransform(self.ee_link_name)
            trans = ee_pose.translation()
            rot = ee_pose.rotation()
            quat = self.rotation_matrix_to_quaternion(rot)

            pose_msg = Pose()
            pose_msg.position.x = trans[0]
            pose_msg.position.y = trans[1]
            pose_msg.position.z = trans[2]
            pose_msg.orientation.x = quat[0]
            pose_msg.orientation.y = quat[1]
            pose_msg.orientation.z = quat[2]
            pose_msg.orientation.w = quat[3]

            sol = FKSolution()
            sol.joint_angles = angles
            sol.pose = pose_msg
            fk_array.solutions.append(sol)

            self.get_logger().info(
                f"关节: {[round(a, 3) for a in angles]} -> 位置: ({trans[0]:.3f}, {trans[1]:.3f}, {trans[2]:.3f})"
            )

        self.publisher.publish(fk_array)
        self.get_logger().info(f"已发布 {len(fk_array.solutions)} 组正运动学解")

    @staticmethod
    def rotation_matrix_to_quaternion(R):
        """将 numpy 3x3 旋转矩阵转换为四元数 [x, y, z, w]"""
        import math
        trace = R[0,0] + R[1,1] + R[2,2]
        if trace > 0:
            s = 0.5 / math.sqrt(trace + 1.0)
            w = 0.25 / s
            x = (R[2,1] - R[1,2]) * s
            y = (R[0,2] - R[2,0]) * s
            z = (R[1,0] - R[0,1]) * s
        else:
            if R[0,0] > R[1,1] and R[0,0] > R[2,2]:
                s = 2.0 * math.sqrt(1.0 + R[0,0] - R[1,1] - R[2,2])
                w = (R[2,1] - R[1,2]) / s
                x = 0.25 * s
                y = (R[0,1] + R[1,0]) / s
                z = (R[0,2] + R[2,0]) / s
            elif R[1,1] > R[2,2]:
                s = 2.0 * math.sqrt(1.0 + R[1,1] - R[0,0] - R[2,2])
                w = (R[0,2] - R[2,0]) / s
                x = (R[0,1] + R[1,0]) / s
                y = 0.25 * s
                z = (R[1,2] + R[2,1]) / s
            else:
                s = 2.0 * math.sqrt(1.0 + R[2,2] - R[0,0] - R[1,1])
                w = (R[1,0] - R[0,1]) / s
                x = (R[0,2] + R[2,0]) / s
                y = (R[1,2] + R[2,1]) / s
                z = 0.25 * s
        return [x, y, z, w]

def main(args=None):
    rclpy.init(args=args)
    node = FKNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
