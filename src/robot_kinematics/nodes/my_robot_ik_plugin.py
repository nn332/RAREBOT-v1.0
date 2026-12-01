#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import Pose
from moveit.kinematics import KinematicsBase
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetPositionIK, GetPositionFK
from sensor_msgs.msg import JointState
from tf_transformations import euler_from_quaternion, quaternion_from_euler

# 导入您的算法
from . import ik_new
from . import forward_kinematics

class MyRobotIKPlugin(KinematicsBase):
    def __init__(self):
        super().__init__("my_robot_ik_plugin")
        self.logger = None
        self.joint_names = []
        self.limits = []
        self.max_solutions = 8
        
        # 调试信息计数器
        self.ik_counter = 0
        self.fk_counter = 0
        
        # 解缓存 (提高性能)
        self.ik_cache = {}
        self.cache_max_size = 100
        self.cache_hits = 0
        self.cache_misses = 0

    def initialize(self, node):
        """插件初始化"""
        self.logger = node.get_logger()
        self.logger.info("Initializing MyRobotIKPlugin...")
        
        # 获取参数
        node.declare_parameter('group_name', 'manipulator')
        node.declare_parameter('base_link', 'base_link')
        node.declare_parameter('tip_link', 'ee_link')
        node.declare_parameter('joint_names', ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6'])
        node.declare_parameter('position_tolerance', 0.001)
        node.declare_parameter('orientation_tolerance', 0.001)
        
        self.group_name = node.get_parameter('group_name').value
        self.base_link = node.get_parameter('base_link').value
        self.tip_link = node.get_parameter('tip_link').value
        self.joint_names = node.get_parameter('joint_names').value
        self.position_tolerance = node.get_parameter('position_tolerance').value
        self.orientation_tolerance = node.get_parameter('orientation_tolerance').value
        
        # 关节限制 (从参数或URDF中获取)
        # 实际应用中应从robot_description参数解析
        self.joint_limits = [
            {'lower': -3.14, 'upper': 3.14},  # joint1
            {'lower': -2.09, 'upper': 2.09},  # joint2
            {'lower': -3.14, 'upper': 3.14},  # joint3
            {'lower': -3.14, 'upper': 3.14},  # joint4
            {'lower': -2.09, 'upper': 2.09},  # joint5
            {'lower': -3.14, 'upper': 3.14},  # joint6
        ]
        
        self.logger.info(f"MyRobotIKPlugin initialized for group {self.group_name}")
        self.logger.info(f"Base link: {self.base_link}, Tip link: {self.tip_link}")
        self.logger.info(f"Joints: {self.joint_names}")
        return True

    def get_position_ik(self, ik_pose, ik_seed_state):
        """逆运动学求解核心方法"""
        self.ik_counter += 1
        
        # 缓存键生成
        pose_tuple = self._pose_to_tuple(ik_pose)
        seed_tuple = tuple(ik_seed_state) if ik_seed_state else None
        cache_key = (pose_tuple, seed_tuple)
        
        # 检查缓存
        if cache_key in self.ik_cache:
            self.cache_hits += 1
            return self.ik_cache[cache_key]
        
        self.cache_misses += 1
        self.logger.debug(f"IK request #{self.ik_counter}")
        
        # 调用您的逆运动学算法
        try:
            solutions = ik_new.compute_inverse_kinematics(ik_pose, ik_seed_state)
        except Exception as e:
            self.logger.error(f"IK computation failed: {str(e)}")
            return None, []
        
        if not solutions:
            self.logger.debug("No IK solution found")
            return None, []
        
        # 筛选解决方案 (遵守关节限制)
        valid_solutions = []
        for sol in solutions:
            if self._validate_joint_limits(sol):
                valid_solutions.append(sol)
                if len(valid_solutions) >= self.max_solutions:
                    break
        
        if not valid_solutions:
            self.logger.warning("Found solutions but none satisfied joint limits")
            return None, []
        
        # 选择最优解 (距离种子最近的解)
        if ik_seed_state and len(ik_seed_state) == len(self.joint_names):
            best_solution = self._select_best_solution(valid_solutions, ik_seed_state)
        else:
            best_solution = valid_solutions[0]
        
        # 更新缓存
        if len(self.ik_cache) >= self.cache_max_size:
            self.ik_cache.popitem()
        self.ik_cache[cache_key] = (best_solution, valid_solutions)
        
        self.logger.debug(f"Found {len(valid_solutions)} valid solutions")
        self.logger.debug(f"Solution: {np.degrees(best_solution).round(1)} degrees")
        return best_solution, valid_solutions

    def get_position_fk(self, joint_angles):
        """正运动学求解核心方法"""
        self.fk_counter += 1
        self.logger.debug(f"FK request #{self.fk_counter}")
        
        # 调用您的正运动学算法
        try:
            pose_data = forward_kinematics.compute_forward_kinematics(joint_angles)
        except Exception as e:
            self.logger.error(f"FK computation failed: {str(e)}")
            return None
        
        # 转换结果为Pose对象
        pose = Pose()
        pose.position.x = pose_data[0]
        pose.position.y = pose_data[1]
        pose.position.z = pose_data[2]
        pose.orientation.x = pose_data[3]
        pose.orientation.y = pose_data[4]
        pose.orientation.z = pose_data[5]
        pose.orientation.w = pose_data[6]
        
        self.logger.debug(f"FK Result: Position=({pose.position.x:.3f}, "
                         f"{pose.position.y:.3f}, {pose.position.z:.3f})")
        return pose

    def _validate_joint_limits(self, solution):
        """验证关节角度是否在限制范围内"""
        if len(solution) != len(self.joint_limits):
            self.logger.error(f"Solution length {len(solution)} doesn't match joints {len(self.joint_limits)}")
            return False
            
        for i, angle in enumerate(solution):
            if angle < self.joint_limits[i]['lower'] or angle > self.joint_limits[i]['upper']:
                return False
        return True

    def _select_best_solution(self, solutions, seed_state):
        """选择最接近种子状态的解"""
        best_idx = 0
        min_diff = float('inf')
        
        for i, sol in enumerate(solutions):
            diff = np.sum(np.abs(np.array(sol) - np.array(seed_state)))
            if diff < min_diff:
                min_diff = diff
                best_idx = i
        
        return solutions[best_idx]

    def _pose_to_tuple(self, pose):
        """将Pose转换为可哈希的元组"""
        return (
            pose.position.x,
            pose.position.y,
            pose.position.z,
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w
        )
    
    def log_debug_stats(self):
        """输出调试统计信息"""
        hit_rate = self.cache_hits / (self.cache_hits + self.cache_misses) * 100 if (self.cache_hits + self.cache_misses) > 0 else 0
        self.logger.info(f"IK Stats: Requests={self.ik_counter}, Cache hits={self.cache_hits}({hit_rate:.1f}%), "
                        f"FK Requests={self.fk_counter}")