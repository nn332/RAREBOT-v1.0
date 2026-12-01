#!/usr/bin/env python3
import numpy as np
from numpy import cos, sin

class DHParameter:
    """存储单个关节的DH参数"""
    def __init__(self, a, alpha, d, theta, joint_type='revolute', is_fixed=False):
        self.a = a
        self.alpha = alpha
        self.d = d
        self.theta = theta
        self.joint_type = joint_type
        self.is_fixed = is_fixed

class ForwardKinematicsSolver:
    def __init__(self, dh_parameters=None):
        """初始化DH参数，使用机器人默认配置或自定义配置"""
        self.dh_parameters = dh_parameters or self.get_default_dh_parameters()
        self.num_joints = len(self.dh_parameters)
        self.num_active_joints = sum(1 for dh in self.dh_parameters if not dh.is_fixed)
    
    @staticmethod
    def get_default_dh_parameters():
        """返回机器人默认DH参数配置"""
        return [
            DHParameter(0.35, np.pi/2, 0, 0.0),          # 关节1
            DHParameter(0.85, 0, 0.0, 0.0),               # 关节2
            DHParameter(0.158, np.pi/2, 0.0, 0.0),        # 关节3
            DHParameter(0.0, 0, 0.796, 0.0, is_fixed=True),  # 关节4 (固定关节)
            DHParameter(0.0, np.pi/2, 0.0, 0.0),          # 关节5
            DHParameter(0.0, 0.0, 0.0, 0.0)               # 关节6
        ]

    def dh_transform(self, i, q):
        """计算单个关节的齐次变换矩阵"""
        dh = self.dh_parameters[i]
        
        # 处理固定关节 - 不使用关节角度q
        if dh.is_fixed:
            theta = dh.theta
            d = dh.d
        elif dh.joint_type == 'revolute':
            theta = dh.theta + q
            d = dh.d
        else:  # prismatic
            theta = dh.theta
            d = dh.d + q
            
        a, alpha = dh.a, dh.alpha
        
        T = np.array([
            [cos(theta), -sin(theta)*cos(alpha), sin(theta)*sin(alpha), a*cos(theta)],
            [sin(theta), cos(theta)*cos(alpha), -cos(theta)*sin(alpha), a*sin(theta)],
            [0, sin(alpha), cos(alpha), d],
            [0, 0, 0, 1]
        ])
        
        return T

    def compute(self, joint_angles):
        """计算正向运动学，返回齐次变换矩阵"""
        T = np.eye(4)
        angle_index = 0  # 跟踪当前使用的关节角度索引
        
        for i in range(self.num_joints):
            # 对于固定关节，传入0作为关节角度
            if self.dh_parameters[i].is_fixed:
                q = 0.0
            else:
                # 确保关节角度数组有足够的值
                if angle_index >= len(joint_angles):
                    raise ValueError(f"关节角度不足: 需要至少 {self.num_active_joints} 个关节角度")
                
                q = joint_angles[angle_index]
                angle_index += 1
            
            joint_T = self.dh_transform(i, q)
            T = np.dot(T, joint_T)
            
        return T

    def transform_to_pose(self, T):
        """将齐次变换矩阵转换为位姿消息格式的元组"""
        position = (T[0, 3], T[1, 3], T[2, 3])
        
        # 从旋转矩阵提取四元数
        R = T[:3, :3]
        tr = R[0, 0] + R[1, 1] + R[2, 2]
        
        if tr > 0:
            S = np.sqrt(tr + 1.0) * 2
            qw = 0.25 * S
            qx = (R[2, 1] - R[1, 2]) / S
            qy = (R[0, 2] - R[2, 0]) / S
            qz = (R[1, 0] - R[0, 1]) / S
        elif (R[0, 0] > R[1, 1]) and (R[0, 0] > R[2, 2]):
            S = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
            qw = (R[2, 1] - R[1, 2]) / S
            qx = 0.25 * S
            qy = (R[0, 1] + R[1, 0]) / S
            qz = (R[0, 2] + R[2, 0]) / S
        elif R[1, 1] > R[2, 2]:
            S = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
            qw = (R[0, 2] - R[2, 0]) / S
            qx = (R[0, 1] + R[1, 0]) / S
            qy = 0.25 * S
            qz = (R[1, 2] + R[2, 1]) / S
        else:
            S = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
            qw = (R[1, 0] - R[0, 1]) / S
            qx = (R[0, 2] + R[2, 0]) / S
            qy = (R[1, 2] + R[2, 1]) / S
            qz = 0.25 * S
        
        # 归一化四元数
        norm = np.sqrt(qw**2 + qx**2 + qy**2 + qz**2)
        if norm > 0:
            orientation = (qx/norm, qy/norm, qz/norm, qw/norm)
        else:
            orientation = (0.0, 0.0, 0.0, 1.0)
            
        return position, orientation
        
if __name__ == "__main__":
    # 1. 创建正向运动学求解器
    fk_solver = ForwardKinematicsSolver()
    
    # 2. 定义测试关节角度（注意：只有活动关节需要角度）
    # 默认配置有5个活动关节（第4关节固定）
    test_angles = [0, np.pi/4, -np.pi/3, 0, np.pi/6]  # 示例角度
    
    # 3. 计算正向运动学
    try:
        T = fk_solver.compute(test_angles)
        
        # 4. 提取位置和姿态
        position, orientation = fk_solver.transform_to_pose(T)
        
        # 5. 打印结果
        print("\n齐次变换矩阵:")
        print(np.round(T, 4))
        
        print("\n末端位置 (x, y, z):")
        print(np.round(position, 4))
        
        print("\n末端姿态四元数 (qx, qy, qz, qw):")
        print(np.round(orientation, 4))
        
    except ValueError as e:
        print(f"错误: {e}")
