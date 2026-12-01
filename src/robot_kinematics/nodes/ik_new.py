#!/usr/bin/env python3
import os
os.environ["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"  
import rclpy
from rclpy.node import Node
import numpy as np
from numpy import cos, sin, arctan2, arccos, sqrt, pi, clip, arctan
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

class InverseKinematicsSolver(Node):
    def __init__(self):
        super().__init__('inverse_kinematics_solver')
        
        # 机器人参数配置 (使用更高精度表示)
        self.robot_params = {
            'a1': np.float64(0.35),     # 基座到第一关节的X偏移
            'a2': np.float64(0.85),     # 第二关节的X偏移
            'a3': np.float64(0.158),    # 第三关节的X偏移
            'd4': np.float64(0.796),   # 第四关节的Z偏移
        }
        
        # 关节角度限制（弧度）
        self.joint_limits = [
            (-pi, pi),     # 关节1
            (-pi, pi),     # 关节2
            (-pi, pi),     # 关节3
            (-pi, pi),     # 关节4
            (-pi, pi),     # 关节5
            (-pi, pi)      # 关节6
        ]
        
        self.get_logger().info("逆运动学求解器已初始化")
        
        # 创建订阅者 - 订阅目标位姿
        self.pose_subscriber = self.create_subscription(
            Pose,
            'target_pose',
            self.pose_callback,
            10)
        
        # 创建发布者 - 发布计算出的关节角度
        self.joint_publisher = self.create_publisher(
            JointState,
            'target_joint_angles',
            10)
        
        # 创建发布者 - 发布计算出的关节角度（数值形式）
        self.angles_publisher = self.create_publisher(
            Float64MultiArray,
            'target_joint_angles_array',
            10)
        
        # 创建发布者 - 发布所有解
        self.all_solutions_publisher = self.create_publisher(
            Float64MultiArray,
            'all_ik_solutions',
            10)
        
        self.get_logger().info("逆运动学节点已启动，等待目标位姿...")

    def pose_to_matrix(self, pose):
        """将位姿消息转换为齐次变换矩阵（增强精度）"""
        T = np.eye(4, dtype=np.float64)
        
        # 位置（使用双精度）
        T[0, 3] = np.float64(pose.position.x)
        T[1, 3] = np.float64(pose.position.y)
        T[2, 3] = np.float64(pose.position.z)
        
        # 方向（四元数转换为旋转矩阵）
        qw = np.float64(pose.orientation.w)
        qx = np.float64(pose.orientation.x)
        qy = np.float64(pose.orientation.y)
        qz = np.float64(pose.orientation.z)
        
        # 计算辅助量（减少重复计算）
        x2 = qx * qx
        y2 = qy * qy
        z2 = qz * qz
        wx = qw * qx
        wy = qw * qy
        wz = qw * qz
        xy = qx * qy
        xz = qx * qz
        yz = qy * qz
        
        # 旋转矩阵
        T[0, 0] = np.float64(1 - 2*y2 - 2*z2)
        T[0, 1] = np.float64(2*(xy - wz))
        T[0, 2] = np.float64(2*(xz + wy))
        
        T[1, 0] = np.float64(2*(xy + wz))
        T[1, 1] = np.float64(1 - 2*x2 - 2*z2)
        T[1, 2] = np.float64(2*(yz - wx))
        
        T[2, 0] = np.float64(2*(xz - wy))
        T[2, 1] = np.float64(2*(yz + wx))
        T[2, 2] = np.float64(1 - 2*x2 - 2*y2)
        
        return T

    def normalize_angle(self, angle):
        """将角度归一化到 [-π, π] 范围内（增强数值稳定性）"""
        # 使用模运算提高稳定性
        normalized = angle % (2 * pi)
        if normalized > pi:
            return normalized - 2 * pi
        return normalized + 2 * pi if normalized < -pi else normalized

    def is_angle_valid(self, angle, joint_index):
        """检查关节角度是否在限制范围内"""
        min_angle, max_angle = self.joint_limits[joint_index]
        return min_angle <= angle <= max_angle

    def solve_s23_c23(self, D, L1, L2, K, Pz, s2, c2):
        """求解s23和c23的方程: 
        s23*D + L1*c2 + L2*c23 = K
        L2*s23 + L1*s2 - c23*D = Pz
        """
        # 使用更精确的中间变量
        term1 = K - L1 * c2
        term2 = Pz - L1 * s2
        
        # 计算分子
        s23_num = D * term1 + L2 * term2
        c23_num = L2 * term1 - D * term2
        
        # 分母
        denominator = D**2 + L2**2
        
        # 处理分母接近零的情况
        if abs(denominator) < 1e-10:
            return None, None
        
        # 计算s23和c23
        s23 = s23_num / denominator
        c23 = c23_num / denominator
        
        # 归一化处理
        norm = sqrt(s23**2 + c23**2)
        if norm < 1e-10:
            return None, None
        
        s23_normalized = s23 / norm
        c23_normalized = c23 / norm
        
        return s23_normalized, c23_normalized

    def compute_inverse_kinematics(self, T):
        """
        计算6轴机器人逆运动学所有解（增强数值精度）
        
        修改点：将theta6计算移到theta5循环外部
        """
        # 提取机器人参数
        a1 = self.robot_params['a1']
        a2 = self.robot_params['a2']
        a3 = self.robot_params['a3']
        d4 = self.robot_params['d4']
        
        # 提取位置和旋转矩阵
        px, py, pz = T[0:3, 3]
        R = T[:3, :3]
        
        # 提取方向向量
        ax, ay, az = R[0, 2], R[1, 2], R[2, 2]  # Z轴方向
        nx, ny, nz = R[0, 0], R[1, 0], R[2, 0]   # X轴方向
        ox, oy, oz = R[0, 1], R[1, 1], R[2, 1]   # Y轴方向
        
        all_solutions = []
        
        
        try:
                # 关节1解 (theta1) - 两种可能
                theta1_1 = arctan2(py, px)
                theta1_2 = self.normalize_angle(theta1_1 + pi)
                
                for theta1 in [theta1_1, theta1_2]:
                    cos1 = np.float64(cos(theta1))
                    sin1 = np.float64(sin(theta1))
                    
                    # 计算theta6的两种可能解（正确考虑所有组合）
                    numerator = np.float64(cos1 * oy - sin1 * ox)
                    denominator = np.float64(sin1 * nx - cos1 * ny)
                    
                    # theta6的两种解
                    theta6_solutions = []
                    if abs(denominator) < 1e-10 and abs(numerator) < 1e-10:
                        # 奇点情况，添加两个解
                        theta6_solutions.append(0.0)
                        theta6_solutions.append(pi)
                    elif abs(denominator) < 1e-10:
                        # 分母为零的情况
                        theta6 = pi/2 if numerator > 0 else -pi/2
                        theta6_solutions.append(theta6)
                        # 添加另一个可能的解
                        theta6_solutions.append(self.normalize_angle(theta6 + pi))
                    else:
                        # 正常情况下的两种解
                        theta6_1 = arctan2(numerator, denominator)
                        theta6_2 = self.normalize_angle(theta6_1 + pi)
                        theta6_solutions.append(theta6_1)
                        theta6_solutions.append(theta6_2)
                    
                    # 计算theta5的两种可能解（不依赖于theta2、theta3）
                    cos5 = np.float64(cos1 * ay - sin1 * ax)
                    cos5_clamped = clip(cos5, -1.0, 1.0)
                    
                    theta5_solutions = []
                    if abs(cos5_clamped - 1.0) < 1e-10:
                        # 一个解（添加两次以保持循环结构）
                        theta5_solutions.append(0.0)
                        theta5_solutions.append(0.0)
                    elif abs(cos5_clamped + 1.0) < 1e-10:
                        # 一个解（添加两次以保持循环结构）
                        theta5_solutions.append(pi)
                        theta5_solutions.append(pi)
                    else:
                        # 两个解
                        theta5_1 = arccos(cos5_clamped)
                        theta5_2 = -theta5_1
                        theta5_solutions.append(theta5_1)
                        theta5_solutions.append(theta5_2)
                    
                    # 关节2和3解 - 使用原始公式
                    KK = cos1 * px + sin1 * py - a1
                    
                    # 计算theta2
                    # 平面距离
                    d_sq = np.float64(KK**2 + pz**2)
                    d = np.float64(sqrt(d_sq)) if d_sq > 1e-10 else 0.0
                    
                    # 计算平方根表达式
                    inner_term = np.float64(a2**2 + d_sq - a3**2 - d4**2)
                    discriminant = np.float64(4*(KK**2) - (inner_term**2)/(a2**2)+4)
                    
                    # 处理负判别式
                    if discriminant < 0:
                        if discriminant > -1e-10:  # 接近零的负值视为零
                            discriminant = 0.0
                        else:
                            continue
                    
                    sqrt_disc = np.float64(sqrt(discriminant)) if discriminant > 0 else 0.0
                    
                    # 计算关节2的两种可能解
                    denom = np.float64(2*d_sq) if d_sq > 1e-10 else 0.0
                    theta2_candidates = []
                    if denom > 1e-10:
                        cos2_1 = ((KK * inner_term)/a2 + pz * sqrt_disc) / denom
                        cos2_2 = ((KK * inner_term)/a2 - pz * sqrt_disc) / denom
                        
                        for cos2 in [cos2_1, cos2_2]:
                            # 钳制在 [-1,1] 范围内
                            cos2_clamped = clip(np.float64(cos2), -1.0, 1.0)
                            if abs(cos2_clamped) <= 1.0:
                                # 避免精度误差导致的失败
                                if abs(cos2_clamped - 1.0) < 1e-10:
                                    cos2_clamped = 1.0
                                elif abs(cos2_clamped + 1.0) < 1e-10:
                                    cos2_clamped = -1.0
                                    
                                theta2 = -arccos(cos2_clamped)
                                theta2_candidates.append(theta2)
                    
                    # 计算theta3并创建所有可能的解组合
                    for theta2 in theta2_candidates:
                        s2 = np.float64(sin(theta2))
                        c2 = np.float64(cos(theta2))
                        
                        # 使用方程求解s23和c23
                        s23, c23 = self.solve_s23_c23(d4, a2, a3, KK, pz, s2, c2)
                        
                        if s23 is None or c23 is None:
                            continue
                        
                        # 计算theta23
                        theta23 = arctan2(np.float64(s23), np.float64(c23))
                        
                        # 计算theta3
                        theta3 = np.float64(theta23 - theta2)
                        
                        # 创建解 - 考虑所有theta5和theta6的组合
                        for theta5 in theta5_solutions:
                            for theta6 in theta6_solutions:
                                # 设置关节4为0
                                theta4 = 0.0
                                
                                # 创建解
                                solution = [
                                    np.float64(theta1), 
                                    np.float64(theta2), 
                                    np.float64(theta3), 
                                    np.float64(theta4), 
                                    np.float64(theta5), 
                                    np.float64(theta6)
                                ]
                                
                                valid = True
                                for i, angle in enumerate(solution):
                                    solution[i] = self.normalize_angle(angle)
                                    if not self.is_angle_valid(solution[i], i):
                                        valid = False
                                        break
                                
                                if valid:
                                    all_solutions.append(solution)
    
            
        except Exception as e:
            self.get_logger().error(f"逆运动学计算错误: {str(e)}")
            return []
        
        return all_solutions

    def pose_callback(self, msg):
        """目标位姿回调函数"""
        self.get_logger().info(f"收到目标位姿: "
                               f"[{msg.position.x:.6f}, {msg.position.y:.6f}, {msg.position.z:.6f}]")
        
        try:
            # 将位姿转换为变换矩阵
            T = self.pose_to_matrix(msg)
            
            # 计算逆运动学所有解
            all_solutions = self.compute_inverse_kinematics(T)
            
            if all_solutions:
                self.get_logger().info(f"找到 {len(all_solutions)} 组逆运动学解")
                
                # 发布所有解（用于调试）
                all_solutions_msg = Float64MultiArray()
                all_solutions_msg.data = [angle for solution in all_solutions for angle in solution]
                self.all_solutions_publisher.publish(all_solutions_msg)
                
                # 选择最优解（这里简单选择第一个解）
                best_solution = all_solutions[0]
                
                # 发布关节状态消息
                joint_msg = JointState()
                joint_msg.header.stamp = self.get_clock().now().to_msg()
                joint_msg.name = [f'joint{i+1}' for i in range(len(best_solution))]
                joint_msg.position = best_solution
                self.joint_publisher.publish(joint_msg)
                
                # 发布数值数组消息
                array_msg = Float64MultiArray()
                array_msg.data = best_solution
                self.angles_publisher.publish(array_msg)
                
                # 记录所有解的信息
                for i, solution in enumerate(all_solutions):
                    rounded_solution = [round(angle, 6) for angle in solution]
                    self.get_logger().info(f"解 {i+1}: {rounded_solution}")
                
            else:
                self.get_logger().warn("无法找到有效的逆运动学解")
                
        except Exception as e:
            self.get_logger().error(f"位姿处理错误: {str(e)}")

def main(args=None):
    rclpy.init(args=args)
    node = InverseKinematicsSolver()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
    #程序正确输出了解，由于给定姿态不够精确 导致有些误差