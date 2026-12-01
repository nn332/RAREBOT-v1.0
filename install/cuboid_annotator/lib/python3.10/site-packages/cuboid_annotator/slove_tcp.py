#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionFK
import numpy as np
from scipy.spatial.transform import Rotation as R

# === 填入你刚才测得的 4 组数据 ===
# 格式: (6个关节角度[deg], 记录下的 tool_tip 坐标[mm])
# === 填入你刚才测得的 5 组数据 ===
# 格式: (6个关节角度[deg], 记录下的 tool_tip 坐标[mm])
DATA = [
    ([41.87, 30.87, 27.80, 50.37, -0.17, 0.00], [1113.63, 15.49, -219.80]),
    ([27.81, 22.08, 10.80, 32.71, -0.17, 0.00], [1146.75, 24.48, -206.35]),
    ([ 0.00, 16.92,  0.00,  0.00,  0.00, 0.00], [1166.70,  0.00, -187.79]),
    ([-16.68, 18.12,  3.92, -19.62,  0.00, 0.00], [1157.43, -13.78, -188.90]),
    ([-30.09, 22.00, 13.15, -35.92,  0.00, 0.00], [1144.72, -19.23, -192.99])
]
# 你的 URDF 里当前的 tool_tip 猜测值 (单位：米)
P_GUESS = np.array([0.0, 0.0, 0.915])

class TCPTiltSolver(Node):
    def __init__(self):
        super().__init__('tcp_tilt_solver')
        self.fk_client = self.create_client(GetPositionFK, '/compute_fk')
        self.fk_client.wait_for_service(timeout_sec=5.0)

    def get_link6_pose(self, joints_rad):
        req = GetPositionFK.Request()
        req.header.frame_id = 'base_link'
        req.fk_link_names = ['link6']
        req.robot_state.joint_state.name = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
        req.robot_state.joint_state.position = joints_rad
        fut = self.fk_client.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        res = fut.result()
        if res and res.error_code.val == 1:
            pose = res.pose_stamped[0].pose
            p = [pose.position.x, pose.position.y, pose.position.z]
            q = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
            return np.array(p), R.from_quat(q)
        return None, None

def main():
    rclpy.init()
    node = TCPTiltSolver()

    A_list = []
    b_list = []

    for joints_deg, p_fk_mm in DATA:
        joints_rad = np.radians(joints_deg)
        p_link6_m, rot_link6 = node.get_link6_pose(joints_rad)
        if p_link6_m is None:
            print(f"❌ 无法获取该姿态下的 link6 位姿")
            continue

        p_link6_mm = p_link6_m * 1000.0
        p_fk_mm = np.array(p_fk_mm)
        R_mat = rot_link6.as_matrix()

        # 构造线性方程: R * delta_p - P_ref = -P_fk
        A = np.hstack([R_mat, -np.eye(3)])
        b = -p_fk_mm
        A_list.append(A)
        b_list.append(b)

    if not A_list:
        print("数据提取失败")
        return

    A = np.vstack(A_list)
    b = np.hstack(b_list)

    # 最小二乘求解
    x, *_ = np.linalg.lstsq(A, b, rcond=None)
    delta_p = x[:3]
    P_ref = x[3:]

    p_true_mm = P_GUESS * 1000.0 + delta_p
    print("\n" + "="*50)
    print("🎯 TCP 标定结果")
    print("="*50)
    print(f"真实 P_tool (mm):")
    print(f"  X = {p_true_mm[0]:+.3f}")
    print(f"  Y = {p_true_mm[1]:+.3f}")
    print(f"  Z = {p_true_mm[2]:+.3f}")

    # 计算倾斜角 (RPY)
    z_default = np.array([0, 0, 1.0])
    z_target = p_true_mm / np.linalg.norm(p_true_mm)
    v = np.cross(z_default, z_target)
    c = np.dot(z_default, z_target)
    s = np.linalg.norm(v)

    if s == 0:
        R_mat = np.eye(3) if c > 0 else np.diag([1, -1, -1])
    else:
        vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        R_mat = np.eye(3) + vx + np.dot(vx, vx) * ((1 - c) / (s * s))

    rpy = R.from_matrix(R_mat).as_euler('xyz', degrees=True)
    print(f"\n工具倾角 RPY (deg):")
    print(f"  Roll (X) = {rpy[0]:+.3f}")
    print(f"  Pitch(Y) = {rpy[1]:+.3f}")
    print(f"  Yaw  (Z) = {rpy[2]:+.3f}")
    
    print("\n👉 复制以下内容填入 URDF:")
    print(f'<origin xyz="{p_true_mm[0]/1000:.6f} {p_true_mm[1]/1000:.6f} {p_true_mm[2]/1000:.6f}" '
          f'rpy="{np.radians(rpy[0]):.6f} {np.radians(rpy[1]):.6f} {np.radians(rpy[2]):.6f}"/>')
    print("="*50)

    rclpy.shutdown()

if __name__ == '__main__':
    main()
