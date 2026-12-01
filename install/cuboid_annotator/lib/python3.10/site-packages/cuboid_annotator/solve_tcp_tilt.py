#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionFK
import numpy as np

# === 填入你测得的 5 组数据 ===
DATA = [
    ([41.87, 30.87, 27.80, 50.37, -0.17, 0.00], [1113.63, 15.49, -219.80]),
    ([27.81, 22.08, 10.80, 32.71, -0.17, 0.00], [1146.75, 24.48, -206.35]),
    ([ 0.00, 16.92,  0.00,  0.00,  0.00, 0.00], [1166.70,  0.00, -187.79]),
    ([-16.68, 18.12,  3.92, -19.62,  0.00, 0.00], [1157.43, -13.78, -188.90]),
    ([-30.09, 22.00, 13.15, -35.92,  0.00, 0.00], [1144.72, -19.23, -192.99])
]

def quat_to_matrix(x, y, z, w):
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)]
    ])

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
        req.robot_state.joint_state.position = [float(v) for v in joints_rad]
        fut = self.fk_client.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        res = fut.result()
        if res and res.error_code.val == 1:
            pose = res.pose_stamped[0].pose
            p = np.array([pose.position.x, pose.position.y, pose.position.z]) * 1000.0  # m -> mm
            R = quat_to_matrix(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
            return p, R
        return None, None

def main():
    rclpy.init()
    node = TCPTiltSolver()

    A_list = []
    b_list = []

    for joints_deg, p_meas_mm in DATA:
        joints_rad = np.radians(joints_deg)
        p_link6_mm, R_mat = node.get_link6_pose(joints_rad)
        if p_link6_mm is None:
            continue

        p_meas_mm = np.array(p_meas_mm)
        
        # 正确的方程： p_meas = R_link6 * p_tool + t_link6
        # 变形为： R_link6 * p_tool = p_meas - t_link6
        A_list.append(R_mat)
        b_list.append(p_meas_mm - p_link6_mm)

    A = np.vstack(A_list)
    b = np.hstack(b_list)

    # 最小二乘求解 p_tool (即 link6 到实际尖点的向量)
    p_tool_mm, *_ = np.linalg.lstsq(A, b, rcond=None)

    print("\n" + "="*50)
    print("🎯 TCP 标定结果（正确解）")
    print("="*50)
    print(f"真实 P_tool (mm) [相对于 link6]:")
    print(f"  X = {p_tool_mm[0]:+.3f}")
    print(f"  Y = {p_tool_mm[1]:+.3f}")
    print(f"  Z = {p_tool_mm[2]:+.3f}")
    
    print("\n👉 复制以下内容填入 URDF 的 j_tool_tip 中:")
    # 直接除以1000转换成米，rpy 保持 0 0 0 即可
    print(f'<origin xyz="{p_tool_mm[0]/1000:.6f} {p_tool_mm[1]/1000:.6f} {p_tool_mm[2]/1000:.6f}" rpy="0 0 0"/>')
    print("="*50)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
