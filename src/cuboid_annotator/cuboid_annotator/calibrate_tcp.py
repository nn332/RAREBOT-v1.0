#!/usr/bin/env python3
"""TCP 标定：解出 tool_tip 在 link6 下的真实 xyz（参数内置版）

=== 配置区（启动前手动改这里）===
    IMU_ZERO   : 零位时 imu_raw 值
    IMU_SIGN   : +1 或 -1（大臂正转时 imu_raw 增大用 +1，减小用 -1）
    ZERO_PHYS  : 零位物理角（向下倾斜为正）
    J2_OFF     : j2 物理角偏移
    J1_SIN     : j1 基座形变 sin 系数
    J3_DEFORM  : j3 形变幅度
    J3_PHASE   : j3 形变相位
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from moveit_msgs.srv import GetPositionFK
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
import numpy as np
import time
import math
import json
import os


# ============================================================
# 配置区（启动前手动改）
# ============================================================
IMU_ZERO = -0.30      # 零位时 imu_raw（度）
IMU_SIGN = -1.0       # +1 或 -1
ZERO_PHYS = 0.0       # 零位物理角（向下倾斜为正）

J2_OFF = 2.0          # j2 物理角偏移（度）
J1_SIN = 1.25         # j1 基座形变 sin 系数
J1_COS = 0.0          # j1 基座形变 cos 系数（一般 0）
J3_DEFORM = -2.0      # j3 形变幅度（度）
J3_PHASE = 0.0        # j3 形变相位（度）

# ============================================================

JOINT_REQ = ['j1', 'j2', 'j3', 'j4', 'j5']
JOINT_ALL = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']

URDF_TOOL_TIP = np.array([0.0, 0.0, -0.950])

IMU_TIMEOUT_SEC = 3.0
RECORD_FILE = '/tmp/tcp_records2.json'


def quat_to_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)],
    ])


class CalibrateTCP(Node):
    def __init__(self):
        super().__init__('calibrate_tcp')

        self.fk_client = self.create_client(GetPositionFK, '/compute_fk')
        if not self.fk_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("compute_fk 服务不可用")

        self.latest_joints = None
        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.joint_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_cb, qos)

        self.imu_raw_pitch = None
        self.imu_filtered_pitch = None
        self.imu_valid = False
        self.last_imu_time = 0.0
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self.imu_cb, 10)

        print("=" * 74)
        print("  当前内置配置（如需修改请改程序顶部 CONFIG 区）")
        print("=" * 74)
        print(f"  IMU_ZERO  = {IMU_ZERO:+.3f}°")
        print(f"  IMU_SIGN  = {IMU_SIGN:+.0f}")
        print(f"  ZERO_PHYS = {ZERO_PHYS:+.3f}°")
        print(f"  J2_OFF    = {J2_OFF:+.3f}°")
        print(f"  J1_SIN    = {J1_SIN:+.3f}")
        print(f"  J1_COS    = {J1_COS:+.3f}")
        print(f"  J3_DEFORM = {J3_DEFORM:+.3f}°")
        print(f"  J3_PHASE  = {J3_PHASE:+.3f}°")
        print("=" * 74)

    def imu_cb(self, msg):
        q = msg.orientation
        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        sinp = max(-1.0, min(1.0, sinp))
        pitch_deg = math.degrees(math.asin(sinp))

        self.imu_raw_pitch = pitch_deg
        if self.imu_filtered_pitch is None:
            self.imu_filtered_pitch = pitch_deg
        else:
            alpha = 0.05
            self.imu_filtered_pitch = (
                (1.0 - alpha) * self.imu_filtered_pitch + alpha * pitch_deg
            )
        self.imu_valid = True
        self.last_imu_time = time.time()

    def joint_cb(self, msg):
        self.latest_joints = msg

    def spin_for(self, duration=0.3):
        t0 = time.time()
        while time.time() - t0 < duration and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)

    def get_joint_positions(self):
        if self.latest_joints is None:
            return None
        names = list(self.latest_joints.name)
        pos = list(self.latest_joints.position)
        result = []
        for n in JOINT_REQ:
            if n not in names:
                return None
            result.append(pos[names.index(n)])
        result.append(pos[names.index('j6')] if 'j6' in names else 0.0)
        return result

    def is_imu_alive(self):
        if not self.imu_valid or self.imu_filtered_pitch is None:
            return False
        return (time.time() - self.last_imu_time) < IMU_TIMEOUT_SEC

    def get_j2_phys_deg_raw(self):
        """IMU 物理角（未经修正）"""
        if not self.is_imu_alive():
            return None
        return ZERO_PHYS + IMU_SIGN * (self.imu_filtered_pitch - IMU_ZERO)

    def collect_j2_phys_avg(self, n=20):
        vals = []
        for _ in range(n):
            rclpy.spin_once(self, timeout_sec=0.03)
            v = self.get_j2_phys_deg_raw()
            if v is not None:
                vals.append(v)
        if not vals:
            return None
        return float(np.mean(vals))

    def compute_corrected_q_fk(self, joints):
        """
        计算修正后的 q_fk
        返回 dict 包含所有原始值和修正值
        """
        j2_enc_deg = math.degrees(joints[1])
        j3_enc_deg = math.degrees(joints[2])

        # j2：IMU 物理角（未修正）
        j2_phys_raw_deg = self.collect_j2_phys_avg(20)
        if j2_phys_raw_deg is None:
            j2_phys_raw_deg = j2_enc_deg

        # j2 修正
        j1_rad = joints[0]
        j1_sin_c = -J1_SIN * math.sin(j1_rad)
        j1_cos_c = -J1_COS * math.cos(j1_rad)
        j2_corr_deg = j2_phys_raw_deg + J2_OFF + j1_sin_c + j1_cos_c

        # j3 修正
        arm_angle_deg = j2_corr_deg + j3_enc_deg + J3_PHASE
        j3_deform_c = J3_DEFORM * math.sin(math.radians(arm_angle_deg))
        j3_corr_deg = j3_enc_deg + j3_deform_c

        q_fk = list(joints)
        q_fk[1] = math.radians(j2_corr_deg)
        q_fk[2] = math.radians(j3_corr_deg)

        return {
            'q_fk': q_fk,
            'j1_enc': math.degrees(joints[0]),
            'j2_enc': j2_enc_deg,
            'j3_enc': j3_enc_deg,
            'j4_enc': math.degrees(joints[3]),
            'j5_enc': math.degrees(joints[4]),
            'j2_raw': j2_phys_raw_deg,
            'j2_corr': j2_corr_deg,
            'j3_corr': j3_corr_deg,
            'j1_contrib': j1_sin_c + j1_cos_c,
            'j3_deform': j3_deform_c,
        }

    def call_fk_two_links(self, q_fk):
        """一次请求同时查 link6 和 tool_tip"""
        req = GetPositionFK.Request()
        req.header.frame_id = 'base_link'
        req.fk_link_names = ['link6', 'tool_tip']
        req.robot_state.joint_state.name = JOINT_ALL
        req.robot_state.joint_state.position = list(q_fk)
        fut = self.fk_client.call_async(req)
        t0 = time.time()
        while rclpy.ok() and not fut.done():
            rclpy.spin_once(self, timeout_sec=0.02)
            if time.time() - t0 > 5.0:
                print("  FK 超时")
                return None
        r = fut.result()
        if r is None or r.error_code.val != 1:
            print(f"  FK 失败 err={r.error_code.val if r else None}")
            return None

        def parse(pose_stamped):
            pose = pose_stamped.pose
            p = np.array([pose.position.x, pose.position.y, pose.position.z])
            q = (pose.orientation.x, pose.orientation.y,
                 pose.orientation.z, pose.orientation.w)
            return quat_to_R(q), p

        return parse(r.pose_stamped[0]), parse(r.pose_stamped[1])


def solve_tcp(poses):
    A_list, b_list = [], []
    n = len(poses)
    for i in range(n):
        for j in range(i + 1, n):
            R_i, p_i = poses[i]
            R_j, p_j = poses[j]
            A_list.append(R_i - R_j)
            b_list.append(p_j - p_i)
    A = np.vstack(A_list)
    b = np.hstack(b_list)
    t, _, _, sv = np.linalg.lstsq(A, b, rcond=None)
    cond = sv[0] / sv[-1] if sv[-1] > 1e-12 else float('inf')
    return t, cond, A, b


def spread(P):
    P = np.asarray(P)
    n = len(P)
    dmax = 0.0
    for i in range(n):
        for j in range(i + 1, n):
            dmax = max(dmax, np.linalg.norm(P[i] - P[j]))
    return dmax * 1000.0


def main():
    rclpy.init()
    try:
        node = CalibrateTCP()
    except Exception as e:
        print(f"初始化失败: {e}")
        rclpy.shutdown()
        return

    print()
    print("=" * 74)
    print("  TCP 标定：解出 tool_tip 在 link6 下的真实 xyz")
    print("=" * 74)
    print("  操作要求：")
    print("    1. 桌面上放固定的 V 型槽/凹坑/螺丝孔")
    print("    2. 用 5~6 个不同姿态让尖点接触同一个点")
    print("    3. 姿态要尽量分散（j1~j5 都动一动）")
    print("    4. 每次接触停稳后等 8 秒再按回车（等 IMU 收敛）")
    print("=" * 74)

    print("等待 /joint_states...")
    t0 = time.time()
    while node.get_joint_positions() is None and time.time() - t0 < 3.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.get_joint_positions() is None:
        print("❌ 收不到 /joint_states")
        node.destroy_node()
        rclpy.shutdown()
        return
    print("✅ /joint_states OK")

    print("等待 /imu/data...")
    t0 = time.time()
    while not node.is_imu_alive() and time.time() - t0 < 3.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.is_imu_alive():
        print(f"✅ /imu/data OK (pitch={node.imu_filtered_pitch:+.2f}°)")
    else:
        print("⚠️ 收不到 /imu/data，j2 将退回编码器角")
    print()

    # 清空旧的记录文件
    if os.path.exists(RECORD_FILE):
        os.remove(RECORD_FILE)

    poses_link6 = []
    p_tooltip_current = []
    record_log = []

    while True:
        n = len(poses_link6)
        print(f"--- 第 {n + 1} 次接触 ---")
        cmd = input("尖点接触固定点，停稳等 8 秒后回车（q 结束并求解）: ").strip().lower()
        if cmd == 'q':
            break

        node.spin_for(0.3)
        joints = node.get_joint_positions()
        if joints is None:
            print("  未收到 /joint_states")
            continue

        info = node.compute_corrected_q_fk(joints)

        res = node.call_fk_two_links(info['q_fk'])
        if res is None:
            print("  FK 失败，跳过")
            continue
        (R6, p6), (Rt, pt) = res

        poses_link6.append((R6, p6))
        p_tooltip_current.append(pt)
        record_log.append(info)

        # 打印所有关节
        print(f"  [编码器] j1={info['j1_enc']:+7.2f}°  "
              f"j2={info['j2_enc']:+7.2f}°  "
              f"j3={info['j3_enc']:+7.2f}°  "
              f"j4={info['j4_enc']:+7.2f}°  "
              f"j5={info['j5_enc']:+7.2f}°")
        print(f"  [FK输入] j1={info['j1_enc']:+7.2f}°  "
              f"j2={info['j2_corr']:+7.2f}°  "
              f"j3={info['j3_corr']:+7.2f}°  "
              f"j4={info['j4_enc']:+7.2f}°  "
              f"j5={info['j5_enc']:+7.2f}°")
        print(f"  [修正]   j2: raw={info['j2_raw']:+7.2f}° → "
              f"corr={info['j2_corr']:+7.2f}°  "
              f"(j1贡献={info['j1_contrib']:+6.2f}°)")
        print(f"  [修正]   j3: enc={info['j3_enc']:+7.2f}° → "
              f"corr={info['j3_corr']:+7.2f}°  "
              f"(形变={info['j3_deform']:+6.2f}°)")
        print(f"  link6 位置: ({p6[0]*1000:+9.2f}, "
              f"{p6[1]*1000:+9.2f}, {p6[2]*1000:+9.2f}) mm")

        # 追加保存到文件
        with open(RECORD_FILE, 'a') as f:
            f.write(json.dumps({
                'j1': info['j1_enc'],
                'j2': info['j2_corr'],
                'j3': info['j3_corr'],
                'j4': info['j4_enc'],
                'j5': info['j5_enc'],
                'j6': 0.0,
                'j2_raw': info['j2_raw'],
                'j3_enc': info['j3_enc'],
                'link6_x_mm': float(p6[0] * 1000),
                'link6_y_mm': float(p6[1] * 1000),
                'link6_z_mm': float(p6[2] * 1000),
            }, ensure_ascii=False) + '\n')
        print(f"  [已保存到 {RECORD_FILE}]")

    if len(poses_link6) < 4:
        print(f"\n数据太少（{len(poses_link6)} 组），至少 4 组")
        node.destroy_node()
        rclpy.shutdown()
        return

    # ===== 修正量汇总 =====
    print("\n" + "=" * 74)
    print("  修正量汇总")
    print("=" * 74)
    print(f"  {'姿态':>4}  {'j2_enc':>9}  {'j2_raw':>9}  {'j2_corr':>9}  "
          f"{'j2修正':>8}  {'j3_enc':>9}  {'j3_corr':>9}  {'j3修正':>8}")
    for i, r in enumerate(record_log):
        j2_delta = r['j2_corr'] - r['j2_raw']
        j3_delta = r['j3_corr'] - r['j3_enc']
        print(f"  {i+1:>4}  {r['j2_enc']:>+9.2f}  {r['j2_raw']:>+9.2f}  "
              f"{r['j2_corr']:>+9.2f}  {j2_delta:>+8.2f}  "
              f"{r['j3_enc']:>+9.2f}  {r['j3_corr']:>+9.2f}  {j3_delta:>+8.2f}")

    # ===== 1. 当前 URDF 散布 =====
    print("\n" + "=" * 74)
    print("  1) 当前 URDF tool_tip = (0, 0, -0.950) 下的散布（用修正后 q_fk）")
    print("=" * 74)
    if len(p_tooltip_current) >= 2:
        sp_cur = spread(p_tooltip_current)
        print(f"  tool_tip FK 位置最大两两距离: {sp_cur:.2f} mm")
        for i, p in enumerate(p_tooltip_current):
            print(f"    姿态 {i+1}: ({p[0]*1000:+9.2f}, "
                  f"{p[1]*1000:+9.2f}, {p[2]*1000:+9.2f})")
    else:
        sp_cur = None
        print("  tool_tip FK 查询失败，跳过")

    # ===== 2. 解 tool_tip =====
    print("\n" + "=" * 74)
    print("  2) 最小二乘解 tool_tip（link6 坐标系）")
    print("=" * 74)
    t, cond, A, b = solve_tcp(poses_link6)
    print(f"  解出 t = ({t[0]*1000:+.2f}, {t[1]*1000:+.2f}, "
          f"{t[2]*1000:+.2f}) mm")
    print(f"  当前 URDF: ({URDF_TOOL_TIP[0]*1000:+.2f}, "
          f"{URDF_TOOL_TIP[1]*1000:+.2f}, "
          f"{URDF_TOOL_TIP[2]*1000:+.2f}) mm")
    delta = t - URDF_TOOL_TIP
    print(f"  差值 Δ = ({delta[0]*1000:+.2f}, {delta[1]*1000:+.2f}, "
          f"{delta[2]*1000:+.2f}) mm")
    print(f"  |Δ| = {np.linalg.norm(delta)*1000:.2f} mm")
    print(f"  方程条件数 = {cond:.1f}  "
          f"({'好' if cond < 100 else '⚠️ 姿态不够分散'})")

    t_len_mm = np.linalg.norm(t) * 1000
    print(f"  工具长度 |t| = {t_len_mm:.2f} mm  "
          f"(物理预期 945~975mm: "
          f"{'✅' if 945 <= t_len_mm <= 975 else '⚠️ 超出范围'})")

    # ===== 3. 验证 =====
    print("\n" + "=" * 74)
    print("  3) 用解出的 t 重算 tool_tip 位置（验证）")
    print("=" * 74)
    P_fixed = [R @ t + p for R, p in poses_link6]
    sp_new = spread(P_fixed)
    print(f"  用新 t 计算的接触点最大两两距离: {sp_new:.2f} mm")
    for i, p in enumerate(P_fixed):
        print(f"    姿态 {i+1}: ({p[0]*1000:+9.2f}, "
              f"{p[1]*1000:+9.2f}, {p[2]*1000:+9.2f})")

    # ===== 4. 结论 =====
    print("\n" + "=" * 74)
    print("  4) 结论")
    print("=" * 74)
    if sp_cur is not None:
        print(f"  当前定义下的散布: {sp_cur:.2f} mm")
    print(f"  修正后的预期散布: {sp_new:.2f} mm")

    if sp_new < 2.0:
        print("  ✅ 解算可信，按下面的值修改 URDF")
    elif sp_new < 5.0:
        print("  ⚠️ 残差偏大，建议重采")
    elif sp_new < 15.0:
        print(f"  ⚠️ 残差 {sp_new:.1f}mm 偏大（可能过拟合或数据不足）")
        print("     建议重采 8~10 组新数据验证")
    else:
        print(f"  ❌ 残差 {sp_new:.1f}mm 太大，可能原因：")
        print("     - 4 组数据过拟合（LOO 验证会更差）")
        print("     - 接触点每次没停在同一位置")
        print("     - IMU 符号或零位不对（检查 j2_raw 是否与 j2_enc 同号）")
        print("     - 减速比/j6 rpy 误差")

    print("\n  修正后的 URDF 行（替换 j_tool_tip 的 origin）：")
    print(f'    <origin xyz="{t[0]:.6f} {t[1]:.6f} {t[2]:.6f}" rpy="0 0 0" />')

    print(f"\n  所有记录已保存到 {RECORD_FILE}")
    print(f"  可用离线程序基于该文件重算")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
