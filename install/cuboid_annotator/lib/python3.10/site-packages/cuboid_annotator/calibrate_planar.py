#!/usr/bin/env python3
"""平面约束法 TCP 标定：IMU 版本 + 基座原点偏移补偿

采集：只保留 imu_dynamic（兼容旧数据：优先 R_imu/p_imu，没有则用 R/p）
解算：三种模型对比
  M0：baseline（无偏移）
  M1：sin(j2) 偏移（重力力矩方向固定）
  M2：sin(j2)·方向 偏移（力矩方向随 j1 转）
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from moveit_msgs.srv import GetPositionFK
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
import numpy as np
import math
import time
import json
import os


# ============================================================
# CONFIG
# ============================================================
IMU_SIGN = -1.0
J2_OFF = 2.0
J1_SIN = 0.0
J1_COS = 0.0
J1J2_SIN = 3.13
J3_DEFORM = 0.0
J3_PHASE = 0.0
J5_AMP = 0.0
TOOL_LEN_MM = 955.75
TOOL_LEN_M = TOOL_LEN_MM / 1000.0

DATA_FILE = os.path.expanduser('~/ros2_ws/planar_data.json')
IMU_CAL_FILE = os.path.expanduser('~/ros2_ws/imu_cal.json')

J2_ENC_REF_TARGET = 0.0
J2_REF_TOL = 5.0

STAB_DURATION = 1.0
STAB_IMU_TOL = 0.10
STAB_JOINT_TOL = 1.0
PLANE_WARN_MM = 3.0
PLANE_ERR_MM = 5.0
PLANE_FAIL_MM = 10.0
POSE_DUP_DEG = 3.0
XY_DUP_MM = 20.0
Z_RANGE_MM = 15.0

JOINT_REQ = ['j1', 'j2', 'j3', 'j4', 'j5']
JOINT_ALL = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
IMU_TIMEOUT_SEC = 3.0


def quat_to_R(q):
    x, y, z, w = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)],
        [2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)],
    ])


# ==================== M0 baseline 求解 ====================
def solve_planar_numpy(R_list, p_list, t_init, t_len_m, max_iter=200):
    N = len(R_list)
    R_arr = np.array(R_list, dtype=np.float64)
    p_arr = np.array(p_list, dtype=np.float64)
    t = t_init / np.linalg.norm(t_init) * t_len_m
    P = np.einsum('nij,j->ni', R_arr, t) + p_arr
    c = P.mean(0)
    _, _, vh = np.linalg.svd(P - c)
    n = vh[2].copy()
    if n[2] < 0: n = -n
    d = -float(n @ c)
    lam = 1e-3; prev = None
    for _ in range(max_iter):
        P = np.einsum('nij,j->ni', R_arr, t) + p_arr
        r = P @ n + d
        cost = float(r @ r)
        if prev is not None and abs(prev - cost) < 1e-12: break
        prev = cost
        drdt = np.einsum('j,njk->nk', n, R_arr)
        J = np.hstack([drdt, P, np.ones((N, 1))])
        JtJ = J.T @ J; Jtr = J.T @ r
        acc = False
        for _ in range(20):
            dg = np.diag(JtJ).copy(); dg[dg < 1e-10] = 1e-10
            try:
                dx = np.linalg.solve(JtJ + lam*np.diag(dg), -Jtr)
            except np.linalg.LinAlgError:
                dx = np.linalg.lstsq(JtJ + lam*np.diag(dg), -Jtr, rcond=None)[0]
            t_try = t + dx[0:3]; n_try = n + dx[3:6]; d_try = d + dx[6]
            tn = np.linalg.norm(t_try)
            if tn > 1e-12: t_try = t_try / tn * t_len_m
            nn = np.linalg.norm(n_try)
            if nn > 1e-12: n_try = n_try / nn
            P_try = np.einsum('nij,j->ni', R_arr, t_try) + p_arr
            ct = float(np.sum((P_try @ n_try + d_try)**2))
            if ct < cost:
                t, n, d = t_try, n_try, float(d_try)
                lam = max(lam/3, 1e-10); acc = True; break
            lam *= 5
        if not acc: break
    P = np.einsum('nij,j->ni', R_arr, t) + p_arr
    return t, n, d, P @ n + d


# ==================== M1/M2 原点偏移求解 ====================
def solve_planar_with_shift(R_list, p_list, feat_list, t_init, t_len_m, max_iter=300):
    """r_i = n·(R_i·t + p_i + D·f_i) + d
    未知: t(3, |t|固定) + n(3, 单位) + d(1) + D(3×K)"""
    N = len(R_list)
    K = len(feat_list[0])
    R_arr = np.array(R_list, dtype=np.float64)
    p_arr = np.array(p_list, dtype=np.float64)
    F_arr = np.array(feat_list, dtype=np.float64)  # N×K

    # 用 baseline t 做初值
    t_b, _, _, _ = solve_planar_numpy(R_list, p_list, t_init, t_len_m)
    t = t_b.copy()
    D = np.zeros((3, K))
    P = np.einsum('nij,j->ni', R_arr, t) + p_arr \
        + np.einsum('nk,jk->nj', F_arr, D)
    c = P.mean(0)
    _, _, vh = np.linalg.svd(P - c)
    n = vh[2].copy()
    if n[2] < 0: n = -n
    d = -float(n @ c)

    lam = 1e-3; prev = None
    for _ in range(max_iter):
        P = np.einsum('nij,j->ni', R_arr, t) + p_arr \
            + np.einsum('nk,jk->nj', F_arr, D)
        r = P @ n + d
        cost = float(r @ r)
        if prev is not None and abs(prev - cost) < 1e-12: break
        prev = cost

        drdt = np.einsum('j,njk->nk', n, R_arr)
        drdn = P
        drdd = np.ones((N, 1))
        drdD = np.zeros((N, 3*K))
        for k in range(K):
            for j in range(3):
                drdD[:, k*3+j] = n[j] * F_arr[:, k]
        J = np.hstack([drdt, drdn, drdd, drdD])
        JtJ = J.T @ J; Jtr = J.T @ r
        acc = False
        for _ in range(20):
            dg = np.diag(JtJ).copy(); dg[dg < 1e-10] = 1e-10
            try:
                dx = np.linalg.solve(JtJ + lam*np.diag(dg), -Jtr)
            except np.linalg.LinAlgError:
                dx = np.linalg.lstsq(JtJ + lam*np.diag(dg), -Jtr, rcond=None)[0]
            t_try = t + dx[0:3]
            n_try = n + dx[3:6]
            d_try = d + dx[6]
            D_flat = np.zeros(3*K)
            for k in range(K):
                for j in range(3):
                    D_flat[k*3+j] = D[j, k]
            D_flat += dx[7:7+3*K]
            D_try = np.zeros((3, K))
            for k in range(K):
                for j in range(3):
                    D_try[j, k] = D_flat[k*3+j]
            tn = np.linalg.norm(t_try)
            if tn > 1e-12: t_try = t_try / tn * t_len_m
            nn = np.linalg.norm(n_try)
            if nn > 1e-12: n_try = n_try / nn
            P_try = np.einsum('nij,j->ni', R_arr, t_try) + p_arr \
                    + np.einsum('nk,jk->nj', F_arr, D_try)
            ct = float(np.sum((P_try @ n_try + d_try)**2))
            if ct < cost:
                t, n, d, D = t_try, n_try, float(d_try), D_try
                lam = max(lam/3, 1e-10); acc = True; break
            lam *= 5
        if not acc: break

    P = np.einsum('nij,j->ni', R_arr, t) + p_arr \
        + np.einsum('nk,jk->nj', F_arr, D)
    return t, n, d, D, P @ n + d


# ==================== 特征函数 ====================
def feat_sin_j2(j1_deg, j2_deg):
    """M1：仅 sin(j2)，力矩方向固定"""
    return [math.sin(math.radians(j2_deg))]


def feat_sin_j2_dir(j1_deg, j2_deg):
    """M2：sin(j2)·[1, sin(j1), cos(j1)]，力矩方向随 j1 转"""
    j1 = math.radians(j1_deg)
    j2 = math.radians(j2_deg)
    s2 = math.sin(j2)
    return [s2, s2*math.sin(j1), s2*math.cos(j1)]


# ==================== ROS 节点 ====================
class PlanarCalib(Node):
    def __init__(self):
        super().__init__('planar_calib')
        self.fk_client = self.create_client(GetPositionFK, '/compute_fk')
        if not self.fk_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("compute_fk 不可用")
        self.latest_joints = None
        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(JointState, '/joint_states', self.joint_cb, qos)
        self.imu_filtered_pitch = None
        self.imu_raw_pitch = None
        self.imu_valid = False
        self.last_imu_time = 0.0
        self.create_subscription(Imu, '/imu/data', self.imu_cb, 10)
        self.imu_zero = None
        self.zero_phys = None

    def imu_cb(self, msg):
        q = msg.orientation
        sp = max(-1.0, min(1.0, 2.0*(q.w*q.y - q.z*q.x)))
        pd = math.degrees(math.asin(sp))
        self.imu_raw_pitch = pd
        if self.imu_filtered_pitch is None:
            self.imu_filtered_pitch = pd
        else:
            a = 0.05
            self.imu_filtered_pitch = (1-a)*self.imu_filtered_pitch + a*pd
        self.imu_valid = True
        self.last_imu_time = time.time()

    def joint_cb(self, msg):
        self.latest_joints = msg

    def is_imu_alive(self):
        return (self.imu_valid and self.imu_filtered_pitch is not None
                and (time.time() - self.last_imu_time) < IMU_TIMEOUT_SEC)

    def spin_for(self, duration=0.3):
        t0 = time.time()
        while time.time() - t0 < duration and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)

    def get_joint_positions(self):
        if self.latest_joints is None: return None
        names = list(self.latest_joints.name)
        pos = list(self.latest_joints.position)
        out = []
        for n in JOINT_REQ:
            if n not in names: return None
            out.append(pos[names.index(n)])
        out.append(pos[names.index('j6')] if 'j6' in names else 0.0)
        return out

    def collect_j2_phys_avg(self, n=20):
        if self.imu_zero is None: return None
        vals = []
        for _ in range(n):
            rclpy.spin_once(self, timeout_sec=0.03)
            if self.imu_filtered_pitch is not None:
                vals.append(self.zero_phys + IMU_SIGN *
                            (self.imu_filtered_pitch - self.imu_zero))
        return float(np.mean(vals)) if vals else None

    def compute_corrected_q_fk(self, joints):
        j1_enc_deg = math.degrees(joints[0])
        j2_enc_deg = math.degrees(joints[1])
        j3_enc_deg = math.degrees(joints[2])
        j4_enc_deg = math.degrees(joints[3])
        j5_enc_deg = math.degrees(joints[4])

        j2_phys_raw_deg = self.collect_j2_phys_avg(20)
        if j2_phys_raw_deg is None:
            j2_phys_raw_deg = j2_enc_deg

        j1_rad = joints[0]
        s1 = math.sin(j1_rad); c1 = math.cos(j1_rad)
        s2 = math.sin(math.radians(j2_phys_raw_deg))
        j1j2 = J1J2_SIN * s1 * s2
        j1s = J1_SIN * s1
        j1c = J1_COS * c1
        j2_corr_deg = j2_phys_raw_deg + J2_OFF - j1s - j1c - j1j2
        j3_deform_c = J3_DEFORM * math.sin(math.radians(
            j2_corr_deg + j3_enc_deg + J3_PHASE))
        j3_corr_deg = j3_enc_deg + j3_deform_c
        j5_back = 0.0
        j5_corr = j5_enc_deg
        if J5_AMP > 0 and abs(j5_enc_deg) > 1e-6:
            j5_back = J5_AMP * (1 if j5_enc_deg >= 0 else -1)
            j5_corr = j5_enc_deg - j5_back

        q_fk = list(joints)
        q_fk[1] = math.radians(j2_corr_deg)
        q_fk[2] = math.radians(j3_corr_deg)
        q_fk[4] = math.radians(j5_corr)

        return {
            'q_fk': q_fk,
            'j1_enc': j1_enc_deg, 'j2_enc': j2_enc_deg,
            'j3_enc': j3_enc_deg, 'j4_enc': j4_enc_deg, 'j5_enc': j5_enc_deg,
            'imu_raw': self.imu_raw_pitch,
            'imu_filtered': self.imu_filtered_pitch,
            'j2_raw': j2_phys_raw_deg, 'j2_corr': j2_corr_deg,
            'j3_corr': j3_corr_deg, 'j5_corr': j5_corr,
        }

    def call_fk_link6(self, q_fk):
        req = GetPositionFK.Request()
        req.header.frame_id = 'base_link'
        req.fk_link_names = ['link6']
        req.robot_state.joint_state.name = JOINT_ALL
        req.robot_state.joint_state.position = list(q_fk)
        fut = self.fk_client.call_async(req)
        t0 = time.time()
        while rclpy.ok() and not fut.done():
            rclpy.spin_once(self, timeout_sec=0.02)
            if time.time() - t0 > 5.0: return None
        r = fut.result()
        if r is None or r.error_code.val != 1: return None
        pose = r.pose_stamped[0].pose
        p = np.array([pose.position.x, pose.position.y, pose.position.z])
        R = quat_to_R((pose.orientation.x, pose.orientation.y,
                       pose.orientation.z, pose.orientation.w))
        return R, p


def calibrate_imu_zero(node):
    print("\n" + "=" * 84)
    print("  IMU 零位标定")
    print("=" * 84)
    print(f"  IMU_SIGN={IMU_SIGN:+.1f} 固定")
    print(f"  请把 j2_enc 摆到 {J2_ENC_REF_TARGET:+.1f}° 附近（大臂竖直）")
    print(f"  容差 ±{J2_REF_TOL:.0f}°")
    while True:
        ans = input("\n  回车采样（r=重来 / q=退出）: ").strip().lower()
        if ans == 'q': return None
        if ans == 'r': continue
        vals = []
        for _ in range(60):
            rclpy.spin_once(node, timeout_sec=0.03)
            if node.imu_filtered_pitch is not None:
                vals.append(node.imu_filtered_pitch)
        if len(vals) < 30:
            print(f"  ⚠️ 采样不足({len(vals)})"); continue
        imu_ref = float(np.mean(vals))
        imu_std = float(np.std(vals))
        imu_rng = max(vals) - min(vals)
        joints = node.get_joint_positions()
        if joints is None:
            print("  ⚠️ 无 joint_states"); continue
        j2_enc_ref = math.degrees(joints[1])
        j1_enc_ref = math.degrees(joints[0])
        print(f"\n  IMU={imu_ref:+.4f}°  std={imu_std:.4f}°  range={imu_rng:.4f}°")
        print(f"  j1={j1_enc_ref:+.4f}°  j2={j2_enc_ref:+.4f}°")
        if imu_rng > 0.15:
            print(f"  ⚠️ IMU 不稳（range={imu_rng:.4f}°）")
            if input("  仍使用？(y/n): ").strip().lower() != 'y': continue
        if abs(j2_enc_ref - J2_ENC_REF_TARGET) > J2_REF_TOL:
            print(f"  ⚠️ j2 偏离 {abs(j2_enc_ref-J2_ENC_REF_TARGET):.1f}°")
            if input("  仍使用？(y/n): ").strip().lower() != 'y': continue
        print(f"\n  imu_zero={imu_ref:+.4f}°  zero_phys={j2_enc_ref:+.4f}°")
        print(f"  启动点 j2_phys = j2_enc = {j2_enc_ref:.4f}°")
        if input("\n  确认？(y=采用/r=重来): ").strip().lower() == 'y':
            cal = {'imu_zero': imu_ref, 'zero_phys': j2_enc_ref,
                   'imu_sign': IMU_SIGN, 'imu_ref_std': imu_std,
                   'imu_ref_range': imu_rng, 'j1_enc_ref': j1_enc_ref,
                   'timestamp': time.time()}
            try:
                json.dump(cal, open(IMU_CAL_FILE, 'w'), indent=2)
                print(f"  已保存 {IMU_CAL_FILE}")
            except Exception as e:
                print(f"  ⚠️ 保存失败：{e}")
            return cal


def check_stability(node, dur=STAB_DURATION):
    iv, jv = [], []
    t0 = time.time()
    while time.time() - t0 < dur:
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.imu_filtered_pitch is not None:
            iv.append(node.imu_filtered_pitch)
        j = node.get_joint_positions()
        if j is not None: jv.append(j)
    if len(iv) < 5 or len(jv) < 5: return False, "采样不足"
    ir = max(iv) - min(iv)
    jr = 0.0
    for i in range(5):
        col = [j[i] for j in jv]
        jr = max(jr, max(col) - min(col))
    jrd = math.degrees(jr)
    if ir > STAB_IMU_TOL or jrd > STAB_JOINT_TOL:
        return False, f"IMU {ir:.4f}° 关节 {jrd:.4f}°"
    return True, f"IMU {ir:.4f}° 关节 {jrd:.4f}°"


def fit_plane(P_list):
    P = np.asarray(P_list)
    c = P.mean(axis=0)
    _, _, vh = np.linalg.svd(P - c)
    n = vh[2]
    if n[2] < 0: n = -n
    d = -float(n @ c)
    return n, d, float(np.abs(P @ n + d).max() * 1000)


def check_new_point(R_new, p_new, info_new, data, t_ref):
    w, extra = [], {}
    P_new = R_new @ t_ref + p_new
    npts = len(data)
    if npts >= 3:
        Pe = [np.array(d['R']) @ t_ref + np.array(d['p']) for d in data]
        np_, dp, _ = fit_plane(Pe)
        dist = abs(np_ @ P_new + dp) * 1000
        extra['plane_dist_mm'] = dist
        if dist > PLANE_FAIL_MM: w.append(('error', f'距平面 {dist:.1f}mm'))
        elif dist > PLANE_ERR_MM: w.append(('warn', f'距平面 {dist:.1f}mm'))
        elif dist > PLANE_WARN_MM: w.append(('warn', f'距平面 {dist:.1f}mm 略偏'))
        else: w.append(('info', f'距平面 {dist:.2f}mm'))
    else:
        w.append(('info', f'仅 {npts} 点，平面检查从第 4 点起'))
    if npts >= 1:
        nq = np.array([info_new['j1_enc'], info_new['j2_enc'], info_new['j4_enc']])
        m, ci = float('inf'), -1
        for i, d in enumerate(data):
            oq = np.array([d['j1_enc'], d['j2_enc'], d['j4_enc']])
            df = float(np.linalg.norm(nq - oq))
            if df < m: m, ci = df, i+1
        extra['pose_min_diff_deg'] = m
        if m < POSE_DUP_DEG: w.append(('warn', f'姿态与第 {ci} 点差 {m:.2f}°'))
        else: w.append(('info', f'最近姿态（第 {ci}）差 {m:.2f}°'))
        nxy = P_new[:2]*1000
        m, ci = float('inf'), -1
        for i, d in enumerate(data):
            oP = np.array(d['R']) @ t_ref + np.array(d['p'])
            df = float(np.linalg.norm(nxy - oP[:2]*1000))
            if df < m: m, ci = df, i+1
        extra['xy_min_diff_mm'] = m
        if m < XY_DUP_MM: w.append(('warn', f'位置与第 {ci} 点 XY 太近（{m:.1f}mm）'))
        else: w.append(('info', f'最近 XY（第 {ci}）差 {m:.1f}mm'))
    else:
        w.append(('info', '第一点，跳过姿态/位置检查'))
    if npts >= 2:
        Pe = [np.array(d['R']) @ t_ref + np.array(d['p']) for d in data]
        z = [P[2]*1000 for P in Pe] + [P_new[2]*1000]
        zr = max(z) - min(z)
        extra['z_range_mm'] = zr
        if zr > Z_RANGE_MM: w.append(('warn', f'Z 范围 {zr:.1f}mm'))
        else: w.append(('info', f'Z 范围 {zr:.2f}mm'))
    return w, extra


def has_severe(w):
    ne = sum(1 for l, _ in w if l == 'error')
    nw = sum(1 for l, _ in w if l == 'warn')
    return ne >= 1 or nw >= 2


def print_point_info(idx, info, R, p, warnings, extra):
    print(f"\n  ┌── 第 {idx} 点 ─────────────────────────────────────┐")
    print(f"  │ j1={info['j1_enc']:+8.3f}  j2={info['j2_enc']:+8.3f}  "
          f"j3={info['j3_enc']:+8.3f}  j4={info['j4_enc']:+8.3f}  "
          f"j5={info['j5_enc']:+8.3f}")
    print(f"  │ IMU={info['imu_filtered']:+.4f}  j2_raw={info['j2_raw']:+.4f}  "
          f"j2_corr={info['j2_corr']:+.4f}")
    print(f"  │ p=({p[0]*1000:+.2f}, {p[1]*1000:+.2f}, {p[2]*1000:+.2f}) mm")
    sym = {'info': '✅', 'warn': '⚠️ ', 'error': '❌'}
    for lv, msg in warnings:
        print(f"  │ {sym[lv]} {msg}")
    if extra:
        for k, v in extra.items():
            print(f"  │   {k} = {v:.3f}")
    print("  └──────────────────────────────────────────────────┘")


def loo_validate_baseline(R_list, p_list, t_init, t_len_m):
    N = len(R_list)
    if N < 7: return []
    errs = []
    for i in range(N):
        Rt = [R_list[j] for j in range(N) if j != i]
        pt = [p_list[j] for j in range(N) if j != i]
        t_i, n_i, d_i, _ = solve_planar_numpy(Rt, pt, t_init, t_len_m)
        P = R_list[i] @ t_i + p_list[i]
        errs.append((i+1, abs(n_i @ P + d_i) * 1000))
    return errs


def loo_validate_shift(R_list, p_list, feat_list, t_init, t_len_m):
    N = len(R_list)
    if N < 10: return []
    errs = []
    for i in range(N):
        Rt = [R_list[j] for j in range(N) if j != i]
        pt = [p_list[j] for j in range(N) if j != i]
        ft = [feat_list[j] for j in range(N) if j != i]
        t_i, n_i, d_i, D_i, _ = solve_planar_with_shift(
            Rt, pt, ft, t_init, t_len_m)
        P = R_list[i] @ t_i + p_list[i] + D_i @ np.array(feat_list[i])
        errs.append((i+1, abs(n_i @ P + d_i) * 1000))
    return errs


def print_solution_baseline(name, t, n, d, residuals):
    rm = np.sqrt((np.abs(residuals)*1000)**2).mean()
    mx = np.abs(residuals).max()*1000
    print(f"\n  ── {name} ──")
    print(f"  t = ({t[0]*1000:+.4f}, {t[1]*1000:+.4f}, {t[2]*1000:+.4f}) mm")
    print(f"  |t| = {np.linalg.norm(t)*1000:.4f} mm")
    print(f"  平面倾斜：绕X {math.degrees(math.atan2(n[1], n[2])):+.3f}°  "
          f"绕Y {math.degrees(math.atan2(-n[0], n[2])):+.3f}°")
    print(f"  RMSE = {rm:.4f} mm   max = {mx:.4f} mm")


def print_solution_shift(name, t, n, d, D, residuals,
                          j2_min, j2_max, j1_range):
    rm = np.sqrt((np.abs(residuals)*1000)**2).mean()
    mx = np.abs(residuals).max()*1000
    print(f"\n  ── {name} ──")
    print(f"  t = ({t[0]*1000:+.4f}, {t[1]*1000:+.4f}, {t[2]*1000:+.4f}) mm")
    print(f"  |t| = {np.linalg.norm(t)*1000:.4f} mm")
    print(f"  平面倾斜：绕X {math.degrees(math.atan2(n[1], n[2])):+.3f}°  "
          f"绕Y {math.degrees(math.atan2(-n[0], n[2])):+.3f}°")
    print(f"  RMSE = {rm:.4f} mm   max = {mx:.4f} mm")
    K = D.shape[1]
    print(f"  D 矩阵（单位 mm，行=X/Y/Z，列=特征序号）：")
    for i, ax in enumerate(['X', 'Y', 'Z']):
        row = '  '.join(f'{D[i, k]*1000:+8.2f}' for k in range(K))
        print(f"    D[{ax}] = [ {row} ]")

    # δ 随 j2 变化曲线（选 j1 中位或 0）
    print(f"\n  δ(j2) 曲线（j1 取 {j1_range:.1f}°，从 j2={j2_min:.1f}° 到 {j2_max:.1f}°）：")
    print(f"    {'j2°':>6}  {'δ_x':>9}  {'δ_y':>9}  {'δ_z':>9}")
    for j2d in [j2_min, (j2_min+j2_max)/2, j2_max]:
        # 该 j2 下 j1 = j1_range 时的特征（仅用于展示物理量级）
        pass
    # 用 M2 的特征函数求 δ 曲线；对 M1 直接看 D[:,0]
    # 为了简化，用该点的 d 逻辑，但 M1/M2 的 D 意义不同
    # 这里简单展示 D 本身，曲线看实际点偏移更准确
    print(f"    （曲线通过逐点 δ = D·f(j1,j2) 计算，见下方逐点残差表）")


# ==================== 主流程 ====================
def main():
    rclpy.init()
    try:
        node = PlanarCalib()
    except Exception as e:
        print(f"初始化失败: {e}"); rclpy.shutdown(); return

    print("\n" + "=" * 84)
    print("  平面约束法 TCP 标定：IMU + 原点偏移补偿")
    print("=" * 84)
    print(f"  J2_OFF={J2_OFF}  J1J2_SIN={J1J2_SIN}  J5_AMP={J5_AMP}")
    print(f"  TOOL_LEN={TOOL_LEN_MM}mm  IMU_SIGN={IMU_SIGN:+.1f}")

    print("\n等待 /joint_states ...")
    t0 = time.time()
    while node.get_joint_positions() is None and time.time() - t0 < 3.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.get_joint_positions() is None:
        print("❌ 无 /joint_states"); rclpy.shutdown(); return
    print("✅ /joint_states OK")

    print("等待 /imu/data ...")
    t0 = time.time()
    while not node.is_imu_alive() and time.time() - t0 < 3.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not node.is_imu_alive():
        print("❌ 无 /imu/data"); rclpy.shutdown(); return
    print("✅ /imu/data OK")
    time.sleep(1.0)

    cal = calibrate_imu_zero(node)
    if cal is None:
        print("取消，退出"); rclpy.shutdown(); return
    node.imu_zero = cal['imu_zero']
    node.zero_phys = cal['zero_phys']
    print(f"\n  IMU 标定：imu_zero={node.imu_zero:+.4f}°  "
          f"zero_phys={node.zero_phys:+.4f}°")

    data = []
    if os.path.exists(DATA_FILE):
        try:
            data = json.load(open(DATA_FILE))
            print(f"\n已加载 {len(data)} 个历史点")
        except Exception:
            data = []

    t_init = np.array([-0.000791, -0.015324, -0.956223])

    # ============ 采集循环 ============
    while True:
        n = len(data)
        print(f"\n{'=' * 84}")
        print(f"  第 {n+1} 个点")
        print(f"{'=' * 84}")

        print("检查稳定性...")
        stable = False
        for att in range(3):
            ok, msg = check_stability(node)
            print(f"  [{att+1}/3] {msg}")
            if ok: stable = True; break
            if att < 2:
                print("  ⚠️ 未稳，2 秒后重试..."); time.sleep(2.0)
            else:
                if input("  连续 3 次未稳，强制继续？(y/n): ").strip().lower() == 'y':
                    stable = True
        if not stable:
            print("  跳过"); continue

        cmd = input("\n尖点接触桌面停稳，回车记录（q=结束）: ").strip().lower()
        if cmd == 'q': break

        node.spin_for(0.3)
        joints = node.get_joint_positions()
        if joints is None:
            print("  无 joint_states"); continue

        info = node.compute_corrected_q_fk(joints)
        res = node.call_fk_link6(info['q_fk'])
        if res is None:
            print("  FK 失败"); continue
        R, p = res

        warnings, extra = check_new_point(R, p, info, data, t_init)
        print_point_info(n+1, info, R, p, warnings, extra)

        if has_severe(warnings):
            c = input("\n  ⚠️ 问题：a=强制 / r=重采 / d=放弃: ").strip().lower()
            if c == 'r': continue
            if c == 'd': break
            if c != 'a': continue
        else:
            c = input("\n  回车接受 / r 重采 / d 放弃: ").strip().lower()
            if c == 'r': continue
            if c == 'd': break

        # 保存时把 imu 版本同时写入 R/p 和 R_imu/p_imu（兼容两种读法）
        data.append({
            'label': f'#{n+1}',
            'R': R.tolist(), 'p': p.tolist(),
            'R_imu': R.tolist(), 'p_imu': p.tolist(),
            'j1_enc': info['j1_enc'], 'j2_enc': info['j2_enc'],
            'j3_enc': info['j3_enc'], 'j4_enc': info['j4_enc'],
            'j5_enc': info['j5_enc'],
            'imu_raw': info['imu_raw'],
            'imu_filtered': info['imu_filtered'],
            'j2_raw': info['j2_raw'],
            'j2_corr': info['j2_corr'],
            'j2_corr_imu': info['j2_corr'],
            'j3_corr': info['j3_corr'],
            'j5_corr': info['j5_corr'],
            'imu_zero': node.imu_zero, 'zero_phys': node.zero_phys,
            'check_extra': extra,
        })
        json.dump(data, open(DATA_FILE, 'w'), indent=2)
        print(f"  ✅ 已保存（共 {len(data)} 点）")

    if len(data) < 8:
        print(f"\n数据太少（{len(data)} 点），至少 8")
        rclpy.shutdown(); return

    # ============ 提取数据（兼容旧格式） ============
    def get_R_p(x):
        if 'R_imu' in x:
            return np.array(x['R_imu']), np.array(x['p_imu'])
        return np.array(x['R']), np.array(x['p'])

    def get_j1_j2(x):
        j1 = x['j1_enc']
        if 'j2_corr_imu' in x:
            j2 = x['j2_corr_imu']
        elif 'j2_corr' in x:
            j2 = x['j2_corr']
        else:
            j2 = x['j2_enc'] + J2_OFF
        return j1, j2

    R_list, p_list, j1_list, j2_list = [], [], [], []
    for x in data:
        R, p = get_R_p(x)
        j1, j2 = get_j1_j2(x)
        R_list.append(R); p_list.append(p)
        j1_list.append(j1); j2_list.append(j2)

    j2_min, j2_max = min(j2_list), max(j2_list)
    j1_abs_max = max(abs(j) for j in j1_list)

    print(f"\n解算中（{len(data)} 点）...")
    print(f"  j1 范围 [{min(j1_list):+.1f}, {max(j1_list):+.1f}]°  "
          f"j2 范围 [{j2_min:.1f}, {j2_max:.1f}]°")

    # ============ M0 baseline ============
    t_m0, n_m0, d_m0, r_m0 = solve_planar_numpy(
        R_list, p_list, t_init, TOOL_LEN_M)

    # ============ M1 sin(j2) ============
    feat_m1 = [feat_sin_j2(j1_list[i], j2_list[i]) for i in range(len(data))]
    t_m1, n_m1, d_m1, D_m1, r_m1 = solve_planar_with_shift(
        R_list, p_list, feat_m1, t_init, TOOL_LEN_M)

    # ============ M2 负载方向 ============
    feat_m2 = [feat_sin_j2_dir(j1_list[i], j2_list[i]) for i in range(len(data))]
    t_m2, n_m2, d_m2, D_m2, r_m2 = solve_planar_with_shift(
        R_list, p_list, feat_m2, t_init, TOOL_LEN_M)

    print("\n" + "=" * 84)
    print("  解算结果")
    print("=" * 84)
    print_solution_baseline("M0：无偏移（baseline）", t_m0, n_m0, d_m0, r_m0)
    print_solution_shift("M1：sin(j2) 偏移（3 参数）",
                          t_m1, n_m1, d_m1, D_m1, r_m1,
                          j2_min, j2_max, j1_abs_max)
    print_solution_shift("M2：sin(j2)·方向 偏移（9 参数）",
                          t_m2, n_m2, d_m2, D_m2, r_m2,
                          j2_min, j2_max, j1_abs_max)

    # ============ 逐点残差对比 ============
    print("\n" + "=" * 84)
    print("  逐点残差对比（mm）")
    print("=" * 84)
    print(f"  {'#':>4}{'j1':>8}{'j2':>8}{'j4':>8}"
          f"{'|r_M0|':>10}{'|r_M1|':>10}{'|r_M2|':>10}"
          f"{'M1-M0':>10}{'M2-M0':>10}")
    print("  " + "-" * 76)
    for i, x in enumerate(data):
        r0 = abs(r_m0[i])*1000
        r1 = abs(r_m1[i])*1000
        r2 = abs(r_m2[i])*1000
        print(f"  {i+1:>4}{j1_list[i]:>+8.2f}{j2_list[i]:>+8.2f}"
              f"{x['j4_enc']:>+8.2f}"
              f"{r0:>10.3f}{r1:>10.3f}{r2:>10.3f}"
              f"{r1-r0:>+10.3f}{r2-r0:>+10.3f}")

    # ============ LOO ============
    print("\n" + "=" * 84)
    print("  LOO 验证")
    print("=" * 84)
    loo_m0 = loo_validate_baseline(R_list, p_list, t_init, TOOL_LEN_M)
    loo_m1 = loo_validate_shift(R_list, p_list, feat_m1, t_init, TOOL_LEN_M)
    loo_m2 = loo_validate_shift(R_list, p_list, feat_m2, t_init, TOOL_LEN_M)
    if loo_m0:
        e0 = np.array([e for _, e in loo_m0])
        print(f"  M0：均值 {e0.mean():.3f}mm  最大 {e0.max():.3f}mm")
    if loo_m1:
        e1 = np.array([e for _, e in loo_m1])
        print(f"  M1：均值 {e1.mean():.3f}mm  最大 {e1.max():.3f}mm")
    if loo_m2:
        e2 = np.array([e for _, e in loo_m2])
        print(f"  M2：均值 {e2.mean():.3f}mm  最大 {e2.max():.3f}mm")

    # ============ 物理量级检查 ============
    print("\n" + "=" * 84)
    print("  物理量级检查")
    print("=" * 84)
    # M1：j2 从最小到最大，δ 变化量
    if len(feat_m1[0]) == 1:
        dx = (D_m1[0, 0] * (math.sin(math.radians(j2_max))
                            - math.sin(math.radians(j2_min)))) * 1000
        dy = (D_m1[1, 0] * (math.sin(math.radians(j2_max))
                            - math.sin(math.radians(j2_min)))) * 1000
        dz = (D_m1[2, 0] * (math.sin(math.radians(j2_max))
                            - math.sin(math.radians(j2_min)))) * 1000
        print(f"  M1：j2 从 {j2_min:.1f}° → {j2_max:.1f}°，δ 变化：")
        print(f"    δ_x: {dx:+.2f} mm   δ_y: {dy:+.2f} mm   δ_z: {dz:+.2f} mm")
        print(f"  （你的物理预期：δ_x ≈ -5 ~ -10mm，δ_z ≈ 负值）")

    # ============ 推荐 ============
    print("\n" + "=" * 84)
    print("  推荐")
    print("=" * 84)
    rm0 = np.sqrt((np.abs(r_m0)*1000)**2).mean()
    rm1 = np.sqrt((np.abs(r_m1)*1000)**2).mean()
    rm2 = np.sqrt((np.abs(r_m2)*1000)**2).mean()
    print(f"  训练 RMSE：M0={rm0:.3f}mm  M1={rm1:.3f}mm  M2={rm2:.3f}mm")
    if loo_m0:
        print(f"  LOO 均值：  M0={e0.mean():.3f}mm  "
              + (f"M1={e1.mean():.3f}mm  " if loo_m1 else "")
              + (f"M2={e2.mean():.3f}mm" if loo_m2 else ""))

    best_name, best_t = 'M0', t_m0
    best_rmse = rm0
    if rm1 < best_rmse:
        best_name, best_t, best_rmse = 'M1', t_m1, rm1
    if rm2 < best_rmse:
        best_name, best_t, best_rmse = 'M2', t_m2, rm2

    print(f"\n  推荐：{best_name}  (RMSE={best_rmse:.3f}mm)")
    print(f"\n  URDF:")
    print(f'    <origin xyz="{best_t[0]:.6f} {best_t[1]:.6f} '
          f'{best_t[2]:.6f}" rpy="0 0 0" />')

    print(f"\n  判读建议：")
    print(f"    • 若 M1/M2 相对 M0 的 RMSE 降低 <10%：偏移模型在拟合噪声，")
    print(f"      不要采用，用 M0 的 t。")
    print(f"    • 若 M1 的 δ_x 落在 -5 ~ -10mm 且 M1 RMSE 明显下降：")
    print(f"      弹性杆模型成立，采用 M1。")
    print(f"    • 若 M2 RMSE 更小且 LOO 也小：采用 M2（力矩方向随 j1 转）。")

    rclpy.shutdown()


if __name__ == '__main__':
    main()
