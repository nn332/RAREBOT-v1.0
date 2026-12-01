#!/usr/bin/env python3
"""手眼标定：尖点接触法（4点法）

v4 改动：
- collect_one_position 支持 r=重采本点 / q=整组放弃
- IMU 稳定性阈值 0.05°
- wait_stable()：settle 1.5s + 连续 2×0.5s IMU/关节稳定
- 内参 2026-10-31 标定值（fx=736）
- FK 用 link6 + TOOL_T（24点 TCP）
- 修 Wayland/Qt setMouseCallback 问题
"""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'xcb')

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from moveit_msgs.srv import GetPositionFK
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
import cv2
import numpy as np
import json
import time
import math


# ===== 物体尺寸（米）=====
OBJ_W = 0.90
OBJ_L = 0.45

# ===== 期望的三维直线距离（mm） =====
EXPECT_LONG = 900.0
EXPECT_SHORT = 450.0
EXPECT_DIAG = 1006.0
TOL = 20.0

# ===== 相机内参（2026-10-31 重新标定）=====
K = np.array([
    [736.071693, 0.0, 621.892771],
    [0.0, 739.307270, 369.468977],
    [0.0, 0.0, 1.0]
], dtype=np.float32)
DIST = np.array([0.13402329, -0.26260393, -0.00192636,
                 -0.00291790, 0.11255204], dtype=np.float32)

# ===== TCP（24点标定结果，单位米）=====
TOOL_T = np.array([-0.011790, -0.011140, -0.955610])

# ===== IMU 修正参数 =====
IMU_SIGN = -1.0
J2_OFF = 2.0
J1_SIN = 0.0
J1_COS = 0.0
J1J2_SIN = 3.13
J3_DEFORM = 0.0
J3_PHASE = 0.0
J5_AMP = 0.0

IMU_CAL_FILE = os.path.expanduser('~/ros2_ws/imu_cal.json')
IMU_TIMEOUT_SEC = 3.0

# ===== 稳定性检查参数 =====
STAB_TOL_IMU = 0.05
STAB_TOL_JOINT = 0.10
STAB_WIN = 0.5
STAB_NEED = 2
STAB_TIMEOUT = 20.0
STAB_SETTLE = 1.5

DATA_FILE = os.path.expanduser('~/ros2_ws/handeye_data.json')
OUT_FILE = os.path.expanduser('~/ros2_ws/T_base_cam_touch.json')
WINDOW = "Handeye Calib"


class HandeyeCalib(Node):
    def __init__(self):
        super().__init__('handeye_calib')

        # ===== FK 服务 =====
        self.fk_client = self.create_client(GetPositionFK, '/compute_fk')
        print("等待 /compute_fk ...")
        t0 = time.time()
        while time.time() - t0 < 30.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.fk_client.service_is_ready():
                print(f"✅ /compute_fk 就绪（{time.time()-t0:.1f}s）")
                break
        if not self.fk_client.service_is_ready():
            raise RuntimeError("compute_fk 不可用")

        # ===== 关节 =====
        self.latest_joints = None
        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.joint_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_cb, qos)

        # ===== IMU =====
        self.imu_raw_pitch = None
        self.imu_filtered_pitch = None
        self.imu_valid = False
        self.last_imu_time = 0.0
        self.imu_zero = None
        self.zero_phys = None
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self.imu_cb, 10)

        if os.path.exists(IMU_CAL_FILE):
            try:
                cal = json.load(open(IMU_CAL_FILE))
                self.imu_zero = cal['imu_zero']
                self.zero_phys = cal['zero_phys']
                print(f"✅ IMU 标定：imu_zero={self.imu_zero:+.4f}°, "
                      f"zero_phys={self.zero_phys:+.4f}°")
            except Exception as e:
                print(f"⚠️ 读 imu_cal.json 失败：{e}")
        else:
            print(f"⚠️ 找不到 {IMU_CAL_FILE}，j2 将用纯编码器（不推荐）")

        # ===== 相机 =====
        self.cap = cv2.VideoCapture(0)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        if not self.cap.isOpened():
            raise RuntimeError("无法打开 USB 相机 0")
        ok, frame = self.cap.read()
        if ok:
            print(f"✅ 相机分辨率：{frame.shape[1]}×{frame.shape[0]}")

        self.points = []
        print(f"✅ 内参：fx={K[0,0]:.2f} fy={K[1,1]:.2f} "
              f"cx={K[0,2]:.2f} cy={K[1,2]:.2f}")
        print(f"✅ TCP：({TOOL_T[0]*1000:.2f}, {TOOL_T[1]*1000:.2f}, "
              f"{TOOL_T[2]*1000:.2f}) mm")
        print(f"✅ 稳定性阈值：IMU {STAB_TOL_IMU}°, 关节 {STAB_TOL_JOINT}°")

    def spin_for(self, duration=0.3):
        t0 = time.time()
        while time.time() - t0 < duration and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)

    def joint_cb(self, msg):
        self.latest_joints = msg

    def imu_cb(self, msg):
        q = msg.orientation
        sp = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
        pd = math.degrees(math.asin(sp))
        self.imu_raw_pitch = pd
        if self.imu_filtered_pitch is None:
            self.imu_filtered_pitch = pd
        else:
            a = 0.05
            self.imu_filtered_pitch = (1 - a) * self.imu_filtered_pitch + a * pd
        self.imu_valid = True
        self.last_imu_time = time.time()

    def is_imu_alive(self):
        return (self.imu_valid and self.imu_filtered_pitch is not None
                and (time.time() - self.last_imu_time) < IMU_TIMEOUT_SEC)

    def get_j2_phys_deg(self, n=20):
        if self.imu_zero is None or not self.is_imu_alive():
            return None
        vals = []
        for _ in range(n):
            rclpy.spin_once(self, timeout_sec=0.03)
            if self.imu_filtered_pitch is not None:
                vals.append(self.zero_phys + IMU_SIGN *
                            (self.imu_filtered_pitch - self.imu_zero))
        return float(np.mean(vals)) if vals else None

    def get_joint_positions(self):
        if self.latest_joints is None:
            return None
        names = list(self.latest_joints.name)
        pos = list(self.latest_joints.position)
        if len(names) < 6 or len(pos) < 6:
            return None
        result = []
        for n in ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']:
            if n not in names:
                return None
            result.append(pos[names.index(n)])
        return result

    def wait_stable(self, timeout=STAB_TIMEOUT, tol_imu=STAB_TOL_IMU,
                    tol_joint=STAB_TOL_JOINT, win=STAB_WIN, need=STAB_NEED,
                    settle=STAB_SETTLE):
        t0 = time.time()
        while time.time() - t0 < settle:
            rclpy.spin_once(self, timeout_sec=0.05)

        t_start = time.time()
        good = 0
        last_imu = float('inf')
        last_joint = float('inf')
        while time.time() - t_start < timeout:
            imu_vals = []
            joint_vals = []
            t1 = time.time()
            while time.time() - t1 < win:
                rclpy.spin_once(self, timeout_sec=0.02)
                if self.imu_filtered_pitch is not None:
                    imu_vals.append(self.imu_filtered_pitch)
                j = self.get_joint_positions()
                if j is not None:
                    joint_vals.append(j)
            if len(imu_vals) < 5 or len(joint_vals) < 5:
                good = 0
                continue
            imu_rng = max(imu_vals) - min(imu_vals)
            joint_rng_rad = 0.0
            for k in range(5):
                col = [v[k] for v in joint_vals]
                joint_rng_rad = max(joint_rng_rad, max(col) - min(col))
            joint_rng_deg = math.degrees(joint_rng_rad)
            last_imu = imu_rng
            last_joint = joint_rng_deg
            if imu_rng <= tol_imu and joint_rng_deg <= tol_joint:
                good += 1
                if good >= need:
                    return True, time.time() - t_start, imu_rng, joint_rng_deg
            else:
                good = 0
        return False, time.time() - t_start, last_imu, last_joint

    def call_fk(self):
        """稳定性检查 + IMU 修正 + FK，返回尖点在 base 下的位置（mm）"""
        print(f"  检查稳定性（settle={STAB_SETTLE}s, "
              f"tol_imu={STAB_TOL_IMU}°, tol_joint={STAB_TOL_JOINT}°, "
              f"{STAB_NEED}×{STAB_WIN}s, 最长 {STAB_TIMEOUT}s）...")
        ok_stab, el, imu_r, joint_r = self.wait_stable()
        if not ok_stab:
            print(f"  ⚠️ {el:.1f}s 内未稳定："
                  f"IMU range={imu_r:.4f}°, 关节 range={joint_r:.4f}°")
            ans = input("    a=强制记录 / r=跳过本点: ").strip().lower()
            if ans == 'r':
                return None
        else:
            print(f"  ✅ 稳定：{el:.1f}s, "
                  f"IMU range={imu_r:.4f}°, 关节 range={joint_r:.4f}°")

        self.spin_for(0.3)
        joints = self.get_joint_positions()
        if joints is None:
            print("  未收到 /joint_states")
            return None

        j1_rad = joints[0]
        j2_enc_deg = math.degrees(joints[1])
        j2_phys = self.get_j2_phys_deg(20)
        used_imu = j2_phys is not None
        if not used_imu:
            j2_phys = j2_enc_deg
            print("  ⚠️ IMU 无数据，j2 用纯编码器")

        s1 = math.sin(j1_rad)
        s2 = math.sin(math.radians(j2_phys))
        j2_corr_deg = j2_phys + J2_OFF - J1J2_SIN * s1 * s2

        q_corr = list(joints)
        q_corr[1] = math.radians(j2_corr_deg)

        req = GetPositionFK.Request()
        req.header.frame_id = 'base_link'
        req.fk_link_names = ['link6']
        req.robot_state.joint_state.name = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
        req.robot_state.joint_state.position = q_corr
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
        pose = r.pose_stamped[0].pose
        p6 = np.array([pose.position.x, pose.position.y, pose.position.z])
        q = pose.orientation
        x, y, z, w = q.x, q.y, q.z, q.w
        R6 = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ])
        p_tip = R6 @ TOOL_T + p6

        print(f"    j2_enc={j2_enc_deg:+.2f}°  j2_phys={j2_phys:+.2f}°  "
              f"j2_corr={j2_corr_deg:+.2f}°  Δ={j2_corr_deg-j2_enc_deg:+.2f}°  "
              f"(IMU {'✅' if used_imu else '❌'})")
        return p_tip * 1000.0

    def mouse_cb(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            if len(self.points) < 4:
                self.points.append((x, y))
                print(f"  点 {len(self.points)}: ({x},{y})")
        elif event == cv2.EVENT_RBUTTONDOWN:
            if self.points:
                self.points.pop()
                print(f"  撤销 -> 剩 {len(self.points)} 点")

    def annotate_top_face(self):
        self.points = []
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW, 1400, 800)

        ret, frame = self.cap.read()
        if ret:
            cv2.imshow(WINDOW, frame)
            cv2.waitKey(50)
        cv2.setMouseCallback(WINDOW, self.mouse_cb)

        print("\n请点选物体顶面 4 个角点（绕一圈，顺序 1→2→3→4）")
        print(f"  ⚠️ 点 1→2 沿 {OBJ_W*1000:.0f}mm 长边，点 2→3 沿 {OBJ_L*1000:.0f}mm 短边")
        print("  左键添加，右键撤销，'s' 确认，'r' 重置，'q' 取消")

        while True:
            ret, frame = self.cap.read()
            if not ret:
                continue
            img = frame.copy()

            for i, (x, y) in enumerate(self.points):
                cv2.circle(img, (x, y), 5, (0, 0, 255), -1)
                cv2.putText(img, str(i + 1), (x + 10, y - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            if len(self.points) == 4:
                pts = np.array(self.points, np.int32)
                cv2.polylines(img, [pts], True, (0, 255, 0), 2)

            tip = f"points: {len(self.points)}/4  L:add  R:undo  s:save  r:reset  q:quit"
            cv2.putText(img, tip, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
            cv2.putText(img, tip, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)

            cv2.imshow(WINDOW, img)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('s') and len(self.points) == 4:
                break
            elif key == ord('r'):
                self.points = []
            elif key == ord('q'):
                cv2.destroyWindow(WINDOW)
                return None

        cv2.destroyWindow(WINDOW)

        img_top = np.array(self.points, dtype=np.float32).reshape(-1, 2)
        d12 = np.linalg.norm(img_top[1] - img_top[0])
        d23 = np.linalg.norm(img_top[2] - img_top[1])
        d34 = np.linalg.norm(img_top[3] - img_top[2])
        d41 = np.linalg.norm(img_top[0] - img_top[3])
        print(f"\n  [图像自检] 像素边长: 1-2={d12:.1f}, 2-3={d23:.1f}, "
              f"3-4={d34:.1f}, 4-1={d41:.1f}")

        if d12 < d23 or d34 < d41:
            print("  ⚠️ 长边比短边还短！点选顺序或位置错了")
            if input("  仍要继续？(y/n): ").strip().lower() != 'y':
                return None

        w, l = OBJ_W * 1000, OBJ_L * 1000
        obj_top = np.array([
            [-w / 2, -l / 2, 0],
            [w / 2, -l / 2, 0],
            [w / 2, l / 2, 0],
            [-w / 2, l / 2, 0],
        ], dtype=np.float32)

        ok, rvec, tvec = cv2.solvePnP(obj_top, img_top, K, DIST,
                                      flags=cv2.SOLVEPNP_SQPNP)
        if not ok:
            print("PnP 失败")
            return None
        rvec, tvec = cv2.solvePnPRefineLM(obj_top, img_top, K, DIST, rvec, tvec)
        R, _ = cv2.Rodrigues(rvec)
        p_cam = (R @ obj_top.T).T + tvec.ravel()

        reproj, _ = cv2.projectPoints(obj_top, rvec, tvec, K, DIST)
        errs = np.linalg.norm(img_top - reproj.reshape(-1, 2), axis=1)
        print(f"  [PnP] 重投影：平均 {errs.mean():.2f}px, max {errs.max():.2f}px")
        if errs.max() > 5:
            print("  ⚠️ 误差偏大")
            if input("  继续？(y/n): ").strip().lower() != 'y':
                return None

        print(f"  p_cam (4点) mm:")
        for i, p in enumerate(p_cam):
            print(f"    {i+1}: ({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f})")

        centroid = np.mean(p_cam, axis=0)
        u, s, vh = np.linalg.svd(p_cam - centroid)
        normal = vh[2, :]
        distances = np.abs(np.dot(p_cam - centroid, normal))
        max_dist = max(distances)
        print(f"  [共面性] 最大偏差 = {max_dist:.1f} mm")
        if max_dist > 15.0:
            print("  ⚠️ 严重不共面")
            if input("  仍要继续？(y/n): ").strip().lower() != 'y':
                return None

        return p_cam

    def check_4point_geometry(self, P_base):
        P = P_base
        d12 = np.linalg.norm(P[1] - P[0])
        d23 = np.linalg.norm(P[2] - P[1])
        d34 = np.linalg.norm(P[3] - P[2])
        d41 = np.linalg.norm(P[0] - P[3])
        d13 = np.linalg.norm(P[2] - P[0])
        d24 = np.linalg.norm(P[3] - P[1])

        print("\n  ===== p_base 4点几何检查 =====")
        print(f"  1-2 (长边): {d12:7.1f}  (期望 {EXPECT_LONG:.0f} ±{TOL:.0f})")
        print(f"  2-3 (短边): {d23:7.1f}  (期望 {EXPECT_SHORT:.0f} ±{TOL:.0f})")
        print(f"  3-4 (长边): {d34:7.1f}  (期望 {EXPECT_LONG:.0f} ±{TOL:.0f})")
        print(f"  4-1 (短边): {d41:7.1f}  (期望 {EXPECT_SHORT:.0f} ±{TOL:.0f})")
        print(f"  对角线 1-3: {d13:7.1f}   2-4: {d24:7.1f}")

        problems = []
        if abs(d12 - EXPECT_LONG) > TOL: problems.append(f"1-2 偏差 {d12-EXPECT_LONG:+.0f}mm")
        if abs(d23 - EXPECT_SHORT) > TOL: problems.append(f"2-3 偏差 {d23-EXPECT_SHORT:+.0f}mm")
        if abs(d34 - EXPECT_LONG) > TOL: problems.append(f"3-4 偏差 {d34-EXPECT_LONG:+.0f}mm")
        if abs(d41 - EXPECT_SHORT) > TOL: problems.append(f"4-1 偏差 {d41-EXPECT_SHORT:+.0f}mm")
        if abs(d13 - d24) > 20.0: problems.append(f"对角差 {abs(d13-d24):.0f}mm > 20mm")

        if problems:
            print("\n  ⚠️ 几何异常:")
            for p in problems:
                print(f"      - {p}")
            return False
        print("\n  ✅ 几何检查通过")
        return True

    def collect_one_position(self):
        p_cam = self.annotate_top_face()
        if p_cam is None:
            return None

        p_base = []
        for i in [1, 2, 3, 4]:
            # 每个角点用 while True 包裹，允许重采
            while True:
                input(f"\n>>> 用机器人尖点接触角点 {i}，停稳后按回车记录...")
                time.sleep(0.3)
                pb = self.call_fk()
                if pb is None:
                    print("  本点跳过，整组作废（4 点需同一组物体）")
                    return None
                print(f"    p_base = ({pb[0]:.2f}, {pb[1]:.2f}, {pb[2]:.2f}) mm")

                action = None
                while True:
                    ans = input("    👉 y=补偿 / n=确认 / r=重采本点 / q=整组放弃: ").strip().lower()
                    if ans == 'n' or ans == '':
                        action = 'ok'
                        break
                    elif ans == 'y':
                        comp_str = input("      偏差 (dx dy dz mm): ").strip()
                        try:
                            parts = [float(x) for x in comp_str.replace(',', ' ').split()]
                            if len(parts) == 3:
                                pb[0] += parts[0]
                                pb[1] += parts[1]
                                pb[2] += parts[2]
                                print(f"      补偿后 p_base = ({pb[0]:.2f}, {pb[1]:.2f}, {pb[2]:.2f}) mm")
                                action = 'ok'
                                break
                            else:
                                print("      ⚠️ 需要 3 个数字")
                        except ValueError:
                            print("      ⚠️ 解析失败")
                    elif ans == 'r':
                        action = 'retry'
                        break
                    elif ans == 'q':
                        print("  整组放弃")
                        return None
                    else:
                        print("      请输入 y / n / r / q")

                if action == 'ok':
                    p_base.append(pb)
                    print(f"    ✅ 角点 {i} 已记录，继续下一个")
                    break
                else:
                    print(f"    🔄 重采角点 {i}")

        p_base = np.array(p_base)
        ok = self.check_4point_geometry(p_base)
        if not ok:
            ans = input("\n  仍要保存这一组？(y=保存 / 其他=放弃): ").strip().lower()
            if ans != 'y':
                return None

        return p_cam, p_base

    def solve(self, P_cam, P_base):
        assert P_cam.shape == P_base.shape
        n = P_cam.shape[0]
        if n < 3:
            print("至少需要 3 个点")
            return None, None

        c_cam = P_cam.mean(axis=0)
        c_base = P_base.mean(axis=0)

        A = P_cam - c_cam
        B = P_base - c_base

        H = A.T @ B
        U, S, Vt = np.linalg.svd(H)
        d = np.sign(np.linalg.det(Vt.T @ U.T))
        D = np.diag([1.0, 1.0, d])
        R_new = Vt.T @ D @ U.T
        t_new = c_base - R_new @ c_cam

        pred = (R_new @ P_cam.T).T + t_new
        err = np.linalg.norm(pred - P_base, axis=1)

        print(f"\n===== 求解结果（Kabsch） =====")
        print(f"点对数: {n}")
        print(f"RMSE = {np.sqrt((err ** 2).mean()):.2f} mm")
        print(f"max  = {err.max():.2f} mm")
        print(f"每点误差 (mm): {[f'{e:.1f}' for e in err]}")

        thr = max(3.0 * np.sqrt((err ** 2).mean()), 5.0)
        mask = err < thr
        if mask.sum() >= 3 and mask.sum() < n:
            print(f"\n剔除 {n - mask.sum()} 个粗差点后重解...")
            return self.solve(P_cam[mask], P_base[mask])

        T = np.eye(4)
        T[:3, :3] = R_new
        T[:3, 3] = t_new / 1000.0

        rvec_out, _ = cv2.Rodrigues(R_new)
        rpy_deg = np.degrees(rvec_out.flatten())

        print(f"\n{'='*60}\n  T_base_cam（4×4）\n{'='*60}")
        print(T)
        print(f"\n  平移 (m)：x={T[0,3]:+.4f}  y={T[1,3]:+.4f}  z={T[2,3]:+.4f}")
        print(f"  旋转 rpy (deg)：rx={rpy_deg[0]:+.2f}  "
              f"ry={rpy_deg[1]:+.2f}  rz={rpy_deg[2]:+.2f}")

        print(f"\n  方向验证（+X +Y -Z）：")
        print(f"    t_x={T[0,3]:+.3f}: {'✅' if T[0,3] > 0 else '❌'}")
        print(f"    t_y={T[1,3]:+.3f}: {'✅' if T[1,3] > 0 else '❌'}")
        print(f"    t_z={T[2,3]:+.3f}: {'✅' if T[2,3] < 0 else '❌'}")

        json.dump({
            'T_base_cam': T.tolist(),
            'R': R_new.tolist(),
            't': T[:3, 3].tolist(),
            'rvec': rvec_out.flatten().tolist(),
            'n_points': int(n),
            'rmse_mm': float(np.sqrt((err ** 2).mean())),
            'max_err_mm': float(err.max()),
        }, open(OUT_FILE, 'w'), indent=2)
        print(f"\n已保存：{OUT_FILE}")

        print(f"\n【复制下面到 build_handeye_matrix】")
        print(f"    R_cam2base = np.array({R_new.tolist()})")
        print(f"    t_cam2base = np.array({T[:3, 3].tolist()})")

        return R_new, T[:3, 3]


def main():
    rclpy.init()
    try:
        node = HandeyeCalib()
    except Exception as e:
        print(f"初始化失败: {e}")
        rclpy.shutdown()
        return

    if os.path.exists(DATA_FILE):
        with open(DATA_FILE) as f:
            data = json.load(f)
        all_p_cam = [np.array(d) for d in data.get('p_cam', [])]
        all_p_base = [np.array(d) for d in data.get('p_base', [])]
        print(f"已加载 {len(all_p_cam)} 组历史数据")
        if all_p_cam and 'meta' in data:
            old_fx = data['meta'].get('K', [[0]])[0][0]
            if abs(old_fx - K[0,0]) > 1.0:
                print(f"⚠️ 历史数据用内参 fx={old_fx:.1f}，当前用 fx={K[0,0]:.1f}")
                print(f"   旧数据不能混用！建议删除 {DATA_FILE} 重采")
                if input("  继续（会混用）？(y/n): ").strip().lower() != 'y':
                    rclpy.shutdown(); return
    else:
        all_p_cam = []
        all_p_base = []

    while True:
        print(f"\n===== 采集第 {len(all_p_cam) + 1} 组 =====")
        input("把物体放到工作区后按回车开始...")
        result = node.collect_one_position()
        if result is None:
            print("本组采集失败，跳过")
            continue
        p_cam, p_base = result
        all_p_cam.append(p_cam)
        all_p_base.append(p_base)

        with open(DATA_FILE, 'w') as f:
            json.dump({
                'p_cam': [p.tolist() for p in all_p_cam],
                'p_base': [p.tolist() for p in all_p_base],
                'meta': {
                    'K': K.tolist(),
                    'DIST': DIST.flatten().tolist(),
                    'TOOL_T': TOOL_T.tolist(),
                    'OBJ_W': OBJ_W,
                    'OBJ_L': OBJ_L,
                    'IMU_ZERO': node.imu_zero,
                    'ZERO_PHYS': node.zero_phys,
                    'J2_OFF': J2_OFF,
                    'J1J2_SIN': J1J2_SIN,
                    'STAB_TOL_IMU': STAB_TOL_IMU,
                    'STAB_TOL_JOINT': STAB_TOL_JOINT,
                    'timestamp': time.time(),
                }
            }, f, indent=2)
        print(f"✅ 已保存，累计 {len(all_p_cam)} 组")

        ans = input("继续采集？(y=继续 / n=求解退出): ").strip().lower()
        if ans != 'y':
            break

    if len(all_p_cam) < 3:
        print("数据太少，至少 3 组（12 个点）")
        node.destroy_node()
        rclpy.shutdown()
        return

    P_cam = np.vstack(all_p_cam)
    P_base = np.vstack(all_p_base)
    node.solve(P_cam, P_base)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
