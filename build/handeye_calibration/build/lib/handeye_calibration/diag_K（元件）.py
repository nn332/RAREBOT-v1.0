#!/usr/bin/env python3
"""点选4点 → 算目标角点 → 移动到目标角点上方 2cm

当前验证：目标设为点选平面的第 1 个角点（TARGET_CORNER_INDEX=1）
"""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'xcb')

import sys
import time
import math
import json

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from geometry_msgs.msg import PoseStamped, Quaternion
from moveit_msgs.srv import GetPositionFK, GetPositionIK, GetMotionPlan
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint
from rclpy.action import ActionClient

import cv2
import numpy as np

# ============================================================
FORCE_REFIT = '--refit' in sys.argv
DEBUG = '--debug' in sys.argv

# ============================================================
# ★ 目标角点选择（0=角点1, 1=角点2, 2=角点3, 3=角点4）
TARGET_CORNER_INDEX = 3

T_BASE_CAM = np.array([
    [ 0.05976023, -0.54185450,  0.83834505,  0.11076374],
    [-0.99287748,  0.05445037,  0.10596921,  0.19349263],
    [-0.10306809, -0.83870666, -0.53474116, -0.16782232],
    [ 0.00000000,  0.00000000,  0.00000000,  1.00000000]
])

K = np.array([
    [736.071693, 0.0, 621.892771],
    [0.0, 739.307270, 369.468977],
    [0.0, 0.0, 1.0]
], dtype=np.float32)
DIST = np.array([0.13402329, -0.26260393, -0.00192636,
                 -0.00291790, 0.11255204], dtype=np.float32)

OBJ_W = 0.90
OBJ_L = 0.45
TOOL_T = np.array([-0.011790, -0.011140, -0.955610])

JOINT_NAMES = ['j1', 'j2', 'j3', 'j4', 'j5']
GROUP_NAME = "arm"
END_EFFECTOR_LINK = "tool_tip"
BASE_FRAME = "base_link"

SAFE_LIFT_M = 0.10
CORNER_LIFT_M = 0.02
MAX_ITER = 6
TOL_MM = 5.0

MODEL_FILE = os.path.expanduser('~/ros2_ws/j2_model.json')
PLANAR_FILE = os.path.expanduser('~/ros2_ws/planar_data.json')
BAD_LABELS = {'#8', '#13', '#26', '#27'}

WINDOW = "Pick Center"

LOG_FILE = f'/tmp/pick_plan_{time.strftime("%Y%m%d_%H%M%S")}.log'
_log_fp = None


def log(msg, to_screen=True):
    if to_screen:
        print(msg, flush=True)
    if _log_fp is not None:
        _log_fp.write(msg + '\n')
        _log_fp.flush()


def dlog(msg):
    if DEBUG:
        print(msg, flush=True)
    if _log_fp is not None:
        _log_fp.write(msg + '\n')
        _log_fp.flush()


# ============================================================
# 1. Δj2 模型
# ============================================================
def fit_j2_model():
    if os.path.exists(MODEL_FILE) and not FORCE_REFIT:
        m = json.load(open(MODEL_FILE))
        log(f"✅ 加载模型：{MODEL_FILE}  残差 std={m['resid_std']:.3f}°")
        log(f"   coef = {[f'{c:+.4f}' for c in m['coef']]}")
        return np.array(m['coef'])

    if not os.path.exists(PLANAR_FILE):
        log(f"❌ 找不到 {PLANAR_FILE}")
        return None

    data = json.load(open(PLANAR_FILE))
    j1s, j2encs, dj2s = [], [], []
    for d in data:
        label = d.get('label', '?')
        if label in BAD_LABELS:
            continue
        j1 = d.get('j1_enc', d.get('j1_enc_raw'))
        j2enc = d.get('j2_enc', d.get('j2_enc_raw'))
        j2corr = d.get('j2_corr', d.get('j2_corr_imu'))
        if None in (j1, j2enc, j2corr):
            continue
        j1s.append(float(j1))
        j2encs.append(float(j2enc))
        dj2s.append(float(j2corr) - float(j2enc))

    if len(j1s) < 8:
        log(f"❌ 有效样本太少（{len(j1s)}）")
        return None

    j1r = np.radians(np.array(j1s))
    j2r = np.radians(np.array(j2encs))
    y = np.array(dj2s)
    A = np.column_stack([
        np.ones_like(j1r),
        np.sin(j1r), np.cos(j1r),
        np.sin(j2r), np.cos(j2r),
    ])
    coef, *_ = np.linalg.lstsq(A, y, rcond=None)
    resid = y - A @ coef

    log(f"✅ 拟合完成 {len(y)} 点  std={resid.std():.3f}°  "
        f"max={np.abs(resid).max():.3f}°")
    log(f"   coef = {[f'{c:+.4f}' for c in coef]}")

    json.dump({
        'coef': coef.tolist(), 'n': len(y),
        'resid_std': float(resid.std()),
        'resid_max': float(np.abs(resid).max()),
    }, open(MODEL_FILE, 'w'), indent=2)
    return coef


def j2_corr_model(j1_deg, j2_enc_deg, coef):
    j1 = np.radians(j1_deg)
    j2 = np.radians(j2_enc_deg)
    dj2 = (coef[0]
           + coef[1] * np.sin(j1) + coef[2] * np.cos(j1)
           + coef[3] * np.sin(j2) + coef[4] * np.cos(j2))
    return j2_enc_deg + dj2


def R_to_quat(R):
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return Quaternion(x=x, y=y, z=z, w=w)


# ============================================================
# 2. ROS 节点
# ============================================================
class Node6D(Node):
    def __init__(self, j2_coef):
        super().__init__('pick_with_imu')
        self.j2_coef = j2_coef

        self.latest_joints = None
        self.create_subscription(JointState, '/joint_states', self.joint_cb, 10)

        self.imu_pitch = None
        self.last_imu = 0.0
        self.create_subscription(Imu, '/imu/data', self.imu_cb, 10)

        self.fk_client = self.create_client(GetPositionFK, '/compute_fk')
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.plan_client = self.create_client(GetMotionPlan, '/plan_kinematic_path')

        log("等待服务 ...")
        t0 = time.time()
        while time.time() - t0 < 30.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            if (self.fk_client.service_is_ready()
                    and self.ik_client.service_is_ready()
                    and self.plan_client.service_is_ready()):
                break
        if not self.fk_client.service_is_ready():
            raise RuntimeError("/compute_fk 不可用")
        if not self.ik_client.service_is_ready():
            raise RuntimeError("/compute_ik 不可用")
        if not self.plan_client.service_is_ready():
            raise RuntimeError("/plan_kinematic_path 不可用")
        log("✅ /compute_fk + /compute_ik + /plan_kinematic_path 就绪")

        self.cap = cv2.VideoCapture(0)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        if not self.cap.isOpened():
            raise RuntimeError("无法打开 USB 相机 0")
        ret, frame = self.cap.read()
        if ret:
            log(f"✅ 相机 {frame.shape[1]}×{frame.shape[0]}")

        self.points = []

        log("等待 /joint_states ...")
        t0 = time.time()
        while self.get_q_enc_5() is None and time.time() - t0 < 10.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.get_q_enc_5() is None:
            raise RuntimeError("/joint_states 10s 内未就绪")
        q_now = self.get_q_enc_5()
        log(f"✅ /joint_states OK")
        log(f"   当前关节(度)：{[f'{math.degrees(v):+.2f}' for v in q_now]}")

    def joint_cb(self, msg):
        self.latest_joints = msg

    def imu_cb(self, msg):
        q = msg.orientation
        sp = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
        self.imu_pitch = math.degrees(math.asin(sp))
        self.last_imu = time.time()

    def get_q_enc_5(self):
        if self.latest_joints is None:
            return None
        names = list(self.latest_joints.name)
        pos = list(self.latest_joints.position)
        out = []
        for n in JOINT_NAMES:
            if n not in names:
                return None
            out.append(pos[names.index(n)])
        return np.array(out)

    def fk_link6(self, q_5):
        q6 = list(q_5) + [0.0]
        req = GetPositionFK.Request()
        req.header.frame_id = BASE_FRAME
        req.fk_link_names = ['link6']
        req.robot_state.joint_state.name = JOINT_NAMES + ['j6']
        req.robot_state.joint_state.position = q6
        fut = self.fk_client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        p = r.pose_stamped[0].pose
        x, y, z, w = (p.orientation.x, p.orientation.y,
                      p.orientation.z, p.orientation.w)
        R = np.array([
            [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
        ])
        return R, np.array([p.position.x, p.position.y, p.position.z])

    def tip_urdf(self, q_enc_5):
        res = self.fk_link6(q_enc_5)
        if res is None:
            return None
        R6, p6 = res
        return R6 @ TOOL_T + p6

    def tip_imu_model(self, q_enc_5):
        q_corr = list(q_enc_5)
        j1 = math.degrees(q_enc_5[0])
        j2 = math.degrees(q_enc_5[1])
        j2c = j2_corr_model(j1, j2, self.j2_coef)
        q_corr[1] = math.radians(j2c)
        res = self.fk_link6(q_corr)
        if res is None:
            return None
        R6, p6 = res
        return R6 @ TOOL_T + p6

    def compute_ik(self, pose_stamped, q_seed_5):
        req = GetPositionIK.Request()
        req.ik_request.group_name = GROUP_NAME
        req.ik_request.robot_state.joint_state.name = JOINT_NAMES + ['j6']
        req.ik_request.robot_state.joint_state.position = list(q_seed_5) + [0.0]
        req.ik_request.pose_stamped = pose_stamped
        req.ik_request.avoid_collisions = False
        req.ik_request.timeout.sec = 2
        fut = self.ik_client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=4.0)
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        names = list(r.solution.joint_state.name)
        pos = list(r.solution.joint_state.position)
        out = []
        for n in JOINT_NAMES:
            if n not in names:
                return None
            out.append(pos[names.index(n)])
        return np.array(out)

    def mouse_cb(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and len(self.points) < 4:
            self.points.append((x, y))
        elif event == cv2.EVENT_RBUTTONDOWN and self.points:
            self.points.pop()

    def annotate_4_points(self):
        self.points = []
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW, 1400, 800)
        ret, frame = self.cap.read()
        if ret:
            cv2.imshow(WINDOW, frame)
            cv2.waitKey(50)
        cv2.setMouseCallback(WINDOW, self.mouse_cb)

        log("\n点选物体顶面 4 角点（绕一圈，顺序 1→2→3→4）")
        log("左键添加 右键撤销 s=确认 r=重置 q=取消")

        w, l = OBJ_W * 1000, OBJ_L * 1000
        obj_top = np.array([
            [-w/2, -l/2, 0], [w/2, -l/2, 0],
            [w/2, l/2, 0], [-w/2, l/2, 0],
        ], dtype=np.float32)

        while True:
            rclpy.spin_once(self, timeout_sec=0.001)
            ret, frame = self.cap.read()
            if not ret:
                continue
            img = frame.copy()
            for i, (x, y) in enumerate(self.points):
                cv2.circle(img, (x, y), 5, (0, 0, 255), -1)
                cv2.putText(img, str(i+1), (x+10, y-10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            if len(self.points) == 4:
                cv2.polylines(img, [np.array(self.points, np.int32)], True,
                              (0, 255, 0), 2)
                try:
                    p = np.array(self.points, dtype=np.float32)
                    ok, rvec, tvec = cv2.solvePnP(obj_top, p, K, DIST,
                                                  flags=cv2.SOLVEPNP_SQPNP)
                    if ok:
                        proj, _ = cv2.projectPoints(obj_top, rvec, tvec, K, DIST)
                        errs = np.linalg.norm(p - proj.reshape(-1, 2), axis=1)
                        color = (0, 255, 0) if errs.max() < 5 else (0, 0, 255)
                        cv2.putText(img,
                                    f"PnP mean={errs.mean():.2f}px max={errs.max():.2f}px",
                                    (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
                except Exception:
                    pass
            tip = f"points: {len(self.points)}/4  s=save r=reset q=quit"
            cv2.putText(img, tip, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
            cv2.putText(img, tip, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
            cv2.imshow(WINDOW, img)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('s') and len(self.points) == 4:
                p = np.array(self.points, dtype=np.float32)
                ok, rvec, tvec = cv2.solvePnP(obj_top, p, K, DIST,
                                              flags=cv2.SOLVEPNP_SQPNP)
                if not ok:
                    log("❌ PnP 失败，重选")
                    continue
                proj, _ = cv2.projectPoints(obj_top, rvec, tvec, K, DIST)
                errs = np.linalg.norm(p - proj.reshape(-1, 2), axis=1)
                dist_mm = float(np.linalg.norm(tvec.flatten()))
                problems = []
                if errs.max() > 5.0:
                    problems.append(f"重投影 {errs.max():.2f}px > 5px")
                if not (300 < dist_mm < 3000):
                    problems.append(f"距离 {dist_mm:.0f}mm 不合理")
                if problems:
                    log(f"❌ 4 点不合格：{problems}，按 r 重选")
                    continue
                log(f"✅ 4 点合格  mean={errs.mean():.2f}px  max={errs.max():.2f}px  "
                    f"距离={dist_mm:.0f}mm")
                break
            elif key == ord('r'):
                self.points = []
            elif key == ord('q'):
                cv2.destroyWindow(WINDOW)
                return None
        cv2.destroyWindow(WINDOW)
        return np.array(self.points, dtype=np.float32).reshape(-1, 2)

    def compute_target(self, img_top):
        """返回 (几何中心 p_center[m], 4个角点 corners_base[mm])"""
        w, l = OBJ_W * 1000, OBJ_L * 1000
        obj_top = np.array([
            [-w/2, -l/2, 0], [w/2, -l/2, 0],
            [w/2, l/2, 0], [-w/2, l/2, 0],
        ], dtype=np.float32)
        ok, rvec, tvec = cv2.solvePnP(obj_top, img_top, K, DIST,
                                      flags=cv2.SOLVEPNP_SQPNP)
        if not ok:
            return None
        rvec, tvec = cv2.solvePnPRefineLM(obj_top, img_top, K, DIST, rvec, tvec)
        R_co, _ = cv2.Rodrigues(rvec)
        T_cam_obj = np.eye(4)
        T_cam_obj[:3, :3] = R_co
        T_cam_obj[:3, 3] = tvec.flatten() / 1000.0
        T_base_obj = T_BASE_CAM @ T_cam_obj

        p_center = T_base_obj[:3, 3]  # m

        R_bo = T_base_obj[:3, :3]
        t_bo_m = T_base_obj[:3, 3]
        corners_base_m = (R_bo @ (obj_top.T / 1000.0)).T + t_bo_m
        corners_base = corners_base_m * 1000.0  # mm

        reproj, _ = cv2.projectPoints(obj_top, rvec, tvec, K, DIST)
        err = np.linalg.norm(img_top - reproj.reshape(-1, 2), axis=1)
        log(f"  PnP 重投影：mean={err.mean():.2f}px max={err.max():.2f}px")
        log(f"  4 个角点 base 坐标(mm)：")
        for i in range(4):
            c = corners_base[i]
            log(f"    角点{i+1}: ({c[0]:+.1f}, {c[1]:+.1f}, {c[2]:+.1f})")

        return p_center, corners_base


# ============================================================
# 3. IMU 补偿迭代
# ============================================================
def solve_with_imu_compensation(node, p_target, max_iter=MAX_ITER, tol_mm=TOL_MM):
    t0 = time.time()
    while node.get_q_enc_5() is None and time.time() - t0 < 5.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    q_seed = node.get_q_enc_5()
    if q_seed is None:
        log("❌ 无 /joint_states")
        return None, None, None

    res = node.fk_link6(q_seed)
    if res is None:
        return None, None, None
    R6, _ = res
    quat = R_to_quat(R6)

    log(f"  目标 p_target(mm)：({p_target[0]*1000:+.1f}, "
        f"{p_target[1]*1000:+.1f}, {p_target[2]*1000:+.1f})")

    best_q, best_err = None, float('inf')
    for it in range(max_iter):
        p_urdf = node.tip_urdf(q_seed)
        p_imu = node.tip_imu_model(q_seed)
        if p_urdf is None or p_imu is None:
            return best_q, None, best_err

        delta = p_imu - p_urdf
        p_virtual = p_target - delta
        delta_mm = np.linalg.norm(delta) * 1000

        pose_stamped = PoseStamped()
        pose_stamped.header.frame_id = BASE_FRAME
        pose_stamped.pose.position.x = float(p_virtual[0])
        pose_stamped.pose.position.y = float(p_virtual[1])
        pose_stamped.pose.position.z = float(p_virtual[2])
        pose_stamped.pose.orientation = quat

        q_ik = node.compute_ik(pose_stamped, q_seed)
        if q_ik is None:
            log(f"  迭代{it+1}: IK 无解（Δ={delta_mm:.1f}mm）")
            return best_q, None, best_err

        p_end_imu = node.tip_imu_model(q_ik)
        if p_end_imu is None:
            return best_q, None, best_err

        err_mm = np.linalg.norm(p_end_imu - p_target) * 1000
        log(f"  迭代{it+1}: Δ修正={delta_mm:.1f}mm  末端误差={err_mm:.2f}mm")

        if err_mm < best_err:
            best_err = err_mm
            best_q = q_ik

        if err_mm < tol_mm:
            return q_ik, p_virtual, err_mm

        q_seed = q_ik

    log(f"  ⚠️ 未达 {tol_mm}mm，最好 {best_err:.2f}mm")
    return best_q, None, best_err


# ============================================================
# 4. 一次规划
# ============================================================
def plan_kinematic_path(node, q_target_5, group_name=GROUP_NAME,
                         max_velocity=0.15, max_acceleration=0.15,
                         timeout_sec=15.0):
    from moveit_msgs.msg import MotionPlanRequest, WorkspaceParameters

    req = GetMotionPlan.Request()
    mpr = MotionPlanRequest()
    mpr.group_name = group_name
    mpr.num_planning_attempts = 10
    mpr.allowed_planning_time = 10.0
    mpr.max_velocity_scaling_factor = max_velocity
    mpr.max_acceleration_scaling_factor = max_acceleration

    ws = WorkspaceParameters()
    ws.min_corner.x = -3.0
    ws.min_corner.y = -3.0
    ws.min_corner.z = -3.0
    ws.max_corner.x = 3.0
    ws.max_corner.y = 3.0
    ws.max_corner.z = 3.0
    mpr.workspace_parameters = ws

    jcs = []
    for name, pos in zip(JOINT_NAMES + ['j6'], list(q_target_5) + [0.0]):
        jc = JointConstraint()
        jc.joint_name = name
        jc.position = float(pos)
        jc.tolerance_above = 0.005
        jc.tolerance_below = 0.005
        jc.weight = 1.0
        jcs.append(jc)
    c = Constraints()
    c.joint_constraints = jcs
    mpr.goal_constraints = [c]

    req.motion_plan_request = mpr

    log(f"  调用 /plan_kinematic_path ...")
    fut = node.plan_client.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout_sec)
    r = fut.result()

    if r is None:
        log("  ❌ 规划服务调用超时")
        return None
    if r.motion_plan_response.error_code.val != 1:
        log(f"  ❌ 规划失败 error_code={r.motion_plan_response.error_code.val}")
        return None

    traj = r.motion_plan_response.trajectory
    if len(traj.joint_trajectory.points) < 2:
        log(f"  ❌ 轨迹点数太少（{len(traj.joint_trajectory.points)}）")
        return None

    return traj


# ============================================================
# 5. 分析轨迹
# ============================================================
def analyze_trajectory(traj):
    points = traj.joint_trajectory.points
    names = list(traj.joint_trajectory.joint_names)

    if len(points) < 2:
        return 0.0, False

    def to_sec(t):
        return t.sec + t.nanosec * 1e-9

    total_duration = to_sec(points[-1].time_from_start)
    if total_duration <= 0:
        return 0.0, False

    first = [math.degrees(p) for p in points[0].positions]
    last = [math.degrees(p) for p in points[-1].positions]
    n = min(len(first), len(last))
    total_change = [last[i] - first[i] for i in range(n)]

    peak_vel = 0.0
    prev_t = to_sec(points[0].time_from_start)
    prev_pos = list(points[0].positions)
    for k in range(1, len(points)):
        cur_t = to_sec(points[k].time_from_start)
        cur_pos = list(points[k].positions)
        dt = cur_t - prev_t
        if dt > 1e-6:
            for i in range(n):
                v = abs(math.degrees(cur_pos[i] - prev_pos[i])) / dt
                if v > peak_vel:
                    peak_vel = v
        prev_t = cur_t
        prev_pos = cur_pos

    log(f"\n  ========== 轨迹分析 ==========")
    log(f"  轨迹点：{len(points)}  时长：{total_duration:.2f}s")
    log(f"  关节名：{names}")
    log(f"  起点(度)：{[f'{v:+7.2f}' for v in first[:5]]}")
    log(f"  终点(度)：{[f'{v:+7.2f}' for v in last[:5]]}")
    log(f"  总变化(度)：{[f'{v:+7.2f}' for v in total_change[:5]]}")
    log(f"  最大单关节：{max(abs(v) for v in total_change):.2f}°")
    log(f"  峰值速度：{peak_vel:.2f}°/s  "
        f"({'⚠️ 偏快' if peak_vel > 30 else '✅ 合理'})")

    return total_duration, True


# ============================================================
# 6. 一次执行
# ============================================================
def execute_trajectory(node, traj, timeout_sec=60.0):
    client = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
    if not client.wait_for_server(timeout_sec=10.0):
        log("❌ /execute_trajectory 不可用")
        return False

    goal = ExecuteTrajectory.Goal()
    goal.trajectory = traj

    send_fut = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send_fut, timeout_sec=10.0)
    gh = send_fut.result()
    if gh is None or not gh.accepted:
        log("❌ goal 被拒绝")
        return False

    res_fut = gh.get_result_async()
    rclpy.spin_until_future_complete(node, res_fut, timeout_sec=timeout_sec)
    rw = res_fut.result()
    if rw is None:
        log(f"❌ 执行超时（>{timeout_sec}s）")
        return False

    ec = rw.result.error_code.val
    if ec == 1:
        return True
    log(f"❌ 执行失败 error_code={ec}")
    return False


# ============================================================
# 7. 主流程
# ============================================================
def main():
    global _log_fp
    _log_fp = open(LOG_FILE, 'w')

    target_name = f"角点{TARGET_CORNER_INDEX + 1}"
    log(f"\n{'='*60}\n  pick_target_corner_above\n{'='*60}")
    log(f"  目标：点选 4 点 → 移动到 {target_name} 上方 "
        f"{CORNER_LIFT_M*1000:.0f}mm")

    coef = fit_j2_model()
    if coef is None:
        return

    rclpy.init()
    try:
        node = Node6D(coef)
    except Exception as e:
        log(f"❌ 初始化失败：{e}")
        rclpy.shutdown()
        return

    log(f"\n{'='*60}\n  2. 视觉点选 4 点\n{'='*60}")
    img_top = node.annotate_4_points()
    if img_top is None:
        rclpy.shutdown(); return

    log(f"\n{'='*60}\n  3. 算 4 个角点 base 坐标\n{'='*60}")
    result = node.compute_target(img_top)
    if result is None:
        rclpy.shutdown(); return
    p_center_m, corners_base_mm = result

    log(f"\n  几何中心(mm)：({p_center_m[0]*1000:+.1f}, "
        f"{p_center_m[1]*1000:+.1f}, {p_center_m[2]*1000:+.1f})")

    # ===== 目标：TARGET_CORNER_INDEX 指定的角点上方 2cm =====
    idx = TARGET_CORNER_INDEX
    p_corner_mm = corners_base_mm[idx].copy()
    p_corner_m = p_corner_mm / 1000.0
    p_target_m = p_corner_m.copy()
    p_target_m[2] += CORNER_LIFT_M

    # ★ 物理补偿：实测视觉目标→物理到 Y+50、Z-20
    #   让机器人多走 Y-50、多走 Z+20，物理就落到 p_target
    PHYS_OFFSET_MM = np.array([0.0, -60.0, +20.0])
    p_target_m += PHYS_OFFSET_MM / 1000.0

    log(f"  ★ 物理补偿：目标再调 "
        f"({PHYS_OFFSET_MM[0]:+.1f}, {PHYS_OFFSET_MM[1]:+.1f}, "
        f"{PHYS_OFFSET_MM[2]:+.1f}) mm → 实际下发目标：")
    log(f"     ({p_target_m[0]*1000:+.1f}, {p_target_m[1]*1000:+.1f}, "
        f"{p_target_m[2]*1000:+.1f}) mm")

    log(f"\n{'='*60}\n  4. 目标：{target_name} 上方 {CORNER_LIFT_M*1000:.0f}mm\n{'='*60}")
    log(f"  {target_name} (mm)：({p_corner_mm[0]:+.1f}, "
        f"{p_corner_mm[1]:+.1f}, {p_corner_mm[2]:+.1f})")
    log(f"  目标      (mm)：({p_target_m[0]*1000:+.1f}, "
        f"{p_target_m[1]*1000:+.1f}, {p_target_m[2]*1000:+.1f})")

    q_target, _, err_plan = solve_with_imu_compensation(node, p_target_m)
    if q_target is None:
        log("❌ 规划失败")
        rclpy.shutdown(); return
    log(f"  ✅ 规划误差：{err_plan:.2f}mm")

    log(f"\n{'='*60}\n  5. 规划轨迹（只规划）\n{'='*60}")
    traj = plan_kinematic_path(node, q_target,
                                max_velocity=0.15,
                                max_acceleration=0.15)
    if traj is None:
        log("❌ 规划轨迹失败")
        rclpy.shutdown(); return

    duration, ok = analyze_trajectory(traj)
    if not ok:
        rclpy.shutdown(); return

    ans = input(f"\n👉 执行 {duration:.1f}s 到 {target_name} 上方 "
                f"{CORNER_LIFT_M*1000:.0f}mm？(y/q): ").strip().lower()
    if ans != 'y':
        log("  用户取消")
        rclpy.shutdown(); return

    log(f"\n  执行 ...")
    ok = execute_trajectory(node, traj, timeout_sec=60.0)
    if not ok:
        log("❌ 执行失败")
        rclpy.shutdown(); return
    log("✅ 到达目标")

    # ===== 到位验证 =====
    q_now = node.get_q_enc_5()
    if q_now is not None:
        p_now_imu_m = node.tip_imu_model(q_now)
        if p_now_imu_m is not None:
            err_actual = np.linalg.norm(p_now_imu_m - p_target_m) * 1000
            diff_m = p_now_imu_m - p_corner_m

            log(f"\n{'='*60}\n  6. 到位验证\n{'='*60}")
            log(f"  末端实际位置(mm)：({p_now_imu_m[0]*1000:+.1f}, "
                f"{p_now_imu_m[1]*1000:+.1f}, {p_now_imu_m[2]*1000:+.1f})")
            log(f"  目标位置(mm)：    ({p_target_m[0]*1000:+.1f}, "
                f"{p_target_m[1]*1000:+.1f}, {p_target_m[2]*1000:+.1f})")
            log(f"  到位误差：{err_actual:.2f}mm")
            log(f"\n  末端相对 {target_name} 的偏移：")
            log(f"    Δx = {diff_m[0]*1000:+.1f} mm  （应 ≈ 0）")
            log(f"    Δy = {diff_m[1]*1000:+.1f} mm  （应 ≈ 0）")
            log(f"    Δz = {diff_m[2]*1000:+.1f} mm  "
                f"（应 ≈ +{CORNER_LIFT_M*1000:.0f}，即角点上方）")

            if abs(diff_m[0]*1000) < 10 and abs(diff_m[1]*1000) < 10:
                log(f"  ✅ XY 精度 <10mm，手眼 XY 可信")
            else:
                log(f"  ⚠️ XY 偏差 >10mm，手眼 XY 有系统误差")

            # ★ 系统误差日志（便于跨次对比）
            log(f"\n  [系统误差快照]")
            log(f"    target_corner={target_name}  "
                f"dx={diff_m[0]*1000:+.1f}  "
                f"dy={diff_m[1]*1000:+.1f}  "
                f"dz={diff_m[2]*1000:+.1f}")

    log(f"\n{'='*60}\n  完成。日志：{LOG_FILE}\n{'='*60}")
    rclpy.shutdown()


if __name__ == '__main__':
    main()
