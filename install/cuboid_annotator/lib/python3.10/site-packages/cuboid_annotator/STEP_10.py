#!/usr/bin/env python3
"""平面点选 → A/B 双点 → 动作序列
   - 位姿移动走离线表一步到位（含 RBF）
   - 相机外参用 JSON 参数
   - 单步/全自动 + 急停 + GUI
"""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'xcb')

import sys
from PyQt5.QtWidgets import QApplication
_qt_app = QApplication.instance() or QApplication(sys.argv)

import time
import math
import json
import threading
import random

import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import JointState, Imu
from geometry_msgs.msg import PoseStamped, Pose, Quaternion, Point
from moveit_msgs.msg import (
    Constraints, JointConstraint, RobotState,
    MotionPlanRequest, WorkspaceParameters, DisplayTrajectory
)
from moveit_msgs.srv import (
    GetPositionFK, GetPositionIK, GetMotionPlan, GetCartesianPath
)
from moveit_msgs.action import ExecuteTrajectory

from PyQt5.QtWidgets import (
    QMainWindow, QWidget, QLabel, QPushButton,
    QVBoxLayout, QHBoxLayout, QGridLayout,
    QGroupBox, QMessageBox, QTextEdit,
    QScrollArea, QSizePolicy, QCheckBox, QLineEdit
)
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QImage, QPixmap


# ============================================================
# 常量（手眼参数、相机内参来自 diag_P.py + JSON 外参）
# ============================================================
K = np.array([
    [736.071693, 0.0,        621.892771],
    [0.0,        739.307270, 369.468977],
    [0.0,        0.0,        1.0       ],
], dtype=np.float64)
DIST = np.array([
    0.13402329, -0.26260393, -0.00192636, -0.00291790, 0.11255204
], dtype=np.float64)

TOOL_T = np.array([-0.011790, -0.011140, -0.955610])

# 相机外参（用户给的 JSON）
HAND_EYE_PARAMS = {
    'x': 120.89, 'y': 200.0, 'z': -190.0,
    'pitch': 31.57, 'yaw': 3.8, 'roll': 4.0,
}

OBJ_W_MM = 900.0
OBJ_L_MM = 450.0

JOINT_NAMES = ['j1', 'j2', 'j3', 'j4', 'j5']
JOINT_ALL = JOINT_NAMES + ['j6']
GROUP_NAME = 'arm'
BASE_FRAME = 'base_link'
EE_LINK = 'tool_tip'

# IMU / 离线表
IMU_SIGN = -1.0
IMU_FILTER_ALPHA = 0.15
IMU_TIMEOUT_SEC = 3.0

OFFLINE_MODEL_FILE = os.path.expanduser('~/ros2_ws/j2_phys_model_v3.json')
IMU_CAL_FILE = os.path.expanduser('~/ros2_ws/imu_cal_rt.json')
SAVE_DIR = os.path.expanduser('~/ros2_ws/saved_sequences')


def _ensure_save_dir():
    if not os.path.exists(SAVE_DIR):
        os.makedirs(SAVE_DIR, exist_ok=True)

OFFLINE_STEP_VEL = 0.12
OFFLINE_PREDICT_ITERS = 3

# 动作参数
DROP_DEPTH_M = 0.2
TILT_ANGLE_DEG = -10.0
LAY_DOWN_ANGLE_DEG = 90.0
LAY_DOWN_YAW_DEG = -45.0
LAY_DOWN_NUM_WAYPOINTS = 18
STEP_J4_TOL = 0.5
CART_J4_TOL = 0.15
# 躺平每段执行时长（秒），6 段 × 2.5s = 15s 总时长
LAY_DOWN_SEG_DURATION = 2.5

# ============================================================
# 离线表（完整复制 diag_P.py 的实现）
# ============================================================
_OFFLINE_COEF = None


def load_offline_model():
    global _OFFLINE_COEF
    if not os.path.exists(OFFLINE_MODEL_FILE):
        print(f'❌ 找不到离线表 {OFFLINE_MODEL_FILE}')
        return None
    try:
        m = json.load(open(OFFLINE_MODEL_FILE))

        resid_std = m.get('resid_std')
        if resid_std is None:
            cv = m.get('cv', {})
            tpr = cv.get('tri_plus_rbf') or cv.get('pure_tri')
            resid_std = tpr.get('cv_mean', 0.0) if tpr else 0.0
        loo_mean = m.get('loo_mean')
        if loo_mean is None:
            cv = m.get('cv', {})
            tpr = cv.get('tri_plus_rbf') or cv.get('pure_tri')
            loo_mean = tpr.get('cv_mean', 0.0) if tpr else 0.0

        _OFFLINE_COEF = {
            'coef_main': m['coef_main'],
            'coef_load': m.get('coef_load', []),
            'use_load': m.get('use_load', False),
            'use_rbf': m.get('use_rbf', False),
            'rbf': m.get('rbf', None),
            'resid_std': float(resid_std),
            'loo_mean': float(loo_mean),
            'n_samples': m.get('n_samples', 0),
            'version': m.get('version', '?'),
            'j1_range': m.get('coverage', {}).get('j1_range', [0, 0]),
            'j2_range': m.get('coverage', {}).get('j2_range', [0, 0]),
            'j3_range': m.get('coverage', {}).get('j3_range', [0, 0]),
        }

        _OFFLINE_COEF['rbf_centers'] = None
        _OFFLINE_COEF['rbf_beta'] = None
        _OFFLINE_COEF['rbf_eps'] = None
        if _OFFLINE_COEF['use_rbf'] and _OFFLINE_COEF['rbf']:
            rbf = _OFFLINE_COEF['rbf']
            _OFFLINE_COEF['rbf_centers'] = np.asarray(rbf['centers'])
            _OFFLINE_COEF['rbf_beta'] = np.asarray(rbf['beta'])
            _OFFLINE_COEF['rbf_eps'] = float(rbf['epsilon'])

        print(f'✅ 离线表 v{_OFFLINE_COEF["version"]}  '
              f'n={_OFFLINE_COEF["n_samples"]}  '
              f'CV={_OFFLINE_COEF["resid_std"]:.4f}°  '
              f'RBF={"ON" if _OFFLINE_COEF["use_rbf"] else "OFF"}')
        return _OFFLINE_COEF
    except Exception as e:
        print(f'❌ 加载离线表失败: {e}')
        return None


def offline_j2_phys(j1_deg, j2_enc_deg, j3_deg, load=1.0):
    if _OFFLINE_COEF is None:
        return j2_enc_deg

    j1r = math.radians(j1_deg)
    j2r = math.radians(j2_enc_deg)
    j3r = math.radians(j3_deg)
    s1, c1 = math.sin(j1r), math.cos(j1r)
    s2, c2 = math.sin(j2r), math.cos(j2r)
    s3, c3 = math.sin(j3r), math.cos(j3r)
    feat = [1.0, s1, c1, s2, c2, s3, c3,
            s1*s2, s1*c2, c1*s2, c1*c2]
    delta = float(np.dot(feat, _OFFLINE_COEF['coef_main']))

    if (_OFFLINE_COEF.get('use_load')
            and load != 1.0
            and _OFFLINE_COEF.get('coef_load')):
        delta += math.sin(j2r) * float(_OFFLINE_COEF['coef_load'][0])

    if _OFFLINE_COEF.get('use_rbf'):
        centers = _OFFLINE_COEF['rbf_centers']
        beta = _OFFLINE_COEF['rbf_beta']
        eps = _OFFLINE_COEF['rbf_eps']
        if centers is not None and beta is not None and eps:
            p = np.array([j1_deg, j2_enc_deg, j3_deg])
            d2 = np.sum((centers - p)**2, axis=1)
            kern = np.exp(-d2 / (2.0 * eps * eps))
            delta += float(np.dot(kern, beta))

    return j2_enc_deg + delta


def offline_is_in_coverage(j1_deg, j2_enc_deg, j3_deg):
    if _OFFLINE_COEF is None:
        return False
    r1 = _OFFLINE_COEF['j1_range']
    r2 = _OFFLINE_COEF['j2_range']
    r3 = _OFFLINE_COEF['j3_range']
    return (r1[0] <= j1_deg <= r1[1] and
            r2[0] <= j2_enc_deg <= r2[1] and
            r3[0] <= j3_deg <= r3[1])


# ============================================================
# 数学工具
# ============================================================
def quat_to_R(q):
    x, y, z, w = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)],
        [2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)],
    ])


def make_T_base_cam(params):
    x, y, z = params['x'], params['y'], params['z']
    p = math.radians(params['pitch'])
    yw = math.radians(params['yaw'])
    r = math.radians(params['roll'])
    z_cam = np.array([math.cos(p)*math.cos(yw),
                      math.cos(p)*math.sin(yw),
                      -math.sin(p)])
    z_cam /= np.linalg.norm(z_cam)
    up = np.array([0.0, 0.0, 1.0])
    x0 = np.cross(z_cam, up)
    if np.linalg.norm(x0) < 0.1:
        up = np.array([1.0, 0.0, 0.0])
        x0 = np.cross(z_cam, up)
    x0 /= np.linalg.norm(x0)
    y0 = np.cross(z_cam, x0)
    y0 /= np.linalg.norm(y0)
    R_noroll = np.column_stack([x0, y0, z_cam])
    R_roll = np.array([
        [math.cos(r), -math.sin(r), 0.0],
        [math.sin(r),  math.cos(r), 0.0],
        [0.0,          0.0,         1.0],
    ])
    T = np.eye(4)
    T[:3, :3] = R_noroll @ R_roll
    T[:3, 3] = [x/1000.0, y/1000.0, z/1000.0]
    return T


def euler_to_quat(roll_deg, pitch_deg, yaw_deg):
    roll = math.radians(roll_deg)
    pitch = math.radians(pitch_deg)
    yaw = math.radians(yaw_deg)
    cy, sy = math.cos(yaw*0.5), math.sin(yaw*0.5)
    cp, sp = math.cos(pitch*0.5), math.sin(pitch*0.5)
    cr, sr = math.cos(roll*0.5), math.sin(roll*0.5)
    return (sr*cp*cy - cr*sp*sy,
            cr*sp*cy + sr*cp*sy,
            cr*cp*sy - sr*sp*cy,
            cr*cp*cy + sr*sp*sy)


def slerp_quat(q1, q2, t):
    q1 = np.array(q1, dtype=float); q2 = np.array(q2, dtype=float)
    dot = np.dot(q1, q2)
    if dot < 0:
        q1 = -q1; dot = -dot
    if dot > 0.9995:
        r = q1 + t*(q2-q1)
        return (r/np.linalg.norm(r)).tolist()
    theta_0 = math.acos(max(-1.0, min(1.0, dot)))
    theta = theta_0 * t
    s1 = math.cos(theta) - dot*math.sin(theta)/math.sin(theta_0)
    s2 = math.sin(theta)/math.sin(theta_0)
    r = s1*q1 + s2*q2
    return (r/np.linalg.norm(r)).tolist()


def _quat_from_axis_angle(axis, angle_rad):
    half = angle_rad*0.5
    s = math.sin(half)
    axis = np.array(axis, dtype=float)
    axis = axis/np.linalg.norm(axis)
    return [axis[0]*s, axis[1]*s, axis[2]*s, math.cos(half)]


def _quat_mul(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return [
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
    ]


# ============================================================
# ROSBridge：融合 diag_P.py（离线表） + 原 sequence（MoveGroup/Cart）
# ============================================================
class ROSBridge:
    def __init__(self):
        rclpy.init()
        self.node = Node('seq_runner')

        self.sub_group = MutuallyExclusiveCallbackGroup()
        self.svc_group = MutuallyExclusiveCallbackGroup()

        qos = QoSProfile(depth=10,
                          reliability=ReliabilityPolicy.BEST_EFFORT,
                          durability=DurabilityPolicy.VOLATILE)

        self.latest_joints = None
        self.imu_filtered = None
        self.last_imu = 0.0
        self.imu_zero = None
        self.zero_phys = None

        self.node.create_subscription(
            JointState, '/joint_states', self._joint_cb, qos,
            callback_group=self.sub_group)
        self.node.create_subscription(
            Imu, '/imu/data', self._imu_cb, 10,
            callback_group=self.sub_group)

        self.fk_client = self.node.create_client(
            GetPositionFK, '/compute_fk',
            callback_group=self.svc_group)
        self.ik_client = self.node.create_client(
            GetPositionIK, '/compute_ik',
            callback_group=self.svc_group)
        self.plan_client = self.node.create_client(
            GetMotionPlan, '/plan_kinematic_path',
            callback_group=self.svc_group)
        self.cart_client = self.node.create_client(
            GetCartesianPath, '/compute_cartesian_path',
            callback_group=self.svc_group)
        self.exec_client = ActionClient(
            self.node, ExecuteTrajectory, '/execute_trajectory')
        self.display_pub = self.node.create_publisher(
            DisplayTrajectory, '/display_planned_path', 10)

        for name, cli in [('FK', self.fk_client),
                          ('IK', self.ik_client),
                          ('Plan', self.plan_client),
                          ('Cart', self.cart_client)]:
            if not cli.wait_for_service(timeout_sec=10.0):
                raise RuntimeError(f'{name} 不可用')
        if not self.exec_client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('/execute_trajectory 不可用')

        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(self.node)
        self._running = True
        threading.Thread(target=self._spin, daemon=True).start()

        self._stop_requested = False
        self._active_exec_goal = None
        self.preview_mode = False  
                # ===== 躺平 yaw 搜索范围 =====
        # 只在这个范围内枚举 yaw（度），减小搜索时间。
        # 以后工作姿态变化，改回 (-180.0, 180.0) 即可全范围搜索。
        self.lay_down_yaw_min = -30.0
        self.lay_down_yaw_max = 0.0
        self.lay_down_yaw_coarse_step = 5.0   # 窄范围粗扫步长（度）
        self.lay_down_yaw_fallback_full = True  # 窄范围全失败时回退全范围        
        self._preview_trajs = []          # ★ 累加已发布的轨迹
        self._preview_start_state = None  # ★ 首段起始状态
        t0 = time.time()
        while self.latest_joints is None and time.time()-t0 < 5.0:
            QApplication.processEvents()
            time.sleep(0.05)
        if self.latest_joints is None:
            raise RuntimeError('/joint_states 未就绪')

    def _spin(self):
        while self._running and rclpy.ok():
            try:
                self.executor.spin_once(timeout_sec=0.02)
            except Exception:
                break

    def _joint_cb(self, msg):
        self.latest_joints = msg

    def _imu_cb(self, msg):
        q = msg.orientation
        sp = max(-1.0, min(1.0, 2.0*(q.w*q.y - q.z*q.x)))
        pd = math.degrees(math.asin(sp))
        if self.imu_filtered is None:
            self.imu_filtered = pd
        else:
            self.imu_filtered = ((1-IMU_FILTER_ALPHA) * self.imu_filtered
                                  + IMU_FILTER_ALPHA * pd)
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

    def _wait(self, fut, timeout=15.0):
        is_main = threading.current_thread() is threading.main_thread()
        t0 = time.time()
        while not fut.done() and time.time()-t0 < timeout:
            if is_main:
                QApplication.processEvents()
            time.sleep(0.01)
        return fut.done()

    # ============ 急停 ============
    def request_stop(self):
        self._stop_requested = True
        if self._active_exec_goal is not None:
            try:
                self._active_exec_goal.cancel_goal_async()
            except Exception as e:
                print(f'[急停] cancel: {e}')

    def reset_stop(self):
        self._stop_requested = False

    def is_stop(self):
        return self._stop_requested

    def settle(self, dur):
        t0 = time.time()
        while time.time()-t0 < dur:
            QApplication.processEvents()
            time.sleep(0.02)

    def get_imu_pitch_avg(self, dur=0.5):
        vals = []
        t0 = time.time()
        while time.time()-t0 < dur:
            QApplication.processEvents()
            time.sleep(0.01)
            if self.imu_filtered is not None:
                vals.append(self.imu_filtered)
        if not vals:
            return None, None
        return float(np.mean(vals)), float(np.std(vals))

    # ============ 离线表相关 FK ============
    def fk_link6(self, q_5):
        q6 = list(q_5) + [0.0]
        req = GetPositionFK.Request()
        req.header.frame_id = BASE_FRAME
        req.fk_link_names = ['link6']
        req.robot_state.joint_state.name = JOINT_ALL
        req.robot_state.joint_state.position = q6
        fut = self.fk_client.call_async(req)
        if not self._wait(fut, 3.0):
            return None
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        pose = r.pose_stamped[0].pose
        R = quat_to_R((pose.orientation.x, pose.orientation.y,
                       pose.orientation.z, pose.orientation.w))
        return R, np.array([pose.position.x,
                             pose.position.y,
                             pose.position.z])
    def fk_link(self, link_name, q_5):
        """任意 link 的 FK 位置（世界坐标，米）"""
        q6 = list(q_5) + [0.0]
        req = GetPositionFK.Request()
        req.header.frame_id = BASE_FRAME
        req.fk_link_names = [link_name]
        req.robot_state.joint_state.name = JOINT_ALL
        req.robot_state.joint_state.position = q6
        fut = self.fk_client.call_async(req)
        if not self._wait(fut, 3.0):
            return None
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        pose = r.pose_stamped[0].pose
        return np.array([pose.position.x, pose.position.y, pose.position.z])
    def fk_link_rot(self, link_name, q_5):
        """返回任意 link 的姿态矩阵 R（3x3）"""
        q6 = list(q_5) + [0.0]
        req = GetPositionFK.Request()
        req.header.frame_id = BASE_FRAME
        req.fk_link_names = [link_name]
        req.robot_state.joint_state.name = JOINT_ALL
        req.robot_state.joint_state.position = q6
        fut = self.fk_client.call_async(req)
        if not self._wait(fut, 3.0):
            return None
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        pose = r.pose_stamped[0].pose
        return quat_to_R((pose.orientation.x, pose.orientation.y,
                          pose.orientation.z, pose.orientation.w))

    def _forearm_nominal_angle(self, q5):
        """小臂名义长轴（link3 局部 X 轴）与 Z 轴夹角
        0°=竖直向上，180°=竖直向下，90°=水平
        """
        R3 = self.fk_link_rot('link3', q5)
        if R3 is None:
            return None
        x_axis = R3[:, 0]
        cos_a = float(np.clip(x_axis[2], -1.0, 1.0))
        return math.degrees(math.acos(cos_a))
    def _forearm_info(self, q5):
        """返回 (水平mm, 竖直mm, 合成竖直度0~1, 大臂仰角deg,
                 小臂与Z轴夹角deg, 工具与Z轴夹角deg)
        - 合成竖直度 = |dz| / |link3→tip|，小臂竖直+工具水平时约 65%
        - 小臂Z角：0°=竖直向上，180°=竖直向下，90°=水平（躺平目标 0° 或 180°）
        - 工具Z角：90°=水平（躺平目标 90°）
        - 大臂仰角：肩→肘 相对水平面角度
        """
        p3 = self.fk_link('link3', q5)
        p4 = self.fk_link('link4', q5)
        p6 = self.fk_link('link6', q5)
        tip = self.tip_urdf(q5)
        if any(p is None for p in [p3, p4, p6, tip]):
            return None

        # 合成向量 link3→tip
        d = tip - p3
        horiz = float(np.linalg.norm(d[:2]))
        vert = float(abs(d[2]))
        total = math.sqrt(horiz*horiz + vert*vert)
        if total < 1e-6:
            return None
        ratio = vert / total

        # 大臂仰角：肩→肘
        p_sh = self.fk_link('link1', q5)
        if p_sh is None:
            p_sh = self.fk_link('link2', q5)
        upper_elev = 0.0
        if p_sh is not None:
            du = p3 - p_sh
            hz = float(np.linalg.norm(du[:2]))
            if hz > 1e-6:
                upper_elev = math.degrees(math.atan2(du[2], hz))

        # 小臂 link3→link4 与 Z 轴夹角
        fv = p4 - p3
        fn = float(np.linalg.norm(fv))
        forearm_angle = None
        if fn > 1e-6:
            cos_a = float(np.clip(fv[2] / fn, -1.0, 1.0))
            forearm_angle = math.degrees(math.acos(cos_a))

        # 工具 link6→tip 与 Z 轴夹角
        tv = tip - p6
        tn = float(np.linalg.norm(tv))
        tool_angle = None
        if tn > 1e-6:
            cos_a = float(np.clip(tv[2] / tn, -1.0, 1.0))
            tool_angle = math.degrees(math.acos(cos_a))

        return (horiz*1000.0, vert*1000.0, ratio, upper_elev,
                forearm_angle, tool_angle)

    def diagnose_forearm_vertical(self, wp_pos, quat_tilted, start_q5):
        """诊断：躺平姿态下，小臂竖直（J3 在 link6 正上/正下方 0.8m）是否可达"""
        p3 = self.fk_link('link3', start_q5)
        p6 = self.fk_link('link6', start_q5)
        if p3 is None or p6 is None:
            print('  ❌ FK 失败')
            return
        L_forearm = float(np.linalg.norm(p6 - p3))
        R_tip = quat_to_R(quat_tilted)
        p_link6 = np.array(wp_pos) - R_tip @ TOOL_T
        print(f'  🔬 小臂长 L_forearm = {L_forearm*1000:.1f}mm  '
              f'（若≈800mm 说明 link3 是肘部）')
        print(f'  🔬 link6 目标 = ({p_link6[0]*1000:+.1f}, '
              f'{p_link6[1]*1000:+.1f}, {p_link6[2]*1000:+.1f})mm')

        # 肩部位置（用 link1 或 link2，按 URDF 命名）
        p_sh = self.fk_link('link1', start_q5)
        if p_sh is None:
            p_sh = self.fk_link('link2', start_q5)
        L_upper = None
        if p_sh is not None and p3 is not None:
            L_upper = float(np.linalg.norm(p3 - p_sh))

        for sign, tag in [(+1.0, '肘部在上'), (-1.0, '肘部在下')]:
            J3_target = p_link6 - np.array([0.0, 0.0, sign * L_forearm])
            msg = (f'    {tag}: J3目标=({J3_target[0]*1000:+.0f},'
                   f'{J3_target[1]*1000:+.0f},{J3_target[2]*1000:+.0f})mm')
            if L_upper is not None and p_sh is not None:
                d = float(np.linalg.norm(J3_target - p_sh))
                ok = d <= L_upper + 0.01
                msg += f'  肩到J3={d*1000:.0f}mm  大臂={L_upper*1000:.0f}mm  '
                msg += '✅可达' if ok else '❌超程'
            print(msg)    
    def tip_urdf(self, q_5):
        res = self.fk_link6(q_5)
        if res is None:
            return None
        R6, p6 = res
        return R6 @ TOOL_T + p6

    def tip_offline(self, q_5):
        if _OFFLINE_COEF is None:
            return None
        j1 = math.degrees(q_5[0])
        j2 = math.degrees(q_5[1])
        j3 = math.degrees(q_5[2])
        j2p = offline_j2_phys(j1, j2, j3)
        q = list(q_5)
        q[1] = math.radians(j2p)
        res = self.fk_link6(q)
        if res is None:
            return None
        R6, p6 = res
        return R6 @ TOOL_T + p6

    def get_j2_phys_imu(self, imu_dur=1.0):
        if self.imu_zero is None:
            return None
        imu_avg, _ = self.get_imu_pitch_avg(imu_dur)
        if imu_avg is None:
            return None
        return self.zero_phys + IMU_SIGN * (imu_avg - self.imu_zero)

    # ============ IK ============
    def solve_ik(self, pos, quat, seed=None):
        req = GetPositionIK.Request()
        req.ik_request.group_name = GROUP_NAME
        req.ik_request.ik_link_name = EE_LINK
        if seed is not None:
            req.ik_request.robot_state.joint_state.name = JOINT_ALL
            req.ik_request.robot_state.joint_state.position = list(seed) + [0.0]
        req.ik_request.pose_stamped.header.frame_id = BASE_FRAME
        req.ik_request.pose_stamped.pose.position.x = float(pos[0])
        req.ik_request.pose_stamped.pose.position.y = float(pos[1])
        req.ik_request.pose_stamped.pose.position.z = float(pos[2])
        req.ik_request.pose_stamped.pose.orientation.x = float(quat[0])
        req.ik_request.pose_stamped.pose.orientation.y = float(quat[1])
        req.ik_request.pose_stamped.pose.orientation.z = float(quat[2])
        req.ik_request.pose_stamped.pose.orientation.w = float(quat[3])
        req.ik_request.timeout.sec = 5
        req.ik_request.avoid_collisions = False
        fut = self.ik_client.call_async(req)
        if not self._wait(fut, 10.0):
            return None
        r = fut.result()
        if r is None or r.error_code.val != 1 or len(r.solution.joint_state.position) < 5:
            return None
        names = list(r.solution.joint_state.name)
        pos6 = list(r.solution.joint_state.position)
        out = []
        for n in JOINT_NAMES:
            if n not in names:
                return None
            out.append(pos6[names.index(n)])
        return out

    def solve_ik_soft_j4(self, pos, quat, j4_hint, j4_tol=0.35, seed=None):
        req = GetPositionIK.Request()
        req.ik_request.group_name = GROUP_NAME
        req.ik_request.ik_link_name = EE_LINK
        if seed is not None:
            req.ik_request.robot_state.joint_state.name = JOINT_ALL
            req.ik_request.robot_state.joint_state.position = list(seed) + [0.0]
        jc4 = JointConstraint()
        jc4.joint_name = 'j4'
        jc4.position = float(j4_hint)
        jc4.tolerance_above = float(j4_tol)
        jc4.tolerance_below = float(j4_tol)
        jc4.weight = 1.0
        req.ik_request.constraints.joint_constraints.append(jc4)
        req.ik_request.pose_stamped.header.frame_id = BASE_FRAME
        req.ik_request.pose_stamped.pose.position.x = float(pos[0])
        req.ik_request.pose_stamped.pose.position.y = float(pos[1])
        req.ik_request.pose_stamped.pose.position.z = float(pos[2])
        req.ik_request.pose_stamped.pose.orientation.x = float(quat[0])
        req.ik_request.pose_stamped.pose.orientation.y = float(quat[1])
        req.ik_request.pose_stamped.pose.orientation.z = float(quat[2])
        req.ik_request.pose_stamped.pose.orientation.w = float(quat[3])
        req.ik_request.timeout.sec = 5
        req.ik_request.avoid_collisions = False
        fut = self.ik_client.call_async(req)
        if not self._wait(fut, 15.0):
            return None
        r = fut.result()
        if r is None or r.error_code.val != 1 or len(r.solution.joint_state.position) < 5:
            return None
        names = list(r.solution.joint_state.name)
        pos6 = list(r.solution.joint_state.position)
        out = []
        for n in JOINT_NAMES:
            if n not in names:
                return None
            out.append(pos6[names.index(n)])
        return out

    def _solve_ik_prefer_small_j23(self, pos, quat, seed,
                                    n_random=5, timeout=1.0):
        """多 seed 求解 IK，选择 j2 最小的解（躺平用）
        评分：|j2| + 0.05*|j3|  —— 以 j2 最小为主，j3 作 tie-breaker
        n_random: 额外随机 seed 数，默认 1（起点 + 1 随机 = 2 个 seed）
        timeout: 单次 IK 超时（秒），默认 1.0，比通用 solve_ik 短很多
        """
        random.seed(42)
        seeds = [list(seed)]
        for _ in range(n_random):
            s = [seed[i] + random.uniform(-0.6, 0.6) for i in range(5)]
            s[1] = max(0.0, min(1.5708, s[1]))
            s[4] = max(-3.1416, min(0.5236, s[4]))
            seeds.append(s)

        best = None
        best_score = 1e9
        for sd in seeds:
            if self._stop_requested:
                break
            req = GetPositionIK.Request()
            req.ik_request.group_name = GROUP_NAME
            req.ik_request.ik_link_name = EE_LINK
            req.ik_request.robot_state.joint_state.name = JOINT_ALL
            req.ik_request.robot_state.joint_state.position = list(sd) + [0.0]
            req.ik_request.pose_stamped.header.frame_id = BASE_FRAME
            req.ik_request.pose_stamped.pose.position.x = float(pos[0])
            req.ik_request.pose_stamped.pose.position.y = float(pos[1])
            req.ik_request.pose_stamped.pose.position.z = float(pos[2])
            req.ik_request.pose_stamped.pose.orientation.x = float(quat[0])
            req.ik_request.pose_stamped.pose.orientation.y = float(quat[1])
            req.ik_request.pose_stamped.pose.orientation.z = float(quat[2])
            req.ik_request.pose_stamped.pose.orientation.w = float(quat[3])
            sec = int(timeout)
            nsec = int((timeout - sec) * 1e9)
            req.ik_request.timeout.sec = sec
            req.ik_request.timeout.nanosec = nsec
            req.ik_request.avoid_collisions = False
            fut = self.ik_client.call_async(req)
            if not self._wait(fut, timeout + 0.5):
                continue
            r = fut.result()
            if r is None or r.error_code.val != 1:
                continue
            if len(r.solution.joint_state.position) < 5:
                continue
            names = list(r.solution.joint_state.name)
            pos6 = list(r.solution.joint_state.position)
            out = []
            ok = True
            for n in JOINT_NAMES:
                if n not in names:
                    ok = False
                    break
                out.append(pos6[names.index(n)])
            if not ok:
                continue
            if out[1] < 0.0 or out[1] > 1.5708:
                continue
            if out[4] < -3.1416 or out[4] > 0.5236:
                continue
            score = abs(out[1]) + 0.05 * abs(out[2])
            if score < best_score:
                best_score = score
                best = out
        return best
    def _find_best_lay_down_yaw(self, start_q5, angle_total, yaw_default_deg,
                                 rot_axis, q_start_quat, wp_pos,
                                 n_random=1):
        """yaw 枚举：窄范围粗扫 → 最优附近细化 → 全失败回退全范围
        评分以 j2 最小为主，j3 tie-breaker，j4 过大惩罚
        返回 (best_yaw_deg, q_end_best)
        """
        q_rot = _quat_from_axis_angle(rot_axis, angle_total)
        q_tilted = _quat_mul(q_rot, q_start_quat)
        j4_start = start_q5[3]

        best_yaw = yaw_default_deg
        best_q = None
        best_score = 1e9
        best_j2 = best_j3 = None
        t_start = time.time()
                # 诊断：小臂竖直构型是否可达（不参与搜索，只打印）
               # 诊断：小臂竖直构型是否可达（用躺平后的姿态）
        self.diagnose_forearm_vertical(wp_pos, q_tilted, start_q5)
        

        def eval_yaw(yc):
            """求某个 yaw 的 IK，返回 (q_ik, j2_deg, j3_deg, score) 或 None"""
            if self._stop_requested:
                return None
            yaw_rad = math.radians(yc)
            q_yaw = _quat_from_axis_angle([0.0, 0.0, 1.0], yaw_rad)
            q_end = _quat_mul(q_yaw, q_tilted)
            quat_end = (q_end[0], q_end[1], q_end[2], q_end[3])
            q_ik = self._solve_ik_prefer_small_j23(
                wp_pos, quat_end, seed=list(start_q5),
                n_random=n_random, timeout=0.6)
            if q_ik is None:
                return None
            j2 = math.degrees(q_ik[1])
            j3 = math.degrees(q_ik[2])
            d_j4 = abs(q_ik[3] - j4_start)
            # j2 主导；j3 tie-breaker；j4 超 1.5 rad 强惩罚
            score = abs(q_ik[1]) + 0.05 * abs(q_ik[2])
                        # 名义长轴竖直惩罚：目标 180°（竖直向下），每偏 1° 罚 0.03
            fa_nom = self._forearm_nominal_angle(q_ik)
            nominal_penalty = 0.0
            if fa_nom is not None:
                nominal_penalty = abs(fa_nom - 180.0) * 0.03

            score = abs(q_ik[1]) + 0.05 * abs(q_ik[2]) + nominal_penalty
            if d_j4 > 1.5:
                score += 0.3 * (d_j4 - 1.5)
            if d_j4 > 1.5:
                score += 0.3 * (d_j4 - 1.5)
            return q_ik, j2, j3, score, d_j4
        def update_best(yc, res):
            nonlocal best_yaw, best_q, best_score, best_j2, best_j3
            if res is None:
                return False
            q_ik, j2, j3, score, d_j4 = res
            if score < best_score:
                best_score = score
                best_yaw = yc
                best_q = q_ik
                best_j2 = j2
                best_j3 = j3

                # 实际几何向量（link3→link4）与 Z 轴夹角
                fi = self._forearm_info(q_ik)
                extra = ''
                if fi is not None:
                    h, v, ratio, elev, fa, ta = fi
                    fa_s = f'{fa:.0f}°' if fa is not None else '---'
                    ta_s = f'{ta:.0f}°' if ta is not None else '---'
                    extra = (f'  实际向量Z角={fa_s}  工具Z角={ta_s}  '
                             f'大臂仰角={elev:+.1f}°')

                # 名义长轴（link3 局部 X 轴）与 Z 轴夹角
                fa_nom = self._forearm_nominal_angle(q_ik)
                fn_s = f'{fa_nom:.1f}°' if fa_nom is not None else '---'
                extra += f'  名义长轴Z角={fn_s}'

                print(f'    yaw {yc:+.1f}°: ✅ j2={j2:+.1f}°  j3={j3:+.1f}°  '
                      f'Δj4={math.degrees(d_j4):+.0f}°{extra}  （新最优）')
                return True
            return False

        def sweep(yaw_list):
            ok = []
            for yc in yaw_list:
                if self._stop_requested:
                    break
                res = eval_yaw(yc)
                if res is not None:
                    ok.append(yc)
                    update_best(yc, res)
            return ok

        # ===== 阶段 1：窄范围粗扫 =====
        ymin = self.lay_down_yaw_min
        ymax = self.lay_down_yaw_max
        cstep = self.lay_down_yaw_coarse_step
        n_steps = int(round((ymax - ymin) / cstep))
        narrow = [ymin + k * cstep for k in range(n_steps + 1)]

        print(f'  🎯 阶段1：窄范围粗扫 [{ymin:+.0f}°, {ymax:+.0f}°] '
              f'步长 {cstep:.0f}°，{len(narrow)} 点 ...')
        ok_narrow = sweep(narrow)

        used_full = False
        ok_list = ok_narrow
        if not ok_narrow and self.lay_down_yaw_fallback_full:
            print(f'  ⚠️ 窄范围全部失败，回退全范围 [-180°, 180°) 步长 15° ...')
            full = [float(d) for d in range(-180, 180, 15)]
            ok_list = sweep(full)
            used_full = True

        if not ok_list:
            print(f'  ⚠️ 所有 yaw 均失败（{time.time()-t_start:.1f}s），'
                  f'退回默认 yaw={yaw_default_deg:+.1f}°')
            return yaw_default_deg, None

        print(f'  ✅ 阶段1 完成：可行 {len(ok_list)} 个，'
              f'最优 yaw={best_yaw:+.1f}° j2={best_j2:+.1f}°  '
              f'（{time.time()-t_start:.1f}s）')
        # ===== 竖直构型专项搜索：在当前最优 yaw 附近 ±5° 试 =====

        # ===== 阶段 2：在最优附近细化（2.5° → 1°） =====
        # 若阶段1 用的是窄范围，则细化也 clamp 在窄范围内
        for step2, half in [(2.5, 10.0), (1.0, 4.0)]:
            c0 = best_yaw
            m = int(half / step2)
            cands = []
            for k in range(-m, m + 1):
                if k == 0:
                    continue
                yc = c0 + k * step2
                if not used_full:
                    yc = max(ymin, min(ymax, yc))
                yc = ((yc + 180) % 360) - 180
                cands.append(yc)
            cands = list(dict.fromkeys([round(c, 6) for c in cands]))
            # 去掉阶段1已经评估过的点
            cands = [c for c in cands if c not in ok_list and c not in narrow]
            if not cands:
                break

            print(f'  🔍 阶段2（步长 {step2:.1f}°）：在 yaw={c0:+.1f}° 附近细化 '
                  f'{len(cands)} 点 ...')
            improved = False
            for yc in cands:
                if self._stop_requested:
                    return best_yaw, best_q
                res = eval_yaw(yc)
                if res is not None:
                    ok_list.append(yc)
                    if update_best(yc, res):
                        improved = True

            if not improved:
                print(f'  ✅ 阶段2（{step2:.1f}°）无改进，'
                      f'j2 已收敛于 {best_j2:+.1f}°')
                break
            print(f'  ✅ 阶段2（{step2:.1f}°）完成：最优 yaw={best_yaw:+.1f}° '
                  f'j2={best_j2:+.1f}°  （{time.time()-t_start:.1f}s）')

        print(f'  🎯 枚举完成：耗时 {time.time()-t_start:.1f}s'
              f'{"" if not used_full else "（回退全范围）"}')
        print(f'    最优 yaw={best_yaw:+.1f}°  j2={best_j2:+.1f}°  '
              f'j3={best_j3:+.1f}°  '
              f'Δj4={math.degrees(abs(best_q[3]-j4_start)):+.0f}°')
        return best_yaw, best_q
    # ============ 规划 + 执行 ============
    def plan_traj(self, q_target_5, vel=0.10, acc=0.10,
                  start_q5=None, timeout=15.0):
        req = GetMotionPlan.Request()
        mpr = MotionPlanRequest()
        mpr.group_name = GROUP_NAME
        mpr.num_planning_attempts = 10
        mpr.allowed_planning_time = 10.0
        mpr.max_velocity_scaling_factor = vel
        mpr.max_acceleration_scaling_factor = acc
        ws = WorkspaceParameters()
        ws.min_corner.x = -3.0; ws.min_corner.y = -3.0; ws.min_corner.z = -3.0
        ws.max_corner.x = 3.0;  ws.max_corner.y = 3.0;  ws.max_corner.z = 3.0
        mpr.workspace_parameters = ws
        if start_q5 is not None:
            mpr.start_state.joint_state.name = JOINT_ALL
            mpr.start_state.joint_state.position = list(start_q5) + [0.0]
        jcs = []
        for name, p in zip(JOINT_ALL, list(q_target_5) + [0.0]):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(p)
            jc.tolerance_above = 0.005
            jc.tolerance_below = 0.005
            jc.weight = 1.0
            jcs.append(jc)
        c = Constraints()
        c.joint_constraints = jcs
        mpr.goal_constraints = [c]
        req.motion_plan_request = mpr
        fut = self.plan_client.call_async(req)
        if not self._wait(fut, timeout):
            return None
        r = fut.result()
        if r is None or r.motion_plan_response.error_code.val != 1:
            return None
        traj = r.motion_plan_response.trajectory
        if len(traj.joint_trajectory.points) < 2:
            return None
        return traj
    def execute_traj_blocking(self, traj, timeout=90.0):
        if self._stop_requested:
            return False, '已急停'
        # ★ 预览模式：只发布到 RViz，不实际执行
        if self.preview_mode:
            self._publish_display_traj(traj)
            t0 = time.time()
            while time.time()-t0 < 0.8:
                QApplication.processEvents()
                time.sleep(0.02)
            return True, 'preview'
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = traj
        send_fut = self.exec_client.send_goal_async(goal)
        if not self._wait(send_fut, 10.0):
            return False, '发送超时'
        gh = send_fut.result()
        if gh is None or not gh.accepted:
            return False, 'goal被拒绝'
        self._active_exec_goal = gh
        try:
            res_fut = gh.get_result_async()
            if not self._wait(res_fut, timeout):
                return False, '执行超时'
            rw = res_fut.result()
            if rw is None:
                return False, '无结果'
            ec = rw.result.error_code.val
            if ec == 1:
                return True, ''
            elif ec == -3:
                return False, '已取消'
            else:
                return False, f'失败({ec})'
        finally:
            self._active_exec_goal = None

    def _publish_display_traj(self, traj):
        """累加发布：所有已发布的段拼接，RViz 连续播放"""
        if traj is None:
            return
        if not self._preview_trajs:
            rs = RobotState()
            rs.joint_state.name = list(JOINT_ALL)
            pts = traj.joint_trajectory.points
            if pts:
                rs.joint_state.position = list(pts[0].positions)
            else:
                q = self.get_q_enc_5()
                rs.joint_state.position = (
                    list(q) + [0.0]) if q is not None else [0.0]*6
            self._preview_start_state = rs
        self._preview_trajs.append(traj)

        display = DisplayTrajectory()
        display.model_id = ''
        display.trajectory_start = self._preview_start_state
        for t in self._preview_trajs:
            display.trajectory.append(t)
        for _ in range(3):
            self.display_pub.publish(display)
            QApplication.processEvents()
            time.sleep(0.05)
        print(f'  📺 累加发布 {len(self._preview_trajs)} 段到 /display_planned_path')

    def _publish_display_trajs(self, traj_list, start_q5):
        """多段累加发布（躺平用）"""
        if not traj_list:
            return
        if not self._preview_trajs:
            rs = RobotState()
            rs.joint_state.name = list(JOINT_ALL)
            rs.joint_state.position = list(start_q5) + [0.0]
            self._preview_start_state = rs
        self._preview_trajs.extend(traj_list)

        display = DisplayTrajectory()
        display.model_id = ''
        display.trajectory_start = self._preview_start_state
        for t in self._preview_trajs:
            display.trajectory.append(t)
        for _ in range(3):
            self.display_pub.publish(display)
            QApplication.processEvents()
            time.sleep(0.05)
        print(f'  📺 累加发布 {len(self._preview_trajs)} 段（本次 +{len(traj_list)}）')
    # ============ 离线表一步到位 ============
    def send_goal_pose_offline(self, p_target_m, quat, start_q5, desc='move'):
        """位姿目标：离线表逆补偿 + IK + 一次规划执行"""
        p_target_m = np.asarray(p_target_m, dtype=float)
        q_predict = list(start_q5)
        p_ik_target = None
        delta_bend = None
        q_ik_final = None

        for _ in range(OFFLINE_PREDICT_ITERS):
            p_enc = self.tip_urdf(q_predict)
            p_off = self.tip_offline(q_predict)
            if p_enc is None or p_off is None:
                return False, None
            delta_bend = p_off - p_enc
            p_ik_target = p_target_m - delta_bend
            q_ik = self._solve_ik_multi_seed(p_ik_target, quat, q_predict)
            if q_ik is None:
                break
            q_predict = q_ik
            q_ik_final = q_ik

        if q_ik_final is None:
            print(f'  ❌ {desc}: IK 失败')
            return False, None

        print(f'  {desc}: 目标={p_target_m.round(3)}  '
              f'弯曲={(delta_bend*1000).round(1)}mm  '
              f'IK={np.round(q_ik_final, 2)}')

        traj = self.plan_traj(q_ik_final, vel=OFFLINE_STEP_VEL,
                              acc=0.10, start_q5=list(start_q5))
        if traj is None:
            print(f'  ❌ {desc}: 规划失败')
            return False, None

        ok, msg = self.execute_traj_blocking(traj, timeout=120.0)
        if not ok:
            print(f'  ❌ {desc}: 执行失败 {msg}')
            return False, None

        # ★ 预览模式：返回 IK 目标关节，而不是实际状态
        # ★ 预览模式：返回规划轨迹末点（与发布到 RViz 的轨迹一致，避免下一步跳变）
        if self.preview_mode:
            pts = traj.joint_trajectory.points
            q_end = list(pts[-1].positions[:5]) if pts else list(q_ik_final)
            print(f'  ✅ {desc}: [预览] 已发布，返回规划末点')
            return True, q_end

        self.settle(0.5)
        q_after = self.get_q_enc_5()
        p_actual = self.tip_offline(q_after) if q_after is not None else None
        if p_actual is not None:
            e = (p_actual - p_target_m) * 1000.0
            print(f'  ✅ {desc}: |e|={np.linalg.norm(e):.1f}mm  '
                  f'e=({e[0]:+.1f},{e[1]:+.1f},{e[2]:+.1f})')
        return True, q_after

    def _solve_ik_multi_seed(self, pos, quat, start_q5):
        random.seed(42)
        seeds = [list(start_q5)]
        for _ in range(9):
            s = [start_q5[i]+random.uniform(-0.5, 0.5) for i in range(5)]
            s[1] = max(0.0, min(1.5708, s[1]))
            s[4] = max(-3.1416, min(0.5236, s[4]))
            seeds.append(s)
        candidates = []
        for sd in seeds:
            q = self.solve_ik(pos, quat, seed=sd)
            if q is None:
                continue
            if q[1] < 0.0 or q[1] > 1.5708:
                continue
            if q[4] < -3.1416 or q[4] > 0.5236:
                continue
            candidates.append(q)
        if not candidates:
            return None

        def score(q):
            s = 0.0
            for i in range(5):
                s += abs(q[i] - start_q5[i])
            return s
        return min(candidates, key=score)

    def _send_goal_joint(self, target_q5, start_q5=None, desc='joint',
                         vel=OFFLINE_STEP_VEL):
        traj = self.plan_traj(target_q5, vel=vel,
                              acc=0.20, start_q5=start_q5)
        if traj is None:
            return False, None
        ok, _ = self.execute_traj_blocking(traj, timeout=120.0)
        if not ok:
            return False, None
        pts = traj.joint_trajectory.points
        return True, (list(pts[-1].positions[:5]) if pts else list(target_q5))
    def _send_goal_joint_precise(self, target_q5, start_q5=None, desc='joint',
                                  vel=OFFLINE_STEP_VEL, max_iters=3,
                                  tol_deg=0.03):
        """关节目标 + 闭环修正：执行后读编码器，偏差 > tol_deg 就再补一次
        只给"归零"用，其他步骤仍用 _send_goal_joint（不影响规划成功率）
        """
        tq = list(target_q5)
        q_cur = start_q5
        q_actual = q_cur

        for i in range(max_iters):
            ok, _ = self._send_goal_joint(
                tq, start_q5=q_cur, desc=f'{desc}-{i+1}', vel=vel)
            if not ok:
                return False, q_cur

            self.settle(0.4)
            q_actual = self.get_q_enc_5()
            if q_actual is None:
                return False, q_cur

            err_deg = np.degrees(np.abs(np.array(q_actual) - np.array(tq)))
            max_err = float(np.max(err_deg))
            print(f'  {desc} 第 {i+1} 次：最大误差 {max_err:.3f}°  '
                  f'（j1={np.degrees(q_actual[0]):+.2f}° '
                  f'j2={np.degrees(q_actual[1]):+.2f}° '
                  f'j3={np.degrees(q_actual[2]):+.2f}° '
                  f'j4={np.degrees(q_actual[3]):+.2f}° '
                  f'j5={np.degrees(q_actual[4]):+.2f}°）')

            if max_err < tol_deg:
                return True, list(q_actual)

            # 用实际编码器位置作为下一次起点，让规划器补差值
            q_cur = list(q_actual)

        print(f'  ⚠️ {desc}：{max_iters} 次后仍有 '
              f'{np.degrees(np.max(np.abs(np.array(q_actual) - np.array(tq)))):.3f}° 误差')
        return False, list(q_actual)
    def go_to_near_zero(self, start_q5=None):
        target = [0.15]*5
        return self._send_goal_joint(target, start_q5, '近零')

    def go_to_zero(self, start_q5=None):
        target = [0.0]*5
        return self._send_goal_joint_precise(target, start_q5, '归零',
                                              max_iters=3, tol_deg=0.03)

    # ============ 笛卡尔旋转（倾斜/恢复） ============
    def cartesian_rotate_step(self, start_q5, angle_deg, yaw_deg=0.0,
                               use_yaw_offset=True, max_step=0.005,
                               j4_tol=CART_J4_TOL, label='cart'):
        if start_q5 is None or self._stop_requested:
            return False, None
        pose = self.fk_link6(start_q5)  # 用 link6 求 tip 姿态
        if pose is None:
            return False, None
        R6, p6 = pose
        tip_pos = (R6 @ TOOL_T + p6)
        q_start = (list(np.array([
            [R6[0,0], R6[0,1], R6[0,2]],
            [R6[1,0], R6[1,1], R6[1,2]],
            [R6[2,0], R6[2,1], R6[2,2]],
        ])))
        # 用 FK 求 tip 姿态
        pose_tip = self._fk_tip_pose(start_q5)
        if pose_tip is None:
            return False, None
        tip_pos = np.array([pose_tip.position.x,
                            pose_tip.position.y,
                            pose_tip.position.z])
        q_start = (pose_tip.orientation.x, pose_tip.orientation.y,
                   pose_tip.orientation.z, pose_tip.orientation.w)

        angle = math.radians(angle_deg)
        if use_yaw_offset:
            horiz = np.array([tip_pos[0], tip_pos[1], 0.0])
            n = np.linalg.norm(horiz)
            horiz = horiz/n if n > 1e-6 else np.array([1.0, 0.0, 0.0])
            yaw_rad = math.radians(yaw_deg)
            Rz = np.array([
                [math.cos(yaw_rad), -math.sin(yaw_rad), 0],
                [math.sin(yaw_rad),  math.cos(yaw_rad), 0],
                [0,                  0,                 1]
            ])
            horiz_rot = Rz @ horiz
            horiz_rot = horiz_rot/np.linalg.norm(horiz_rot)
            rot_axis = np.cross(horiz_rot, np.array([0, 0, 1.0]))
            rot_axis = rot_axis/np.linalg.norm(rot_axis)
        else:
            rot_axis = np.array([0.0, 1.0, 0.0])

        q_rot = _quat_from_axis_angle(rot_axis, angle)
        q_end = _quat_mul(q_rot, q_start)

        wp = Pose()
        wp.position.x = float(tip_pos[0])
        wp.position.y = float(tip_pos[1])
        wp.position.z = float(tip_pos[2])
        wp.orientation.x = float(q_end[0])
        wp.orientation.y = float(q_end[1])
        wp.orientation.z = float(q_end[2])
        wp.orientation.w = float(q_end[3])

        req = GetCartesianPath.Request()
        req.header.frame_id = BASE_FRAME
        req.start_state.joint_state.name = JOINT_ALL
        req.start_state.joint_state.position = list(start_q5) + [0.0]
        req.group_name = GROUP_NAME
        req.link_name = EE_LINK
        req.max_step = max_step
        req.jump_threshold = 0.0
        req.avoid_collisions = False
        req.waypoints = [wp]

        jc4 = JointConstraint()
        jc4.joint_name = 'j4'
        jc4.position = float(start_q5[3])
        jc4.tolerance_above = float(j4_tol)
        jc4.tolerance_below = float(j4_tol)
        jc4.weight = 1.0
        req.path_constraints.joint_constraints.append(jc4)

        fut = self.cart_client.call_async(req)
        if not self._wait(fut, 30.0):
            print(f'  ❌ {label}: cart 超时')
            return False, None
        r = fut.result()
        if r is None:
            return False, None
        print(f'  {label}: fraction={r.fraction*100:.1f}%  '
              f'pts={len(r.solution.joint_trajectory.points)}')
        if r.fraction < 0.99:
            return False, None

        ok, msg = self.execute_traj_blocking(r.solution, timeout=120.0)
        if not ok:
            print(f'  ❌ {label}: exec {msg}')
            return False, None

        pts = r.solution.joint_trajectory.points
        return True, (list(pts[-1].positions[:5]) if pts else None)

    def _fk_tip_pose(self, q_5):
        q6 = list(q_5) + [0.0]
        req = GetPositionFK.Request()
        req.header.frame_id = BASE_FRAME
        req.fk_link_names = [EE_LINK]
        req.robot_state.joint_state.name = JOINT_ALL
        req.robot_state.joint_state.position = q6
        fut = self.fk_client.call_async(req)
        if not self._wait(fut, 3.0):
            return None
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        return r.pose_stamped[0].pose
    def _get_tip_corrected(self, q_5, tip_pos_target, use_offline=True):
        """计算 URDF IK 目标位置，让物理末端落在 tip_pos_target
        use_offline=False: 预览模式，直接返回原 tip_pos（URDF 路径）
        use_offline=True:  执行模式，用离线表逆补偿让物理末端不动
        """
        if not use_offline or _OFFLINE_COEF is None:
            return np.array(tip_pos_target, dtype=float)
        p_enc = self.tip_urdf(q_5)
        p_off = self.tip_offline(q_5)
        if p_enc is None or p_off is None:
            return np.array(tip_pos_target, dtype=float)
        delta_bend = p_off - p_enc
        return np.array(tip_pos_target, dtype=float) - delta_bend



    def _retime_uniform_arclength(self, merged_rt, total_duration,
                                   sample_dt=0.01):
        """纯匀速弧长重定时：按关节累积弧长均匀分配时间
        消除每段 TOTG 独立加减速，段边界速度连续
        """
        pts = list(merged_rt.joint_trajectory.points)
        if len(pts) < 4:
            return merged_rt

        # 1. 提取位置（时间重复时用后一个点的位置）
        times = []
        positions = []
        for pt in pts:
            t = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            if times and abs(t - times[-1]) < 1e-6:
                positions[-1] = list(pt.positions)
            else:
                times.append(t)
                positions.append(list(pt.positions))

        positions = np.array(positions)
        n = len(positions)
        if n < 4:
            return merged_rt

        # 2. 累积关节弧长
        diffs = np.diff(positions, axis=0)
        dists = np.linalg.norm(diffs, axis=1)
        s = np.concatenate([[0.0], np.cumsum(dists)])
        S = s[-1]
        if S < 1e-6:
            return merged_rt

        # 3. 去重 s：平台处保留最后一点（段边界保留段末点位置）
        keep = [0]
        for i in range(1, n):
            if s[i] - s[keep[-1]] > 1e-9:
                keep.append(i)
            else:
                keep[-1] = i
        s = s[keep]
        positions = positions[keep]
        S = s[-1]

        # 4. 纯匀速：s 对 t 线性
        T = total_duration
        n_samples = int(round(T / sample_dt)) + 1
        t_new = np.linspace(0.0, T, n_samples)
        s_new = S * t_new / T

        # 5. 按弧长插值关节位置（s 严格递增，np.interp 安全）
        pos_new = np.zeros((n_samples, positions.shape[1]))
        for j in range(positions.shape[1]):
            pos_new[:, j] = np.interp(s_new, s, positions[:, j])

        # 6. 速度和加速度
        vel = np.gradient(pos_new, sample_dt, axis=0)
        acc = np.gradient(vel, sample_dt, axis=0)

        # 7. 构建新轨迹
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        from moveit_msgs.msg import RobotTrajectory

        new_jt = JointTrajectory()
        new_jt.header = merged_rt.joint_trajectory.header
        new_jt.joint_names = list(merged_rt.joint_trajectory.joint_names)
        for i in range(n_samples):
            pt = JointTrajectoryPoint()
            pt.positions = list(pos_new[i])
            pt.velocities = list(vel[i])
            pt.accelerations = list(acc[i])
            sec = int(t_new[i])
            nsec = int((t_new[i] - sec) * 1e9)
            pt.time_from_start = Duration(sec=sec, nanosec=nsec)
            new_jt.points.append(pt)

        new_rt = RobotTrajectory()
        new_rt.joint_trajectory = new_jt

        # 诊断：速度大小分布
        v_norm = np.linalg.norm(vel, axis=1)
        print(f'  🌀 匀速弧长重定时：{n_samples} 点，'
              f'|v| 范围 [{v_norm.min():.4f}, {v_norm.max():.4f}] rad/s，'
              f'均值 {v_norm.mean():.4f}')
                # 诊断：抽样验证末端位置偏差
        n_check = min(10, n_samples)
        idxs = np.linspace(0, n_samples - 1, n_check).astype(int)
        max_dev = 0.0
        ref_pos = None
        for i in idxs:
            q5 = list(pos_new[i][:5])
            p = self.tip_urdf(q5)
            if p is None:
                continue
            if ref_pos is None:
                ref_pos = p
            else:
                dev = np.linalg.norm(p - ref_pos) * 1000
                max_dev = max(max_dev, dev)
        if ref_pos is not None:
            print(f'  📐 末端位置偏差（相对首点）最大 {max_dev:.2f}mm')      
        return new_rt    

    def _retime_smooth(self, rt, total_duration,
                       sample_dt=0.01, label=''):
        """弧长 + smootherstep 重定时。
        性质：φ'(0)=φ'(1)=φ''(0)=φ''(1)=0 → 首尾速度、加速度严格为 0；
        中段速度峰均比 ≈1.9；完全丢掉 TOTG 的"奇异点憋—出区放"时间结构。
        """
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        from moveit_msgs.msg import RobotTrajectory

        pts = rt.joint_trajectory.points
        if len(pts) < 2:
            return rt

        # 1. 提取位置（重复时间戳保留末点）
        times, positions = [], []
        for pt in pts:
            t = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            if times and abs(t - times[-1]) < 1e-9:
                positions[-1] = list(pt.positions)
            else:
                times.append(t)
                positions.append(list(pt.positions))
        positions = np.asarray(positions, dtype=float)
        if len(positions) < 2:
            return rt

        # 2. 关节空间累积弧长
        diffs = np.diff(positions, axis=0)
        ds = np.linalg.norm(diffs, axis=1)
        s = np.concatenate([[0.0], np.cumsum(ds)])
        S = float(s[-1])
        if S < 1e-9:
            return rt

        # 3. 去重（平台处保留段末点）
        keep = [0]
        for i in range(1, len(s)):
            if s[i] - s[keep[-1]] > 1e-9:
                keep.append(i)
            else:
                keep[-1] = i
        s = s[keep]
        positions = positions[keep]
        S = s[-1]

        # 4. smootherstep 时间轮廓
        T = float(total_duration)
        n = max(4, int(round(T / sample_dt)) + 1)
        t_new = np.linspace(0.0, T, n)
        u = t_new / T
        phi = u*u*u*(u*(u*6.0 - 15.0) + 10.0)
        s_new = S * phi

        # 5. 按弧长插值关节位置
        pos_new = np.zeros((n, positions.shape[1]))
        for j in range(positions.shape[1]):
            pos_new[:, j] = np.interp(s_new, s, positions[:, j])

        # 6. 速度和加速度
        vel = np.gradient(pos_new, sample_dt, axis=0)
        acc = np.gradient(vel, sample_dt, axis=0)

        # 7. 体检
        v_norm = np.linalg.norm(vel, axis=1)
        peak_ratio = v_norm.max() / max(v_norm.mean(), 1e-9)
        print(f'  🌀 [{label}] smootherstep 重定时：{n} 点，'
              f'|v|峰={v_norm.max():.4f} 均={v_norm.mean():.4f}  '
              f'峰均比={peak_ratio:.2f}')

        # 8. 组装
        jt = JointTrajectory()
        jt.header = rt.joint_trajectory.header
        jt.joint_names = list(rt.joint_trajectory.joint_names)
        for i in range(n):
            jp = JointTrajectoryPoint()
            jp.positions = list(pos_new[i])
            jp.velocities = list(vel[i])
            jp.accelerations = list(acc[i])
            sec = int(t_new[i])
            nsec = int(round((t_new[i] - sec) * 1e9))
            if nsec >= 1_000_000_000:
                sec += 1
                nsec -= 1_000_000_000
            jp.time_from_start = Duration(sec=sec, nanosec=nsec)
            jt.points.append(jp)

        new_rt = RobotTrajectory()
        new_rt.joint_trajectory = jt
        return new_rt        
    def lay_down_cartesian_single_call(self, start_q5, angle_deg, yaw_deg=0.0,
                                        num_waypoints=12, max_step=0.003,
                                        j4_tol=3.0, label='躺平',
                                        total_duration=15.0):
        """躺平：一次 CartesianPath 给 N 个途经点 → MoveIt 生成连续平滑轨迹
        只有 1 次加速、1 次减速，无段间归零
        """
        if start_q5 is None:
            return False, None

        pose = self._fk_tip_pose(start_q5)
        if pose is None:
            return False, None
        tip_pos = np.array([pose.position.x, pose.position.y, pose.position.z])
        q_start_quat = (pose.orientation.x, pose.orientation.y,
                        pose.orientation.z, pose.orientation.w)

        # 计算旋转轴
        angle_total = math.radians(angle_deg)
        horiz = np.array([tip_pos[0], tip_pos[1], 0.0])
        n = np.linalg.norm(horiz)
        horiz = horiz/n if n > 1e-6 else np.array([1.0, 0.0, 0.0])
        yaw_rad = math.radians(yaw_deg)
        Rz = np.array([
            [math.cos(yaw_rad), -math.sin(yaw_rad), 0],
            [math.sin(yaw_rad),  math.cos(yaw_rad), 0],
            [0,                  0,                 1]
        ])
        horiz_rot = Rz @ horiz
        horiz_rot = horiz_rot/np.linalg.norm(horiz_rot)
        rot_axis = np.cross(horiz_rot, np.array([0, 0, 1.0]))
        rot_axis = rot_axis/np.linalg.norm(rot_axis)

        use_offline_comp = not self.preview_mode

        # 目标物理位置（执行：B 点物理位置；预览：B 点 URDF 位置）
        if use_offline_comp:
            p_phys_target = self.tip_offline(start_q5)
            if p_phys_target is None:
                p_phys_target = np.array(tip_pos)
            # 用起始 q 的形变做基准补偿
            p_enc0 = self.tip_urdf(start_q5)
            p_off0 = self.tip_offline(start_q5)
            delta_bend0 = (p_off0 - p_enc0) if (p_enc0 is not None and p_off0 is not None) \
                          else np.zeros(3)
            print(f'  🔧 {label}: 一次 CartesianPath，物理目标 = '
                  f'({p_phys_target[0]*1000:+.1f}, {p_phys_target[1]*1000:+.1f}, '
                  f'{p_phys_target[2]*1000:+.1f})mm')
        else:
            p_phys_target = np.array(tip_pos)
            delta_bend0 = np.zeros(3)
            print(f'  🔍 {label}: 一次 CartesianPath，URDF 目标 = '
                  f'({p_phys_target[0]*1000:+.1f}, {p_phys_target[1]*1000:+.1f}, '
                  f'{p_phys_target[2]*1000:+.1f})mm')

        # 构造所有途经点
        # ★ 终点位置（URDF 坐标）
        wp_pos_end = p_phys_target - delta_bend0

        # ★ 枚举 yaw 找 j2/j3 最小的终点（躺平后方向自由）
        best_yaw_deg, q_end_best = self._find_best_lay_down_yaw(
            start_q5, angle_total, yaw_deg,
            rot_axis, q_start_quat, wp_pos_end.tolist())
        if q_end_best is not None:
            print(f'  🎯 {label}: 选用 yaw={best_yaw_deg:+.1f}° 的终点分支')
        else:
            print(f'  ⚠️ {label}: 终点枚举失败，用默认 yaw={yaw_deg:+.1f}°')
            best_yaw_deg = yaw_deg

        # 构造所有途经点：倾倒 + 平滑过渡 yaw
        waypoints = []
        for i in range(1, num_waypoints + 1):
            t = i / num_waypoints
            # 倾倒 t*angle_total
            q_rot = _quat_from_axis_angle(rot_axis, angle_total * t)
            q_tilted = _quat_mul(q_rot, q_start_quat)
            # 同时绕世界 z 轴转 t*best_yaw
            yaw_rad_t = math.radians(best_yaw_deg) * t
            q_yaw = _quat_from_axis_angle([0.0, 0.0, 1.0], yaw_rad_t)
            q_end = _quat_mul(q_yaw, q_tilted)

            wp = Pose()
            wp.position.x = float(wp_pos_end[0])
            wp.position.y = float(wp_pos_end[1])
            wp.position.z = float(wp_pos_end[2])
            wp.orientation.x = float(q_end[0])
            wp.orientation.y = float(q_end[1])
            wp.orientation.z = float(q_end[2])
            wp.orientation.w = float(q_end[3])
            waypoints.append(wp)

        # 一次 CartesianPath
        req = GetCartesianPath.Request()
        req.header.frame_id = BASE_FRAME
        req.start_state.joint_state.name = JOINT_ALL
        req.start_state.joint_state.position = list(start_q5) + [0.0]
        req.group_name = GROUP_NAME
        req.link_name = EE_LINK
        req.max_step = max_step
        req.jump_threshold = 0.0
        req.avoid_collisions = False
        req.waypoints = waypoints

        jc4 = JointConstraint()
        jc4.joint_name = 'j4'
        jc4.position = float(start_q5[3])
        jc4.tolerance_above = float(j4_tol)
        jc4.tolerance_below = float(j4_tol)
        jc4.weight = 1.0
        req.path_constraints.joint_constraints.append(jc4)

        fut = self.cart_client.call_async(req)
        if not self._wait(fut, 60.0):
            print(f'  ❌ {label}: cart 超时')
            return False, None
        r = fut.result()
        if r is None:
            return False, None

        frac = r.fraction * 100
        n_pts = len(r.solution.joint_trajectory.points)
        print(f'  {label}: fraction={frac:.1f}%  pts={n_pts}  '
              f'waypoints={num_waypoints}')

        if frac < 99.0:
            print(f'  ❌ {label}: fraction 不足，失败')
            return False, None

        # 检查 URDF/物理误差
        if r.solution.joint_trajectory.points:
            q_end_actual = list(r.solution.joint_trajectory.points[-1].positions[:5])
            p_enc_end = self.tip_urdf(q_end_actual)
            urdf_err_mm = -1.0
            if p_enc_end is not None:
                urdf_err_mm = np.linalg.norm(
                    p_enc_end - (p_phys_target - delta_bend0)) * 1000
            phys_err_mm = -1.0
            if use_offline_comp:
                p_off_end = self.tip_offline(q_end_actual)
                if p_off_end is not None:
                    phys_err_mm = np.linalg.norm(p_off_end - p_phys_target) * 1000

            msg = f'  {label} 终点: URDF误差={urdf_err_mm:.2f}mm'
            if use_offline_comp:
                msg += f'  物理误差={phys_err_mm:.2f}mm'
            print(msg)

        # ★ 时间重映射：保证总时长 = total_duration
        # ★ smootherstep 重定时：扔掉 TOTG 的"憋—放"时间结构
        r.solution = self._retime_smooth(
            r.solution, total_duration,
            sample_dt=0.01, label=label)

        # 重定时后重新拿一次 pts 引用（下游诊断和返回值都要用）
        orig_pts = r.solution.joint_trajectory.points

        # 预览：累加发布
        if self.preview_mode:
            if not self._preview_trajs:
                rs = RobotState()
                rs.joint_state.name = list(JOINT_ALL)
                rs.joint_state.position = list(start_q5) + [0.0]
                self._preview_start_state = rs
            self._preview_trajs.append(r.solution)
            # 诊断：抽样验证末端位置偏差
            n_check = min(10, len(orig_pts))
            idxs = np.linspace(0, len(orig_pts) - 1, n_check).astype(int)
            max_dev = 0.0
            ref_pos = None
            for i in idxs:
                q5 = list(orig_pts[i].positions[:5])
                p = self.tip_urdf(q5)
                if p is None:
                    continue
                if ref_pos is None:
                    ref_pos = p
                else:
                    dev = np.linalg.norm(p - ref_pos) * 1000
                    max_dev = max(max_dev, dev)
            if ref_pos is not None:
                print(f'  📐 一次规划末端偏差最大 {max_dev:.2f}mm')
            display = DisplayTrajectory()
            display.model_id = ''
            display.trajectory_start = self._preview_start_state
            for t in self._preview_trajs:
                display.trajectory.append(t)
            for _ in range(3):
                self.display_pub.publish(display)
                QApplication.processEvents()
                time.sleep(0.05)
            print(f'  📺 累加发布 {len(self._preview_trajs)} 段到 /display_planned_path')
            return True, list(orig_pts[-1].positions[:5]) if orig_pts else list(start_q5)

        # 执行
        ok, msg = self.execute_traj_blocking(
            r.solution, timeout=total_duration + 60.0)
        if not ok:
            print(f'  ❌ {label}: 执行失败 {msg}')
            return False, None

        return True, (list(orig_pts[-1].positions[:5])
                      if orig_pts else list(start_q5))
    def stepwise_cartesian_j4_soft(self, start_q5, angle_deg, yaw_deg=0.0,
                                    num_waypoints=18, j4_tol=STEP_J4_TOL,
                                    label='stepwise'):
        if start_q5 is None:
            return False, None
        pose = self._fk_tip_pose(start_q5)
        if pose is None:
            return False, None
        tip_pos = (pose.position.x, pose.position.y, pose.position.z)
        q_start = (pose.orientation.x, pose.orientation.y,
                   pose.orientation.z, pose.orientation.w)

        angle = math.radians(angle_deg)
        horiz = np.array([tip_pos[0], tip_pos[1], 0.0])
        n = np.linalg.norm(horiz)
        horiz = horiz/n if n > 1e-6 else np.array([1.0, 0.0, 0.0])
        yaw_rad = math.radians(yaw_deg)
        Rz = np.array([
            [math.cos(yaw_rad), -math.sin(yaw_rad), 0],
            [math.sin(yaw_rad),  math.cos(yaw_rad), 0],
            [0,                  0,                 1]
        ])
        horiz_rot = Rz @ horiz
        horiz_rot = horiz_rot/np.linalg.norm(horiz_rot)
        rot_axis = np.cross(horiz_rot, np.array([0, 0, 1.0]))
        rot_axis = rot_axis/np.linalg.norm(rot_axis)

        q_rot = _quat_from_axis_angle(rot_axis, angle)
        q_end = _quat_mul(q_rot, q_start)

        # ★ alt_seeds 的 j1 用起始 j1，不再硬编码为 0
        j1_start = start_q5[0]
        j5_start = start_q5[4]
        alt_seeds = [
            list(start_q5),
            [j1_start, 0.5, -0.5, 0.0, j5_start],
            [j1_start, 0.8, -0.8, 0.0, j5_start],
            [j1_start, 1.0, -1.0, 0.0, j5_start],
            [j1_start, 1.2, -1.2, 0.0, j5_start],
            [j1_start, 1.5, -1.5, 0.0, j5_start],
        ]

        # ★ 预览 → URDF 路径不补偿；执行 → 离线表逆补偿
        use_offline_comp = not self.preview_mode
        if use_offline_comp:
            print(f'  🔧 {label}: 执行模式，启用离线表逆补偿（物理末端保持不动）')
        else:
            print(f'  🔍 {label}: 预览模式，使用 URDF 路径（RViz 末端不动）')

        last_q = list(start_q5)
        all_targets = []
        for i in range(1, num_waypoints+1):
            if self._stop_requested:
                print('  🛑 急停中断')
                return False, None
            t = i / num_waypoints
            q_i = slerp_quat(q_start, q_end, t)
            j4_hint = last_q[3]

            # ★ IK 目标位置：根据模式决定是否补偿
            tip_pos_ik = self._get_tip_corrected(
                last_q, tip_pos, use_offline=use_offline_comp)

            candidates = []
            q_t = self.solve_ik_soft_j4(tip_pos_ik, q_i, j4_hint=j4_hint,
                                         j4_tol=j4_tol, seed=last_q)
            if q_t is not None:
                candidates.append(q_t)
            for sd in alt_seeds:
                q_t = self.solve_ik_soft_j4(tip_pos_ik, q_i, j4_hint=j4_hint,
                                             j4_tol=j4_tol, seed=sd)
                if q_t is not None:
                    candidates.append(q_t)

            if not candidates:
                print(f'  ❌ {label} {i}/{num_waypoints}: IK 全部失败')
                return False, None

            # ★ 评分：位置误差为主 + j4 变化次之
            def score(q, target_pos=tip_pos_ik, last=last_q):
                p_fk = self.tip_urdf(q)
                if p_fk is None:
                    return 1e9
                pos_err = np.linalg.norm(
                    np.array(p_fk) - np.array(target_pos)) * 1000  # mm
                j4_err = abs(q[3] - last[3])
                return pos_err + j4_err * 50.0

            best_q = min(candidates, key=score)

            # 打印诊断
            p_fk = self.tip_urdf(best_q)
            if p_fk is not None:
                urdf_err = np.linalg.norm(
                    np.array(p_fk) - np.array(tip_pos_ik)) * 1000
                msg = (f'  {label} {i}/{num_waypoints}: '
                       f'Δj4={math.degrees(best_q[3]-start_q5[3]):+.1f}°  '
                       f'Δj5={math.degrees(best_q[4]-j5_start):+.1f}°  '
                       f'URDF误差={urdf_err:.2f}mm')
                # 执行模式下，检查物理末端是否在 tip_pos 附近
                if use_offline_comp:
                    p_phys = self.tip_offline(best_q)
                    if p_phys is not None:
                        phys_err = np.linalg.norm(
                            np.array(p_phys) - np.array(tip_pos)) * 1000
                        msg += f'  物理误差={phys_err:.2f}mm'
                print(msg)

            all_targets.append(best_q)
            last_q = best_q

        # ★ 预览模式：规划全部段，累加发布到 RViz
        if self.preview_mode:
            print(f'  🔍 {label} 预览：规划 {len(all_targets)} 段 ...')
            preview_trajs = []
            prev_q = list(start_q5)
            for i, tq in enumerate(all_targets):
                if self._stop_requested:
                    return False, None
                traj = self.plan_traj(tq, vel=OFFLINE_STEP_VEL,
                                       acc=0.10, start_q5=prev_q)
                if traj is None:
                    print(f'  ❌ {label} 预览 {i+1}/{num_waypoints} 规划失败')
                    return False, None
                preview_trajs.append(traj)
                pts = traj.joint_trajectory.points
                prev_q = list(pts[-1].positions[:5]) if pts else list(tq)

            self._publish_display_trajs(preview_trajs, start_q5)
            t0 = time.time()
            while time.time()-t0 < 1.5:
                QApplication.processEvents()
                time.sleep(0.02)
            return True, prev_q

        # 执行模式：逐段关节规划 + 执行
        prev_q = list(start_q5)
        for i, tq in enumerate(all_targets):
            if self._stop_requested:
                print('  🛑 急停中断')
                return False, None
            ok, angles = self._send_goal_joint(
                tq, start_q5=prev_q,
                desc=f'{label} {i+1}/{num_waypoints}')
            if not ok:
                return False, None
            if angles:
                prev_q = angles

        return True, prev_q
    # ============ 轨迹合并 / 保存 / 加载 / 执行 ============
    def merge_preview_trajs(self):
        """把 _preview_trajs 里 N 段 RobotTrajectory 合并成单个 JointTrajectory"""
        if not self._preview_trajs:
            return None
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from builtin_interfaces.msg import Duration

        first_jt = self._preview_trajs[0].joint_trajectory
        merged = JointTrajectory()
        merged.header = first_jt.header
        merged.joint_names = list(first_jt.joint_names)

        time_offset_ns = 0
        for rt in self._preview_trajs:
            jt = rt.joint_trajectory
            for pt in jt.points:
                tfs = pt.time_from_start
                pt_ns = tfs.sec * 1_000_000_000 + tfs.nanosec
                new_ns = time_offset_ns + pt_ns
                sec = int(new_ns // 1_000_000_000)
                nsec = int(new_ns % 1_000_000_000)

                jp = JointTrajectoryPoint()
                jp.positions = list(pt.positions)
                jp.velocities = list(pt.velocities) if pt.velocities else [0.0]*len(pt.positions)
                jp.accelerations = list(pt.accelerations) if pt.accelerations else [0.0]*len(pt.positions)
                jp.effort = list(pt.effort) if pt.effort else []
                jp.time_from_start = Duration(sec=sec, nanosec=nsec)
                merged.points.append(jp)

            if jt.points:
                last_tfs = jt.points[-1].time_from_start
                time_offset_ns += last_tfs.sec * 1_000_000_000 + last_tfs.nanosec
                time_offset_ns += 10_000_000  # 段间 10ms 间隔
        return merged
    def save_merged_trajectory(self, path):
        """合并 + 保存为 JSON"""
        merged = self.merge_preview_trajs()
        if merged is None:
            return False, '无轨迹可保存'
        points = []
        for pt in merged.points:
            tfs = pt.time_from_start
            t = tfs.sec + tfs.nanosec * 1e-9
            points.append({
                't': round(t, 6),
                'pos': [round(p, 6) for p in pt.positions],
                'vel': [round(v, 6) for v in pt.velocities] if pt.velocities else [],
                'acc': [round(a, 6) for a in pt.accelerations] if pt.accelerations else [],
            })
        data = {
            'version': '1.0',
            'created': time.strftime('%Y-%m-%d %H:%M:%S'),
            'frame_id': merged.header.frame_id or BASE_FRAME,
            'joint_names': list(merged.joint_names),
            'n_points': len(points),
            'total_duration_sec': points[-1]['t'] if points else 0,
            'n_segments': len(self._preview_trajs),
            'points': points,
        }
        with open(path, 'w') as f:
            json.dump(data, f, indent=2)
        return True, (f'已保存 {len(points)} 点 / {len(self._preview_trajs)} 段 / '
                      f'时长 {data["total_duration_sec"]:.2f}s → {path}')

    def load_trajectory_json(self, path):
        """从 JSON 重建 RobotTrajectory"""
        with open(path, 'r') as f:
            data = json.load(f)
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        from moveit_msgs.msg import RobotTrajectory

        jt = JointTrajectory()
        jt.header.frame_id = data.get('frame_id', BASE_FRAME)
        jt.joint_names = list(data['joint_names'])
        for p in data['points']:
            t = p['t']
            sec = int(t)
            nsec = int(round((t - sec) * 1e9))
            if nsec >= 1_000_000_000:
                sec += 1
                nsec -= 1_000_000_000
            jp = JointTrajectoryPoint()
            jp.positions = list(p['pos'])
            jp.velocities = list(p.get('vel') or [0.0]*len(p['pos']))
            jp.accelerations = list(p.get('acc') or [0.0]*len(p['pos']))
            jp.time_from_start = Duration(sec=sec, nanosec=nsec)
            jt.points.append(jp)

        rt = RobotTrajectory()
        rt.joint_trajectory = jt
        return rt, data

    def execute_saved_trajectory(self, path, preview_only=False,
                                   go_to_start_first=False):
        """加载 + 预览/执行 已保存轨迹
        preview_only=True: 只发布到 RViz，不实际执行
        go_to_start_first=True: 先规划一段普通轨迹走到轨迹起点，再执行
        """
        try:
            rt, meta = self.load_trajectory_json(path)
        except Exception as e:
            return False, f'读取失败: {e}'

        n_pts = len(rt.joint_trajectory.points)
        dur = meta['total_duration_sec']
        tag = '预览' if preview_only else '执行'
        print(f'  🎬 {tag}: {n_pts} 点，时长 {dur:.2f}s')

        # ★ 先对比机器人与轨迹起点
        q_start6 = list(rt.joint_trajectory.points[0].positions)
        q_start5 = q_start6[:5]
        q_now = self.get_q_enc_5()
        if q_now is not None:
            diff = np.abs(np.array(q_start6) - np.array(
                list(q_now) + [0.0]))
            max_diff_deg = float(np.degrees(np.max(diff)))
            print(f'  📏 当前位置与轨迹起点最大偏差 {max_diff_deg:.1f}°')
            if max_diff_deg > 30.0:
                print(f'  ⚠️ 偏差较大，直接执行可能触发速度限制/碰撞保护')

        # ===== 预览模式：只发布到 RViz =====
        if preview_only:
            display = DisplayTrajectory()
            display.model_id = ''
            rs = RobotState()
            rs.joint_state.name = list(JOINT_ALL)
            rs.joint_state.position = q_start6
            display.trajectory_start = rs
            display.trajectory.append(rt)
            for _ in range(3):
                self.display_pub.publish(display)
                QApplication.processEvents()
                time.sleep(0.1)
            print(f'  📺 已发布到 /display_planned_path（预览模式，机器人不动）')
            return True, 'preview'

        # ===== 先走到起点（可选） =====
        if go_to_start_first:
            print(f'  🔧 先走到轨迹起点 ...')
            ok, _ = self._send_goal_joint(
                q_start5, start_q5=q_now, desc='回放前归位')
            if not ok:
                return False, '走到起点失败'
            self.settle(0.5)

        # ===== 实际执行 =====
        self.preview_mode = False
        ok, msg = self.execute_traj_blocking(rt, timeout=600.0)
        return ok, msg
    def shutdown(self):
        self._running = False
        time.sleep(0.2)
        try:
            self.executor.shutdown()
            self.node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass


# ============================================================
# 相机控件（4 点 + A + B）
# ============================================================
class CameraWidget(QLabel):
    points_changed = pyqtSignal(list)
    point_a_changed = pyqtSignal(object)
    point_b_changed = pyqtSignal(object)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(640, 360)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setStyleSheet('background:#000;')
        self.points = []
        self.point_a = None
        self.point_b = None
        self.mode = 'corners'
        self.frame = None
        self._scale = 1.0
        self._offset = (0, 0)

    def update_frame(self, frame_bgr):
        self.frame = frame_bgr
        self._render()

    def _render(self):
        if self.frame is None:
            return
        h, w = self.frame.shape[:2]
        disp = self.frame.copy()
        for i, (x, y) in enumerate(self.points):
            cv2.circle(disp, (int(x), int(y)), 6, (0, 0, 255), -1)
            cv2.putText(disp, str(i+1), (int(x)+10, int(y)-10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        if len(self.points) == 4:
            cv2.polylines(disp, [np.array(self.points, np.int32)],
                          True, (0, 255, 0), 2)
        if self.point_a is not None:
            x, y = self.point_a
            cv2.circle(disp, (int(x), int(y)), 10, (0, 128, 255), -1)
            cv2.putText(disp, 'A', (int(x)+14, int(y)-14),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 128, 255), 2)
        if self.point_b is not None:
            x, y = self.point_b
            cv2.circle(disp, (int(x), int(y)), 10, (255, 0, 128), -1)
            cv2.putText(disp, 'B', (int(x)+14, int(y)-14),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 0, 128), 2)

        if self.mode == 'corners':
            cv2.putText(disp, 'CLICK 4 CORNERS',
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        elif self.mode == 'point_a':
            cv2.putText(disp, 'CLICK POINT A',
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 128, 255), 2)
        elif self.mode == 'point_b':
            cv2.putText(disp, 'CLICK POINT B',
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 128), 2)

        lw, lh = self.width(), self.height()
        sc = min(lw/w, lh/h)
        nw, nh = int(w*sc), int(h*sc)
        resized = cv2.resize(disp, (nw, nh))
        rgb = np.ascontiguousarray(cv2.cvtColor(resized, cv2.COLOR_BGR2RGB))
        qi = QImage(rgb.data, nw, nh, 3*nw, QImage.Format_RGB888).copy()
        self.setPixmap(QPixmap.fromImage(qi))
        self._scale = sc
        self._offset = ((lw-nw)//2, (lh-nh)//2)

    def mousePressEvent(self, e):
        if self.frame is None:
            return
        if e.button() != Qt.LeftButton:
            return
        ox = (e.pos().x() - self._offset[0]) / self._scale
        oy = (e.pos().y() - self._offset[1]) / self._scale
        h, w = self.frame.shape[:2]
        if not (0 <= ox < w and 0 <= oy < h):
            return
        if self.mode == 'corners':
            if len(self.points) < 4:
                self.points.append((ox, oy))
            else:
                self.points = [(ox, oy)]
            self._render()
            self.points_changed.emit(self.points)
        elif self.mode == 'point_a':
            self.point_a = (ox, oy)
            self._render()
            self.point_a_changed.emit(self.point_a)
            self.mode = 'corners'
        elif self.mode == 'point_b':
            self.point_b = (ox, oy)
            self._render()
            self.point_b_changed.emit(self.point_b)
            self.mode = 'corners'

    def clear_all(self):
        self.points = []
        self.point_a = None
        self.point_b = None
        self.mode = 'corners'
        self._render()
        self.points_changed.emit(self.points)
        self.point_a_changed.emit(None)
        self.point_b_changed.emit(None)


# ============================================================
# 主窗口
# ============================================================
class MainWindow(QMainWindow):
    def __init__(self, bridge):
        super().__init__()
        self.bridge = bridge
        self.corners_mm = None
        self.T_cam_obj = None
        self.point_a_px = None
        self.point_b_px = None
        self.A_base_m = None
        self.B_base_m = None

        self._sequence = []
        self._current_idx = 0
        self._running = False
        self._single_step_mode = True
        self._paused = False
        self._imu_sample = None

        self._build_ui()
        self._start_camera()

    def _build_ui(self):
        self.setWindowTitle('平面点选 → A/B → 动作序列（离线表 + 急停 + 单步/全自动）')
        self.resize(1300, 950)

        central = QWidget()
        h = QHBoxLayout(central)
        h.setContentsMargins(4, 4, 4, 4)
        h.setSpacing(4)

        left = QVBoxLayout()
        self.cam_widget = CameraWidget()
        self.cam_widget.points_changed.connect(self._on_points_changed)
        self.cam_widget.point_a_changed.connect(self._on_a_changed)
        self.cam_widget.point_b_changed.connect(self._on_b_changed)
        left.addWidget(self.cam_widget, stretch=1)

        btn_row = QHBoxLayout()
        btn_pick4 = QPushButton('🎯 点 4 角点')
        btn_pick4.clicked.connect(self._on_pick_4)
        btn_row.addWidget(btn_pick4)

        btn_a = QPushButton('🟠 点 A')
        btn_a.setStyleSheet('background:#fff0e0; font-weight:bold;')
        btn_a.clicked.connect(self._on_pick_a)
        btn_row.addWidget(btn_a)

        btn_b = QPushButton('🟣 点 B')
        btn_b.setStyleSheet('background:#ffe0f0; font-weight:bold;')
        btn_b.clicked.connect(self._on_pick_b)
        btn_row.addWidget(btn_b)

        btn_clear = QPushButton('清空')
        btn_clear.clicked.connect(self._on_clear)
        btn_row.addWidget(btn_clear)
        btn_row.addStretch()
        left.addLayout(btn_row)

        self.pts_display = QTextEdit()
        self.pts_display.setReadOnly(True)
        self.pts_display.setStyleSheet(
            'font-family:monospace; font-size:9pt;'
            'background:#111; color:#ddd;')
        self.pts_display.setMaximumHeight(180)
        self.pts_display.setPlainText('点 4 角点 → A → B')
        left.addWidget(self.pts_display)

        h.addLayout(left, stretch=5)

        right_scroll = QScrollArea()
        right_scroll.setWidgetResizable(True)
        right_scroll.setStyleSheet('QScrollArea{border:none;}')
        right_inner = QWidget()
        right = QVBoxLayout(right_inner)

        # 点选状态
        grp_sel = QGroupBox('点选状态')
        gl = QGridLayout()
        gl.addWidget(QLabel('PnP:'), 0, 0)
        self.pnp_label = QLabel('未定位')
        self.pnp_label.setStyleSheet('font-family:monospace; font-size:9pt;')
        gl.addWidget(self.pnp_label, 0, 1)
        gl.addWidget(QLabel('A:'), 1, 0)
        self.a_label = QLabel('未选')
        self.a_label.setStyleSheet('font-family:monospace; font-size:9pt; color:#c70;')
        gl.addWidget(self.a_label, 1, 1)
        gl.addWidget(QLabel('B:'), 2, 0)
        self.b_label = QLabel('未选')
        self.b_label.setStyleSheet('font-family:monospace; font-size:9pt; color:#c07;')
        gl.addWidget(self.b_label, 2, 1)
        grp_sel.setLayout(gl)
        right.addWidget(grp_sel)

        # 手眼参数（只读）
        grp_he = QGroupBox('手眼参数（JSON）')
        gl_he = QGridLayout()
        keys = ['x', 'y', 'z', 'pitch', 'yaw', 'roll']
        for i, k in enumerate(keys):
            row = i // 2; col = (i % 2) * 2
            gl_he.addWidget(QLabel(k), row, col)
            lb = QLabel(f'{HAND_EYE_PARAMS[k]:.2f}')
            lb.setStyleSheet('font-family:monospace;')
            gl_he.addWidget(lb, row, col+1)
        grp_he.setLayout(gl_he)
        right.addWidget(grp_he)

        # IMU 可选标定
        grp_imu = QGroupBox('IMU 零位（可选，仅诊断）')
        l_imu = QVBoxLayout()
        self.imu_status = QLabel('未标定（可选，只影响 j2_phys 诊断记录）')
        self.imu_status.setStyleSheet('font-size:9pt; color:#c00;')
        l_imu.addWidget(self.imu_status)
        self.imu_readout = QLabel('imu=---  std=---')
        self.imu_readout.setStyleSheet('font-family:monospace; font-size:9pt;')
        l_imu.addWidget(self.imu_readout)
        row_imu = QHBoxLayout()
        row_imu.addWidget(QLabel('物理 j2:'))
        self.phys_j2_edit = QLineEdit('0.000')
        self.phys_j2_edit.setMaximumWidth(80)
        self.phys_j2_edit.setStyleSheet('font-family:monospace;')
        row_imu.addWidget(self.phys_j2_edit)
        row_imu.addWidget(QLabel('°'))
        self.btn_imu_sample = QPushButton('📡 采样')
        self.btn_imu_sample.clicked.connect(self._on_imu_sample)
        row_imu.addWidget(self.btn_imu_sample)
        self.btn_imu_confirm = QPushButton('✅ 确认')
        self.btn_imu_confirm.clicked.connect(self._on_imu_confirm)
        self.btn_imu_confirm.setEnabled(False)
        row_imu.addWidget(self.btn_imu_confirm)
        row_imu.addStretch()
        l_imu.addLayout(row_imu)
        grp_imu.setLayout(l_imu)
        right.addWidget(grp_imu)

        # 序列
        grp_seq = QGroupBox('动作序列')
        l_seq = QVBoxLayout()
        self.seq_list = QTextEdit()
        self.seq_list.setReadOnly(True)
        self.seq_list.setStyleSheet(
            'font-family:monospace; font-size:9pt;'
            'background:#1a1a1a; color:#eee;')
        self.seq_list.setMinimumHeight(260)
        l_seq.addWidget(self.seq_list)

        row_mode = QHBoxLayout()
        self.chk_single = QCheckBox('单步（每步暂停）')
        self.chk_single.setChecked(True)
        row_mode.addWidget(self.chk_single)

        self.chk_preview = QCheckBox('🔍 预览（不执行，仅 RViz 显示）')
        self.chk_preview.setStyleSheet('color:#06c; font-weight:bold;')
        row_mode.addWidget(self.chk_preview)
        row_mode.addStretch()
        l_seq.addLayout(row_mode)
        row_act = QHBoxLayout()
        self.btn_start = QPushButton('▶ 开始序列')
        self.btn_start.setStyleSheet(
            'background:#9cf; font-weight:bold; font-size:11pt;')
        self.btn_start.clicked.connect(self._on_start_seq)
        row_act.addWidget(self.btn_start)

        self.btn_resume = QPushButton('⏭ 下一步')
        self.btn_resume.setEnabled(False)
        self.btn_resume.clicked.connect(self._on_resume)
        row_act.addWidget(self.btn_resume)
        self.btn_save_seq = QPushButton('💾 保存序列')
        self.btn_save_seq.setStyleSheet(
            'background:#cfc; font-weight:bold;')
        self.btn_save_seq.setEnabled(False)
        self.btn_save_seq.clicked.connect(self._on_save_sequence)
        row_act.addWidget(self.btn_save_seq)
        self.btn_preview_seq = QPushButton('👁 预览已保存')
        self.btn_preview_seq.setStyleSheet(
            'background:#dfd; font-weight:bold;')
        self.btn_preview_seq.clicked.connect(self._on_preview_saved)
        row_act.addWidget(self.btn_preview_seq)


        self.btn_demo_seq = QPushButton('🎬 演示已保存')
        self.btn_demo_seq.setStyleSheet(
            'background:#fcf; font-weight:bold;')
        self.btn_demo_seq.clicked.connect(self._on_demo_saved)
        row_act.addWidget(self.btn_demo_seq)
        self.btn_estop = QPushButton('🛑 急停')
        self.btn_estop.setStyleSheet(
            'background:#e33; color:white; font-weight:bold;'
            'font-size:12pt; padding:6px;')
        self.btn_estop.setMinimumHeight(40)
        self.btn_estop.clicked.connect(self._on_estop)
        row_act.addWidget(self.btn_estop)
        l_seq.addLayout(row_act)

        grp_seq.setLayout(l_seq)
        right.addWidget(grp_seq)

        # 日志
        grp_log = QGroupBox('日志')
        l_log = QVBoxLayout()
        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setStyleSheet(
            'font-family:monospace; font-size:9pt;'
            'background:#111; color:#ddd;')
        self.log_view.setMinimumHeight(180)
        l_log.addWidget(self.log_view)
        grp_log.setLayout(l_log)
        right.addWidget(grp_log)

        right.addStretch()
        right_scroll.setWidget(right_inner)
        h.addWidget(right_scroll, stretch=4)

        self.setCentralWidget(central)
        self.statusBar().showMessage('请点 4 角点、A、B')

    def _start_camera(self):
        self.cap = cv2.VideoCapture(0)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        if not self.cap.isOpened():
            self._log('❌ 无法打开相机')
        self.timer = QTimer()
        self.timer.timeout.connect(self._on_tick)
        self.timer.start(50)

    def _on_tick(self):
        if self.cap.isOpened():
            ret, frame = self.cap.read()
            if ret:
                self.cam_widget.update_frame(frame)

    # ---------------- 点选 ----------------
    def _on_pick_4(self):
        self.cam_widget.mode = 'corners'
        self.cam_widget.points = []
        self.cam_widget._render()
        self._log('请点击 4 个角点')

    def _on_pick_a(self):
        if len(self.cam_widget.points) < 4:
            QMessageBox.warning(self, '提示', '请先点 4 个角点')
            return
        self.cam_widget.mode = 'point_a'
        self._log('请点击 A 点')

    def _on_pick_b(self):
        if self.point_a_px is None:
            QMessageBox.warning(self, '提示', '请先点 A 点')
            return
        self.cam_widget.mode = 'point_b'
        self._log('请点击 B 点')

    def _on_clear(self):
        self.cam_widget.clear_all()
        self.corners_mm = None
        self.T_cam_obj = None
        self.point_a_px = None
        self.point_b_px = None
        self.A_base_m = None
        self.B_base_m = None
        self.pnp_label.setText('未定位')
        self.a_label.setText('未选')
        self.b_label.setText('未选')
        self._log('已清空')

    def _on_points_changed(self, pts):
        if len(pts) < 4:
            self.T_cam_obj = None
            return
        self._recompute_plane()

    def _on_a_changed(self, pt):
        if pt is None:
            self.A_base_m = None
            self.a_label.setText('未选')
            return
        self.point_a_px = pt
        A = self._pixel_to_base(pt[0], pt[1])
        if A is None:
            self.a_label.setText('反算失败')
            return
        self.A_base_m = A
        self.a_label.setText(
            f'({A[0]*1000:+.1f}, {A[1]*1000:+.1f}, {A[2]*1000:+.1f}) mm')

    def _on_b_changed(self, pt):
        if pt is None:
            self.B_base_m = None
            self.b_label.setText('未选')
            return
        self.point_b_px = pt
        B = self._pixel_to_base(pt[0], pt[1])
        if B is None:
            self.b_label.setText('反算失败')
            return
        self.B_base_m = B
        self.b_label.setText(
            f'({B[0]*1000:+.1f}, {B[1]*1000:+.1f}, {B[2]*1000:+.1f}) mm')

    def _recompute_plane(self):
        pts = self.cam_widget.points
        if len(pts) < 4:
            self.T_cam_obj = None
            return
        try:
            T_base_cam = make_T_base_cam(HAND_EYE_PARAMS)
            objp = np.array([
                [-OBJ_W_MM/2, -OBJ_L_MM/2, 0],
                [ OBJ_W_MM/2, -OBJ_L_MM/2, 0],
                [ OBJ_W_MM/2,  OBJ_L_MM/2, 0],
                [-OBJ_W_MM/2,  OBJ_L_MM/2, 0],
            ], dtype=np.float32)
            pts_arr = np.array(pts, dtype=np.float32)
            ok, rvec, tvec = cv2.solvePnP(
                objp, pts_arr, K, DIST, flags=cv2.SOLVEPNP_SQPNP)
            if not ok:
                return
            rvec, tvec = cv2.solvePnPRefineLM(
                objp, pts_arr, K, DIST, rvec, tvec)
            R_co, _ = cv2.Rodrigues(rvec)
            T_cam_obj = np.eye(4)
            T_cam_obj[:3, :3] = R_co
            T_cam_obj[:3, 3] = tvec.flatten()/1000.0
            self.T_cam_obj = T_cam_obj

            T_base_obj = T_base_cam @ T_cam_obj
            R_bo = T_base_obj[:3, :3]
            t_bo = T_base_obj[:3, 3]
            corners_m = (R_bo @ (objp.T/1000.0)).T + t_bo
            self.corners_mm = corners_m * 1000.0

            proj, _ = cv2.projectPoints(objp, rvec, tvec, K, DIST)
            errs = np.linalg.norm(pts_arr - proj.reshape(-1, 2), axis=1)
            self.pnp_label.setText(
                f'mean={errs.mean():.2f}px max={errs.max():.2f}px')

            lines = [f'PnP: {errs.mean():.2f}px / {errs.max():.2f}px']
            for i in range(4):
                c = self.corners_mm[i]
                lines.append(
                    f'P{i+1}:({c[0]:+.1f},{c[1]:+.1f},{c[2]:+.1f})')
            if self.A_base_m is not None:
                A = self.A_base_m*1000
                lines.append(f'A :({A[0]:+.1f},{A[1]:+.1f},{A[2]:+.1f})')
            if self.B_base_m is not None:
                B = self.B_base_m*1000
                lines.append(f'B :({B[0]:+.1f},{B[1]:+.1f},{B[2]:+.1f})')
            self.pts_display.setPlainText('\n'.join(lines))
        except Exception as e:
            self.pts_display.setPlainText(f'❌ {e}')

    def _pixel_to_base(self, u, v):
        if self.T_cam_obj is None:
            return None
        K_inv = np.linalg.inv(K)
        p_norm = K_inv @ np.array([u, v, 1.0])
        d_cam = p_norm/np.linalg.norm(p_norm)
        R_co = self.T_cam_obj[:3, :3]
        t_co = self.T_cam_obj[:3, 3]
        n_cam = R_co[:, 2]
        denom = float(n_cam @ d_cam)
        if abs(denom) < 1e-6:
            return None
        t = float(n_cam @ t_co)/denom
        if t <= 0:
            return None
        p_cam = t*d_cam
        T_base_cam = make_T_base_cam(HAND_EYE_PARAMS)
        p_base = T_base_cam @ np.append(p_cam, 1.0)
        return p_base[:3]

    # ---------------- IMU 标定（可选） ----------------
    def _on_imu_sample(self):
        self.statusBar().showMessage('📡 采样中...')
        QApplication.processEvents()
        self.bridge.settle(1.5)
        imu_avg, imu_std = self.bridge.get_imu_pitch_avg(1.5)
        q = self.bridge.get_q_enc_5()
        if imu_avg is None or q is None:
            QMessageBox.warning(self, '采样失败', '无 IMU 或 joint_states')
            return
        j2 = math.degrees(q[1])
        self._imu_sample = {'imu_avg': imu_avg, 'imu_std': imu_std, 'j2': j2}
        self.imu_readout.setText(
            f'imu={imu_avg:+.3f}  std={imu_std:.4f}  j2_enc={j2:+.2f}')
        self.phys_j2_edit.setText(f'{j2:.3f}')
        self.btn_imu_confirm.setEnabled(True)

    def _on_imu_confirm(self):
        if self._imu_sample is None:
            return
        try:
            zero_phys = float(self.phys_j2_edit.text().strip())
        except ValueError:
            QMessageBox.warning(self, '输入错误', '需数字')
            return
        self.bridge.imu_zero = self._imu_sample['imu_avg']
        self.bridge.zero_phys = zero_phys
        self.imu_status.setText(
            f'🟢 已标定  imu_zero={self._imu_sample["imu_avg"]:+.3f}°  '
            f'zero_phys={zero_phys:+.3f}°')
        self.imu_status.setStyleSheet('font-size:9pt; color:#080; font-weight:bold;')
        self._log(f'IMU 标定 imu_zero={self._imu_sample["imu_avg"]:+.3f}°  '
                  f'zero_phys={zero_phys:+.3f}°')

    # ---------------- 序列 ----------------
    def _build_sequence(self):
        if self.A_base_m is None or self.B_base_m is None:
            return None
        q_start = self.bridge.get_q_enc_5()
        if q_start is None:
            return None
        pose = self.bridge._fk_tip_pose(q_start)
        if pose is None:
            return None
        q_quat = (pose.orientation.x, pose.orientation.y,
                  pose.orientation.z, pose.orientation.w)

        A = self.A_base_m
        B = self.B_base_m
        A_down = A + np.array([0.0, 0.0, -DROP_DEPTH_M])

        return [
            {'desc': '1. 移动到 A', 'type': 'pose', 'pos': A, 'quat': q_quat},
            {'desc': '2. 垂直向下 1m', 'type': 'pose', 'pos': A_down, 'quat': q_quat},
            {'desc': '3. 姿态倾斜 10°', 'type': 'tilt', 'angle': TILT_ANGLE_DEG},
            {'desc': '4. 姿态恢复', 'type': 'tilt', 'angle': -TILT_ANGLE_DEG},
            {'desc': '5. 竖直提升 1m', 'type': 'pose', 'pos': A, 'quat': q_quat},
            {'desc': '6. 移动到 B', 'type': 'pose', 'pos': B, 'quat': q_quat},
            {'desc': '7. 躺平', 'type': 'lay_down',
             'angle': LAY_DOWN_ANGLE_DEG, 'yaw': LAY_DOWN_YAW_DEG,
             'waypoints': LAY_DOWN_NUM_WAYPOINTS},
            {'desc': '8. 接近零位', 'type': 'near_zero'},
            {'desc': '9. 回归零位', 'type': 'zero'},
        ]

    def _update_seq_list(self):
        if not self._sequence:
            self.seq_list.setPlainText('（未构建）')
            return
        lines = []
        for i, step in enumerate(self._sequence):
            mark = '▶' if i == self._current_idx else ' '
            lines.append(f'{mark} {step["desc"]}')
        self.seq_list.setPlainText('\n'.join(lines))

    def _on_start_seq(self):
        if self._running:
            QMessageBox.warning(self, '提示', '序列运行中')
            return
        if self.A_base_m is None or self.B_base_m is None:
            QMessageBox.warning(self, '提示', '请先选 A 和 B')
            return
        seq = self._build_sequence()
        if seq is None:
            QMessageBox.warning(self, '提示', '构建序列失败')
            return
        self._sequence = seq
        self._current_idx = 0
        self._single_step_mode = self.chk_single.isChecked()
        self._running = True
        self._paused = False
        self.bridge.reset_stop()
        self.bridge.preview_mode = self.chk_preview.isChecked()
        if self.bridge.preview_mode:
            self._single_step_mode = False
        # ★ 清空累加列表（每次序列从头开始）
        self.bridge._preview_trajs = []
        self.bridge._preview_start_state = None
        self._update_seq_list()
        self.btn_start.setEnabled(False)
        self.btn_save_seq.setEnabled(False)   # ★ 新一次序列，先禁用保存
        self.btn_resume.setEnabled(False)
        self._log('='*50)
        self._log(f'▶ 开始序列（{"单步" if self._single_step_mode else "全自动"}）')
        self._log('='*50)
        # ★ 主线程执行，避免跨线程操作 Qt 控件
        self._run_seq()

    def _run_seq(self):
        try:
            QApplication.processEvents()
            q_cur = self.bridge.get_q_enc_5()
            while self._current_idx < len(self._sequence):
                QApplication.processEvents()
                if self.bridge.is_stop():
                    self._log('🛑 急停中断')
                    break
                step = self._sequence[self._current_idx]
                self._update_seq_list()
                self._log(f'\n▶ [{self._current_idx+1}/{len(self._sequence)}] {step["desc"]}')
                QApplication.processEvents()
                ok, q_next = self._exec_step(step, q_cur)
                if not ok:
                    self._log('❌ 动作失败，停止')
                    break
                if q_next is not None:
                    q_cur = q_next
                self._current_idx += 1
                self._update_seq_list()
                QApplication.processEvents()
                if self.bridge.is_stop():
                    self._log('🛑 急停中断')
                    break
                # 单步暂停
                if self._single_step_mode and self._current_idx < len(self._sequence):
                    self._paused = True
                    self.btn_resume.setEnabled(True)
                    self._log('⏸ 单步暂停，点"下一步"继续')
                    while self._paused and not self.bridge.is_stop():
                        QApplication.processEvents()
                        time.sleep(0.05)
                    self.btn_resume.setEnabled(False)
            if self._current_idx >= len(self._sequence):
                self._log('\n🎉 序列完成')
                if self.bridge._preview_trajs:
                    merged = self.bridge.merge_preview_trajs()
                    if merged:
                        dur = 0.0
                        if merged.points:
                            tfs = merged.points[-1].time_from_start
                            dur = tfs.sec + tfs.nanosec * 1e-9
                        self._log(
                            f'📊 已合并 {len(self.bridge._preview_trajs)} 段 → '
                            f'{len(merged.points)} 点，总时长 {dur:.2f}s')
                        self._log('💡 点"💾 保存序列"保存到文件，'
                                  '或"🎬 演示已保存"直接回放')
                        self.btn_save_seq.setEnabled(True)
        except Exception as e:
            import traceback
            self._log(f'❌ 序列异常: {e}\n{traceback.format_exc()}')
        finally:
            self._running = False
            self.btn_start.setEnabled(True)
            self.btn_resume.setEnabled(False)

    def _exec_step(self, step, q_cur):
        t = step['type']
        if t == 'pose':
            return self.bridge.send_goal_pose_offline(
                step['pos'], step['quat'], start_q5=q_cur,
                desc=step['desc'])
        elif t == 'tilt':
            return self.bridge.cartesian_rotate_step(
                q_cur, step['angle'], yaw_deg=0.0,
                j4_tol=CART_J4_TOL, label=step['desc'])
        elif t == 'lay_down':
            # ★ 优先一次 CartesianPath 走完 90°，j4 放开到 ±172°
            ok, q_next = self.bridge.lay_down_cartesian_single_call(
                q_cur, step['angle'], yaw_deg=step['yaw'],
                num_waypoints=18, max_step=0.002,
                j4_tol=2.0, label=step['desc'],
                total_duration=15.0)
            if ok:
                return ok, q_next
            print(f'  ⚠️ 一次规划失败，降级到 8 段分段方案')
            return self.bridge.lay_down_cartesian_segmented(
                q_cur, step['angle'], yaw_deg=step['yaw'],
                num_segments=8, max_step=0.004,
                j4_tol=0.8, label=step['desc'])
        elif t == 'near_zero':
            return self.bridge.go_to_near_zero(start_q5=q_cur)
        elif t == 'zero':
            return self.bridge.go_to_zero(start_q5=q_cur)
        return False, None

    def _on_resume(self):
        if self._paused:
            self._paused = False
            self._log('▶ 继续')
            self.btn_resume.setEnabled(False)

    def _on_estop(self):
        self._log('🛑 用户触发急停')
        self.bridge.request_stop()
        self._paused = False
        self.btn_resume.setEnabled(False)
        self.statusBar().showMessage('🛑 急停中...')
    def _on_save_sequence(self):
        if not self.bridge._preview_trajs:
            QMessageBox.warning(self, '提示',
                                '没有轨迹可保存，请先跑一次预览')
            return
        _ensure_save_dir()
        fname = f'seq_{time.strftime("%Y%m%d_%H%M%S")}.json'
        path = os.path.join(SAVE_DIR, fname)
        ok, msg = self.bridge.save_merged_trajectory(path)
        if ok:
            self._log(f'💾 {msg}')
            QMessageBox.information(self, '保存成功',
                                    f'{msg}\n\n下一次可点"🎬 演示已保存"回放')
        else:
            QMessageBox.warning(self, '保存失败', msg)
    def _on_preview_saved(self):
        _ensure_save_dir()
        files = sorted(
            [f for f in os.listdir(SAVE_DIR) if f.endswith('.json')],
            reverse=True)
        if not files:
            QMessageBox.warning(self, '无文件',
                                f'目录为空：{SAVE_DIR}\n\n'
                                f'先跑一次预览并保存')
            return
        items = files[:20]
        from PyQt5.QtWidgets import QInputDialog
        item, ok = QInputDialog.getItem(
            self, '选择要预览的序列',
            f'目录：{SAVE_DIR}\n（最近 20 个，倒序）',
            items, 0, False)
        if not ok or not item:
            return
        path = os.path.join(SAVE_DIR, item)
        self._log(f'\n👁 预览：{item}')
        QApplication.processEvents()
        try:
            ok, msg = self.bridge.execute_saved_trajectory(
                path, preview_only=True)
            if ok:
                self._log('✅ 预览完成，请在 RViz 中查看动画')
            else:
                self._log(f'❌ 预览失败: {msg}')
        except Exception as e:
            self._log(f'❌ 预览异常: {e}')
    def _on_demo_saved(self):
        _ensure_save_dir()
        files = sorted(
            [f for f in os.listdir(SAVE_DIR) if f.endswith('.json')],
            reverse=True)
        if not files:
            QMessageBox.warning(self, '无文件',
                                f'目录为空：{SAVE_DIR}\n\n'
                                f'先跑一次预览并保存')
            return
        items = files[:20]
        from PyQt5.QtWidgets import QInputDialog
        item, ok = QInputDialog.getItem(
            self, '选择要演示的序列',
            f'目录：{SAVE_DIR}\n（最近 20 个，倒序）',
            items, 0, False)
        if not ok or not item:
            return
        path = os.path.join(SAVE_DIR, item)
        reply = QMessageBox.question(
            self, '确认执行',
            f'文件：\n{item}\n\n'
            f'⚠️ 机器人将实际运动，是否继续？',
            QMessageBox.Yes | QMessageBox.No)
        if reply != QMessageBox.Yes:
            return
        self._log(f'\n🎬 开始演示：{item}')
        self.bridge.reset_stop()
        self.btn_demo_seq.setEnabled(False)
        QApplication.processEvents()
        try:
            ok, msg = self.bridge.execute_saved_trajectory(
                path, go_to_start_first=True)
            if ok:
                self._log('✅ 演示完成')
            else:
                self._log(f'❌ 演示失败: {msg}')
        finally:
            self.btn_demo_seq.setEnabled(True)
    def _log(self, msg):
        ts = time.strftime('%H:%M:%S')
        self.log_view.append(f'[{ts}] {msg}')
        print(f'[{ts}] {msg}')

    def closeEvent(self, e):
        self.bridge.request_stop()
        time.sleep(0.2)
        try:
            self.bridge.shutdown()
        except Exception:
            pass
        if hasattr(self, 'cap'):
            self.cap.release()
        e.accept()


# ============================================================
# 入口
# ============================================================
def main():
    print('[启动] 加载离线表 ...')
    if load_offline_model() is None:
        print('⚠️ 无离线表，位姿移动会退化为无补偿 FK')
    print('[启动] 初始化 ROS ...')
    try:
        bridge = ROSBridge()
    except Exception as e:
        QMessageBox.critical(None, 'ROS 初始化失败', str(e))
        return 1

    win = MainWindow(bridge)
    win.show()

    QMessageBox.information(
        None, '使用说明',
        '操作流程：\n'
        '  1. 点"🎯 点 4 角点"→ 点画面 4 个角点\n'
        '  2. 点"🟠 点 A"→ 点画面 A 点\n'
        '  3. 点"🟣 点 B"→ 点画面 B 点\n'
        '  4. 勾/取消"单步"，点"▶ 开始序列"\n'
        '  5. 单步时点"⏭ 下一步"，随时"🛑 急停"\n\n'
        '动作：A→下1m→倾斜10°→恢复→升1m→B→躺平→近零→归零\n'
        '位姿移动：离线表一步到位（含 RBF）\n'
        '旋转：笛卡尔路径 + j4 软约束\n'
        '相机外参：使用 JSON 参数（120.89/200/-190, 31.57/3.8/4.0）')

    return _qt_app.exec_()


if __name__ == '__main__':
    sys.exit(main())
