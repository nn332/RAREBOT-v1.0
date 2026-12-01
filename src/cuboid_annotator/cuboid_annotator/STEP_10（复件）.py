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
_GLOBAL_J2_OFFSET_DEG = 1.6   # ★ 运行时零点补偿（启动时计算）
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

    return j2_enc_deg + delta + _GLOBAL_J2_OFFSET_DEG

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

def _trapz_t_norm(alpha, T_acc=0.2):
    """梯形速度曲线：alpha=行程进度 [0,1] → t_norm=归一化时间 [0,1]"""
    alpha = max(0.0, min(1.0, alpha))
    if alpha <= 0.0:
        return 0.0
    if alpha >= 1.0:
        return 1.0
    V_max = 1.0 / (1.0 - T_acc)
    s_acc = 0.5 * V_max * T_acc
    s_dec_start = 1.0 - s_acc
    if alpha <= s_acc:
        return math.sqrt(2.0 * alpha * T_acc / V_max)
    elif alpha <= s_dec_start:
        return T_acc + (alpha - s_acc) / V_max
    else:
        remain = 1.0 - alpha
        return 1.0 - math.sqrt(2.0 * remain * T_acc / V_max)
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
        # ★ 加编码器零点校准偏移（每次上电编码器清零导致的绝对角度偏差）
        j2_offset = getattr(self, 'j2_offset_deg', 0.0)
        if j2_offset:
            j2p += j2_offset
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
            fi = self._forearm_info(q_ik)
            if fi is not None:
                h, v, ratio, elev, fa, ta = fi
                if ta is not None:
                    score += abs(ta - 90.0) * 0.1
                if fa is not None:
                    score += abs(fa - 180.0) * 0.05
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
            traj_dur = 0.0
            n_pts_preview = 0
            if traj is not None and traj.joint_trajectory.points:
                n_pts_preview = len(traj.joint_trajectory.points)
                last = traj.joint_trajectory.points[-1].time_from_start
                traj_dur = last.sec + last.nanosec * 1e-9
            preview_wait = max(0.5, traj_dur)   # ★ 强制 1:1
            print(f'  📺 预览：轨迹 {n_pts_preview} 点，'
                  f'最后点 t={traj_dur:.3f}s，将等待 {preview_wait:.3f}s（1:1）')
            self._publish_display_traj(traj)
            t0 = time.time()
            while time.time()-t0 < preview_wait:
                QApplication.processEvents()
                time.sleep(0.02)
            elapsed = time.time() - t0
            print(f'  📺 预览完成（实际等待 {elapsed:.3f}s）')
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
        """发布当前段（RViz 里只显示当前段），同时累积到 _preview_trajs 供保存
           只发一次（多次发布会让 RViz 重置动画）+ 设置 header.stamp
        """
        if traj is None:
            return
        self._preview_trajs.append(traj)

        # ★ 设置轨迹的 header.stamp（有些 RViz 版本需要，否则忽略轨迹）
        try:
            now_msg = self.node.get_clock().now().to_msg()
            traj.joint_trajectory.header.stamp = now_msg
        except Exception:
            pass

        display = DisplayTrajectory()
        display.model_id = ''
        rs = RobotState()
        rs.joint_state.name = list(JOINT_ALL)
        if traj.joint_trajectory.points:
            rs.joint_state.position = list(traj.joint_trajectory.points[0].positions)
        else:
            q = self.get_q_enc_5()
            rs.joint_state.position = (
                list(q) + [0.0]) if q is not None else [0.0]*6
        display.trajectory_start = rs
        display.trajectory.append(traj)

        # ★ 只发一次
        self.display_pub.publish(display)
        QApplication.processEvents()
        time.sleep(0.1)   # 给 RViz 一点时间接收

        # 打印诊断信息
        n_pts = len(traj.joint_trajectory.points)
        if n_pts > 0:
            last = traj.joint_trajectory.points[-1].time_from_start
            dur = last.sec + last.nanosec * 1e-9
            print(f'  📺 发布到 RViz：{n_pts} 点，时长 {dur:.2f}s（累积 {len(self._preview_trajs)} 段）')
        else:
            print(f'  📺 发布到 RViz：空轨迹')

    def _publish_display_trajs(self, traj_list, start_q5):
        """多段发布：RViz 里只显示这一段，同时累积到 _preview_trajs 供保存"""
        if not traj_list:
            return
        self._preview_trajs.extend(traj_list)

        # RViz 里只发当前段（从当前段的起点开始）
        jt_list = []
        for t in traj_list:
            jt_list.append(t)
        if not jt_list:
            return
        first_traj = jt_list[0]

        rs = RobotState()
        rs.joint_state.name = list(JOINT_ALL)
        if first_traj.joint_trajectory.points:
            rs.joint_state.position = list(first_traj.joint_trajectory.points[0].positions)
        else:
            rs.joint_state.position = (list(start_q5) + [0.0]) if start_q5 is not None else [0.0]*6

        display = DisplayTrajectory()
        display.model_id = ''
        display.trajectory_start = rs
        for t in jt_list:
            display.trajectory.append(t)

        for _ in range(3):
            self.display_pub.publish(display)
            QApplication.processEvents()
            time.sleep(0.05)
        print(f'  📺 发布 {len(jt_list)} 段（累积 {len(self._preview_trajs)} 段）')
    # ============ 离线表一步到位 ============
    def send_goal_pose_offline(self, p_target_m, quat, start_q5, desc='move'):
        """位姿目标：离线表逆补偿 + IK + 一次规划执行"""
        p_target_m = np.asarray(p_target_m, dtype=float)

        # ★ 起点偏差检查（只在执行模式）
        if not self.preview_mode:
            q_now = self.get_q_enc_5()
            if q_now is not None:
                dev = max(abs(math.degrees(q_now[i] - start_q5[i])) for i in range(5))
                if dev > 3.0:
                    print(f'  ⚠️ {desc}: start_q5 和实际偏差 {dev:.1f}°，用实际值')
                    start_q5 = list(q_now)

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

        # ★ 预览模式：返回规划轨迹末点
        if self.preview_mode:
            pts = traj.joint_trajectory.points
            q_end = list(pts[-1].positions[:5]) if pts else list(q_ik_final)
            print(f'  ✅ {desc}: [预览] 已发布，返回规划末点')
            return True, q_end

        # ★ 执行模式：加长 settle（1.0s），等 controller 收敛
        self.settle(1.0)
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
        # ★ 起点偏差检查（只在执行模式；预览模式 q_cur 是虚拟状态）
        if not self.preview_mode:
            q_now = self.get_q_enc_5()
            if q_now is not None:
                if start_q5 is None:
                    start_q5 = list(q_now)
                else:
                    dev = max(abs(math.degrees(q_now[i] - start_q5[i])) for i in range(5))
                    if dev > 3.0:
                        print(f'  ⚠️ {desc}: start_q5 和实际偏差 {dev:.1f}°，用实际值')
                        start_q5 = list(q_now)
        elif start_q5 is None:
            # 预览模式下 start_q5=None 也要用当前实际值（这是唯一可用参考）
            start_q5 = self.get_q_enc_5()

        traj = self.plan_traj(target_q5, vel=vel, acc=0.20, start_q5=start_q5)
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

        # ★ 起点偏差检查（只在执行模式；预览模式 q_cur 是虚拟状态）
        if not self.preview_mode:
            q_now = self.get_q_enc_5()
            if q_now is not None:
                dev = max(abs(math.degrees(q_now[i] - start_q5[i])) for i in range(5))
                if dev > 3.0:
                    print(f'  ⚠️ {label}: start_q5 和实际偏差 {dev:.1f}°，用实际值')
                    start_q5 = list(q_now)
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
            rot_axis = np.cross(np.array([0, 0, 1.0]), horiz_rot)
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

    def _tilt_progress_to_time(self, u):
        """工具角度进度 u∈[0,1] → 归一化时间 tnorm∈[0,1]
        5:3:2 分配：0~1/3 → 0~0.5；1/3~2/3 → 0.5~0.8；2/3~1 → 0.8~1
        """
        if u <= 1.0/3.0:
            return (u / (1.0/3.0)) * 0.5
        elif u <= 2.0/3.0:
            return 0.5 + ((u - 1.0/3.0) / (1.0/3.0)) * 0.3
        else:
            return 0.8 + ((u - 2.0/3.0) / (1.0/3.0)) * 0.2

    def _time_to_tilt_progress(self, tnorm):
        """归一化时间 tnorm∈[0,1] → 工具角度进度 u∈[0,1]（上面的反函数）"""
        if tnorm <= 0.5:
            return (tnorm / 0.5) * (1.0/3.0)
        elif tnorm <= 0.8:
            return 1.0/3.0 + ((tnorm - 0.5) / 0.3) * (1.0/3.0)
        else:
            return 2.0/3.0 + ((tnorm - 0.8) / 0.2) * (1.0/3.0)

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

        # 4. ★ 三段 5:3:2 不对称时间轮廓（段间 C² 连续）
        T = float(total_duration)
        n = max(4, int(round(T / sample_dt)) + 1)
        t_new = np.linspace(0.0, T, n)
        u = t_new / T

        u_seg = np.array([0.0, 0.5, 0.8, 1.0])
        s_seg = np.array([0.0, 1.0/3.0, 2.0/3.0, 1.0])
        v_seg = np.array([0.0,
                          (2.0/3.0 + 10.0/9.0) / 2.0,
                          (10.0/9.0 + 5.0/3.0) / 2.0,
                          0.0])
        a_seg = np.zeros(4)

        phi = np.zeros_like(u)
        for k in range(3):
            u0, u1 = u_seg[k], u_seg[k+1]
            s0, s1 = s_seg[k], s_seg[k+1]
            v0, v1 = v_seg[k], v_seg[k+1]
            a0, a1 = a_seg[k], a_seg[k+1]
            h = u1 - u0

            c0 = s0
            c1 = v0 * h
            c2 = a0 * h * h / 2.0
            c3 = (10.0*(s1-s0) - (6.0*v0 + 4.0*v1)*h
                  - (3.0*a0 - a1)*h*h / 2.0)
            c4 = (-15.0*(s1-s0) + (8.0*v0 + 7.0*v1)*h
                  + (3.0*a0 - 2.0*a1)*h*h / 2.0)
            c5 = (6.0*(s1-s0) - 3.0*(v0 + v1)*h
                  - (a0 - a1)*h*h / 2.0)

            mask = (u >= u0) & (u <= u1)
            if not np.any(mask):
                continue
            tau = (u[mask] - u0) / h
            phi[mask] = (c0 + c1*tau + c2*tau**2 + c3*tau**3
                         + c4*tau**4 + c5*tau**5)

        phi[0] = 0.0
        phi[-1] = 1.0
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
        s_norm = s_new / S
        for pct, tag in [(1/3, '30°'), (2/3, '60°')]:
            idx = int(np.searchsorted(s_norm, pct))
            if idx < n:
                print(f'    → {tag} 累计时间 {100*t_new[idx]/T:.1f}%')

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
                # 1. 提取位置（重复时间戳保留末点）
        times, positions = [], []
        n_joints = len(rt.joint_trajectory.joint_names)
        for pt in rt.joint_trajectory.points:
            t = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            pos = list(pt.positions)
            # ★ 统一到 joint_names 长度：不足补 0，超出截断
            if len(pos) < n_joints:
                pos = pos + [0.0] * (n_joints - len(pos))
            elif len(pos) > n_joints:
                pos = pos[:n_joints]
            if times and abs(t - times[-1]) < 1e-9:
                positions[-1] = pos
            else:
                times.append(t)
                positions.append(pos)
        positions = np.asarray(positions, dtype=float)
        return new_rt 
        
    def _follow_cartesian_with_branch_lock(
            self, q_start5, wp_start_pose, wp_end_pose,
            n_steps, j5_direction, j4_tol=0.4,
            pos_tol_mm=1.5, label='cart', j5_limit_deg=None):
        """沿笛卡尔路径逐点 IK，锁 j5 分支、锁末端位置。
        j5_limit_deg: 若设置，j5 不得越过该值（用于段 A 停在 -87°）
        返回 (ok, q_list)
        """
        q_prev = list(q_start5)
        p_target = np.array([wp_start_pose.position.x,
                             wp_start_pose.position.y,
                             wp_start_pose.position.z])
        quat_start = (wp_start_pose.orientation.x, wp_start_pose.orientation.y,
                      wp_start_pose.orientation.z, wp_start_pose.orientation.w)
        quat_end = (wp_end_pose.orientation.x, wp_end_pose.orientation.y,
                    wp_end_pose.orientation.z, wp_end_pose.orientation.w)

        q_list = []
        j5_prev = q_prev[4]
        j4_prev = q_prev[3]

        for i in range(1, n_steps + 1):
            if self._stop_requested:
                return False, None
            t = i / n_steps
            quat_t = slerp_quat(quat_start, quat_end, t)

            q_ik = self.solve_ik_soft_j4(
                p_target, quat_t,
                j4_hint=j4_prev, j4_tol=j4_tol, seed=q_prev)
            if q_ik is None:
                q_ik = self._solve_ik_prefer_small_j23(
                    p_target, quat_t, seed=q_prev,
                    n_random=3, timeout=0.5)
                if q_ik is None:
                    print(f'  ❌ {label} {i}/{n_steps}: IK 失败')
                    return False, None

            p_fk = self.tip_urdf(q_ik)
            if p_fk is None:
                print(f'  ❌ {label} {i}/{n_steps}: FK 失败')
                return False, None
            pos_err_mm = float(np.linalg.norm(np.array(p_fk) - p_target)) * 1000
            if pos_err_mm > pos_tol_mm:
                print(f'  ❌ {label} {i}/{n_steps}: 位置误差 {pos_err_mm:.2f}mm')
                return False, None

            dj5 = q_ik[4] - j5_prev
            if j5_direction < 0 and dj5 > 0.05:
                print(f'  ❌ {label} {i}/{n_steps}: j5 反弹 '
                      f'{math.degrees(j5_prev):.1f}° → {math.degrees(q_ik[4]):.1f}°')
                return False, None
            if j5_direction > 0 and dj5 < -0.05:
                print(f'  ❌ {label} {i}/{n_steps}: j5 反弹 '
                      f'{math.degrees(j5_prev):.1f}° → {math.degrees(q_ik[4]):.1f}°')
                return False, None

            # ★ j5 限位（段 A 停在 -87°，不能越过）
            if j5_limit_deg is not None:
                j5_deg = math.degrees(q_ik[4])
                if (j5_direction < 0 and j5_deg < j5_limit_deg) or \
                   (j5_direction > 0 and j5_deg > j5_limit_deg):
                    print(f'  ⚠️ {label} {i}/{n_steps}: j5={j5_deg:.1f}° 越过限位 '
                          f'{j5_limit_deg:.1f}°，回退一步')
                    q_list.append(q_prev)
                    break

            dj4 = abs(q_ik[3] - j4_prev)
            
            if dj4 > math.radians(10.0):
                print(f'  ⚠️ {label} {i}/{n_steps}: j4 跳变 {math.degrees(dj4):.1f}°')

            q_list.append(q_ik)
            q_prev = q_ik
            j5_prev = q_ik[4]
            j4_prev = q_ik[3]

        if not q_list:
            return False, None
        print(f'  ✅ {label}: {len(q_list)} 步  '
              f'j5 {math.degrees(q_start5[4]):.1f}° → '
              f'{math.degrees(q_list[-1][4]):.1f}°  '
              f'j4 Δ={math.degrees(q_list[-1][3]-q_start5[3]):+.1f}°  '
              f'末端误差 ≤ {pos_tol_mm}mm')
        return True, q_list

    def _build_joint_traj_from_qlist(self, q_list, duration,
                                       sample_dt=0.01):
        """把 5 维关节角列表串成 smootherstep 关节轨迹"""
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        from moveit_msgs.msg import RobotTrajectory
        if not q_list or len(q_list) < 2:
            return None
        q_list = [list(q) + [0.0] if len(q) < 6 else list(q) for q in q_list]
        n = max(10, int(duration / sample_dt) + 1)
        t = np.linspace(0.0, duration, n)
        u = t / duration
        phi = u*u*u*(u*(u*6.0 - 15.0) + 10.0)

        jt = JointTrajectory()
        jt.header.frame_id = BASE_FRAME
        jt.joint_names = list(JOINT_ALL)
        for i in range(n):
            s = phi[i] * (len(q_list) - 1)
            k0 = int(math.floor(s))
            k1 = min(k0 + 1, len(q_list) - 1)
            frac = s - k0
            q = [q_list[k0][j] * (1 - frac) + q_list[k1][j] * frac
                 for j in range(len(q_list[0]))]
            jp = JointTrajectoryPoint()
            jp.positions = q
            sec = int(t[i])
            nsec = int(round((t[i] - sec) * 1e9))
            if nsec >= 1_000_000_000:
                sec += 1
                nsec -= 1_000_000_000
            jp.time_from_start = Duration(sec=sec, nanosec=nsec)
            jt.points.append(jp)
        rt = RobotTrajectory()
        rt.joint_trajectory = jt
        return rt

    def _make_tip_pose(self, pos, quat):
        """构造一个 Pose 消息"""
        wp = Pose()
        wp.position.x = float(pos[0])
        wp.position.y = float(pos[1])
        wp.position.z = float(pos[2])
        wp.orientation.x = float(quat[0])
        wp.orientation.y = float(quat[1])
        wp.orientation.z = float(quat[2])
        wp.orientation.w = float(quat[3])
        return wp        
    def _cross_singularity_joint_traj(self, q_start, q_end,
                                       duration, label='跨奇异',
                                       sample_dt=0.01):
        """段 B：关节空间线性插值 + smootherstep 速度轮廓，生成 RobotTrajectory（不执行）"""
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        from moveit_msgs.msg import RobotTrajectory

        # ★ 补齐到 6 维（j6=0.0），与 CartesianPath 返回的维度一致
        qs = list(q_start) + [0.0] if len(q_start) < 6 else list(q_start)
        qe = list(q_end) + [0.0] if len(q_end) < 6 else list(q_end)
        n_joints = len(qs)

        n = max(10, int(duration / sample_dt) + 1)
        t = np.linspace(0, duration, n)
        u = t / duration
        phi = u*u*u*(u*(u*6.0 - 15.0) + 10.0)

        jt = JointTrajectory()
        jt.header.frame_id = BASE_FRAME
        jt.joint_names = list(JOINT_ALL)
        for i in range(n):
            q = [qs[k] + (qe[k] - qs[k]) * phi[i] for k in range(n_joints)]
            jp = JointTrajectoryPoint()
            jp.positions = q
            sec = int(t[i])
            nsec = int(round((t[i] - sec) * 1e9))
            if nsec >= 1_000_000_000:
                sec += 1
                nsec -= 1_000_000_000
            jp.time_from_start = Duration(sec=sec, nanosec=nsec)
            jt.points.append(jp)
        rt = RobotTrajectory()
        rt.joint_trajectory = jt
        return rt
    def _merge_three_trajs(self, rt_list):
        """合并 N 段，时间严格连续（不加段间间隔）"""
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        from moveit_msgs.msg import RobotTrajectory

        if not rt_list:
            return None
        merged = JointTrajectory()
        merged.header = rt_list[0].joint_trajectory.header
        merged.joint_names = list(rt_list[0].joint_trajectory.joint_names)

        offset_ns = 0
        for rt in rt_list:
            jt = rt.joint_trajectory
            for pt in jt.points:
                tfs = pt.time_from_start
                new_ns = offset_ns + tfs.sec * 1_000_000_000 + tfs.nanosec
                jp = JointTrajectoryPoint()
                jp.positions = list(pt.positions)
                jp.velocities = list(pt.velocities) if pt.velocities else []
                jp.accelerations = list(pt.accelerations) if pt.accelerations else []
                sec = int(new_ns // 1_000_000_000)
                nsec = int(new_ns % 1_000_000_000)
                jp.time_from_start = Duration(sec=sec, nanosec=nsec)
                merged.points.append(jp)
            if jt.points:
                last = jt.points[-1].time_from_start
                offset_ns += last.sec * 1_000_000_000 + last.nanosec
        new_rt = RobotTrajectory()
        new_rt.joint_trajectory = merged
        return new_rt 
    def solve_ik_6dof(self, pos, quat, seed=None, j6_hint=None, j6_tol=0.3):
        """6 自由度 IK：j6 自由，可给 j6 软约束避免 j6 狂转走错分支。"""
        req = GetPositionIK.Request()
        req.ik_request.group_name = GROUP_NAME
        req.ik_request.ik_link_name = EE_LINK
        req.ik_request.robot_state.joint_state.name = JOINT_ALL
        if seed is not None:
            seed6 = list(seed) + [0.0] if len(seed) < 6 else list(seed)
            req.ik_request.robot_state.joint_state.position = seed6
        else:
            req.ik_request.robot_state.joint_state.position = [0.0] * len(JOINT_ALL)
        if j6_hint is not None:
            jc6 = JointConstraint()
            jc6.joint_name = JOINT_ALL[-1]
                        
            if not hasattr(self, '_j6_constraint_printed'):
                print(f'  🔍 [诊断] JOINT_ALL={JOINT_ALL}  j6_constraint={jc6.joint_name}')
                self._j6_constraint_printed = True
            jc6.position = float(j6_hint)
            jc6.tolerance_above = float(j6_tol)
            jc6.tolerance_below = float(j6_tol)
            jc6.weight = 1.0
            req.ik_request.constraints.joint_constraints.append(jc6)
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
        if r is None or r.error_code.val != 1:
            return None
        if len(r.solution.joint_state.position) < len(JOINT_ALL):
            return None
        names = list(r.solution.joint_state.name)
        pos6 = list(r.solution.joint_state.position)
        out = []
        for n in JOINT_ALL:
            if n not in names:
                return None
            out.append(pos6[names.index(n)])
        return out
    def solve_ik_j6_fixed(self, pos, quat, j6_value, seed=None):
        """j6 固定为 j6_value，只解 j1~j5，返回 6 维（j6=j6_value）。
        用 IK 请求的 seed 强制 j6，不依赖 JointConstraint（KDL 会忽略）。
        """
        req = GetPositionIK.Request()
        req.ik_request.group_name = GROUP_NAME
        req.ik_request.ik_link_name = EE_LINK
        req.ik_request.robot_state.joint_state.name = JOINT_ALL
        seed6 = list(seed) + [0.0] if (seed is not None and len(seed) < 6) else \
                (list(seed) if seed is not None else [0.0] * len(JOINT_ALL))
        seed6[-1] = float(j6_value)
        req.ik_request.robot_state.joint_state.position = seed6
        # 冗余：仍加 JointConstraint（TRAC-IK 会遵守，KDL 忽略也无害）
        jc6 = JointConstraint()
        jc6.joint_name = JOINT_ALL[-1]
        jc6.position = float(j6_value)
        jc6.tolerance_above = 1e-3
        jc6.tolerance_below = 1e-3
        jc6.weight = 1.0
        req.ik_request.constraints.joint_constraints.append(jc6)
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
        if r is None or r.error_code.val != 1:
            return None
        if len(r.solution.joint_state.position) < len(JOINT_ALL):
            return None
        names = list(r.solution.joint_state.name)
        pos6 = list(r.solution.joint_state.position)
        out = []
        for n in JOINT_ALL:
            if n not in names:
                return None
            out.append(pos6[names.index(n)])
        # ★ 强制把 j6 覆盖为 j6_value（KDL 如果无视约束，我们手动钉死）
        out[-1] = float(j6_value)
        return out    
    def tip_urdf_6(self, q_6):
        """6 维输入（JOINT_ALL 顺序）的 tip 位置"""
        req = GetPositionFK.Request()
        req.header.frame_id = BASE_FRAME
        req.fk_link_names = [EE_LINK]
        req.robot_state.joint_state.name = JOINT_ALL
        req.robot_state.joint_state.position = list(q_6)
        fut = self.fk_client.call_async(req)
        if not self._wait(fut, 3.0):
            return None
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        pose = r.pose_stamped[0].pose
        return np.array([pose.position.x, pose.position.y, pose.position.z]) 
    def _fk_tip_pose_6(self, q_6):
        """6 维输入，返回 EE_LINK 的 Pose（和 solve_ik_6dof 一致）"""
        req = GetPositionFK.Request()
        req.header.frame_id = BASE_FRAME
        req.fk_link_names = [EE_LINK]
        req.robot_state.joint_state.name = JOINT_ALL
        req.robot_state.joint_state.position = list(q_6)
        fut = self.fk_client.call_async(req)
        if not self._wait(fut, 3.0):
            return None
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        return r.pose_stamped[0].pose                
    def _R_to_quat(self, R):
        """3x3 旋转矩阵 → 四元数 (x,y,z,w)"""
        try:
            from scipy.spatial.transform import Rotation as Rot
            q = Rot.from_matrix(R).as_quat()  # (x,y,z,w)
            return (float(q[0]), float(q[1]), float(q[2]), float(q[3]))
        except Exception:
            trace = R[0,0] + R[1,1] + R[2,2]
            if trace > 0:
                s = math.sqrt(trace + 1.0) * 2
                w = 0.25 * s
                x = (R[2,1] - R[1,2]) / s
                y = (R[0,2] - R[2,0]) / s
                z = (R[1,0] - R[0,1]) / s
            elif R[0,0] > R[1,1] and R[0,0] > R[2,2]:
                s = math.sqrt(1.0 + R[0,0] - R[1,1] - R[2,2]) * 2
                w = (R[2,1] - R[1,2]) / s
                x = 0.25 * s
                y = (R[0,1] + R[1,0]) / s
                z = (R[0,2] + R[2,0]) / s
            elif R[1,1] > R[2,2]:
                s = math.sqrt(1.0 + R[1,1] - R[0,0] - R[2,2]) * 2
                w = (R[0,2] - R[2,0]) / s
                x = (R[0,1] + R[1,0]) / s
                y = 0.25 * s
                z = (R[1,2] + R[2,1]) / s
            else:
                s = math.sqrt(1.0 + R[2,2] - R[0,0] - R[1,1]) * 2
                w = (R[1,0] - R[0,1]) / s
                x = (R[0,2] + R[2,0]) / s
                y = (R[1,2] + R[2,1]) / s
                z = 0.25 * s
            return (x, y, z, w)

    def _solve_ik_with_locks(self, pos, quat, lock_dict, seed,
                              tol_rad=0.005, timeout=3.0):
        """带关节锁定的 IK：锁定关节 tolerance=tol_rad，其他关节自由解
        lock_dict: {'j1': val, 'j4': val, ...}
        返回 5 关节列表或 None
        """
        req = GetPositionIK.Request()
        req.ik_request.group_name = GROUP_NAME
        req.ik_request.ik_link_name = EE_LINK
        req.ik_request.robot_state.joint_state.name = JOINT_ALL
        req.ik_request.robot_state.joint_state.position = list(seed) + [0.0]

        for name, val in lock_dict.items():
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(val)
            jc.tolerance_above = float(tol_rad)
            jc.tolerance_below = float(tol_rad)
            jc.weight = 1.0
            req.ik_request.constraints.joint_constraints.append(jc)

        req.ik_request.pose_stamped.header.frame_id = BASE_FRAME
        req.ik_request.pose_stamped.pose.position.x = float(pos[0])
        req.ik_request.pose_stamped.pose.position.y = float(pos[1])
        req.ik_request.pose_stamped.pose.position.z = float(pos[2])
        req.ik_request.pose_stamped.pose.orientation.x = float(quat[0])
        req.ik_request.pose_stamped.pose.orientation.y = float(quat[1])
        req.ik_request.pose_stamped.pose.orientation.z = float(quat[2])
        req.ik_request.pose_stamped.pose.orientation.w = float(quat[3])
        sec = int(timeout)
        req.ik_request.timeout.sec = sec
        req.ik_request.timeout.nanosec = int((timeout - sec) * 1e9)
        req.ik_request.avoid_collisions = False

        fut = self.ik_client.call_async(req)
        if not self._wait(fut, timeout + 2.0):
            return None
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        names = list(r.solution.joint_state.name)
        pos6 = list(r.solution.joint_state.position)
        out = []
        for n in JOINT_NAMES:
            if n not in names:
                return None
            out.append(pos6[names.index(n)])
        # 复核锁定关节的偏差
        for i, name in enumerate(JOINT_NAMES):
            if name in lock_dict:
                if abs(out[i] - lock_dict[name]) > tol_rad * 2:
                    return None
        return out
    def planar_fk(self, j2_deg, j3_deg, j5_deg, j1_deg=0.0, use_offline=False):
        """平面 4 段 FK
           use_offline=True: 先用离线表把编码器 j2 转物理 j2（含柔性补偿）
           use_offline=False: 纯 URDF（编码器 j2 直接当物理 j2）
        """
        if use_offline and _OFFLINE_COEF is not None:
            # ★ 编码器 j2 → 物理 j2（含柔性补偿）
            j2_phys_deg = offline_j2_phys(j1_deg, j2_deg, j3_deg)
        else:
            j2_phys_deg = j2_deg
        j2 = math.radians(j2_phys_deg)
        j3 = math.radians(j3_deg)
        j5 = math.radians(j5_deg)
        a_u = math.pi / 2 - j2
        a_f = math.radians(11.06) - j2 - j3
        a_t = math.radians(-89.30) - j2 - j3 - j5
        x = (0.35
             + 0.85 * math.cos(a_u)
             + 0.8233 * math.cos(a_f)
             + 0.9557 * math.cos(a_t))
        z = (0.85 * math.sin(a_u)
             + 0.8233 * math.sin(a_f)
             + 0.9557 * math.sin(a_t))
        return x, z
    def _precompute_reach_profile(self, j5_target_for_reach=-210.0):
        """预计算主躺平可达区域的 z-r 分层曲线（每层算 r_min, r_max）"""
        import time as _time
        _t0 = _time.time()
        print(f'  🔍 预计算可达区域分层曲线 ...')

        def is_reachable(r, z):
            # ★ 判断 j5=-210°（或实际目标）可达——不是 -90°
            j2_t, j3_t, err = self.bridge.planar_ik_j5_fixed(
                r, z, j5_target_for_reach,   # -210.0
                use_offline=True)
            return (j2_t is not None and err < 3.0   # 阈值 5.0 → 3.0
                    and 0 <= j2_t <= 90 and -89 <= j3_t <= 89)

        z_levels = [-0.75 + k * 0.075 for k in range(0, 11)]
        profile = []
        for i_z, z in enumerate(z_levels):
            r_scan = [0.5 + k * 0.1 for k in range(0, 18)]
            reachable = [r for r in r_scan if is_reachable(r, z)]
            if not reachable:
                profile.append((z, None, None))
                print(f'    z={z:.3f}m: 不可达  耗时 {_time.time()-_t0:.1f}s')
                continue
            r_min_coarse = min(reachable)
            r_lo = max(0.4, r_min_coarse - 0.1)
            r_hi = r_min_coarse
            for _ in range(3):
                r_mid = (r_lo + r_hi) / 2
                if is_reachable(r_mid, z):
                    r_hi = r_mid
                else:
                    r_lo = r_mid
            r_min = r_hi

            r_max_coarse = max(reachable)
            r_lo = r_max_coarse
            r_hi = min(2.3, r_max_coarse + 0.1)
            for _ in range(3):
                r_mid = (r_lo + r_hi) / 2
                if is_reachable(r_mid, z):
                    r_lo = r_mid
                else:
                    r_hi = r_mid
            r_max = r_lo

            profile.append((z, r_min, r_max))
            print(f'    z={z:.3f}m: r∈[{r_min:.2f}, {r_max:.2f}]  '
                  f'耗时 {_time.time()-_t0:.1f}s')

        print(f'  ✅ 分层曲线完成  {len(profile)} 层  总耗时 {_time.time()-_t0:.1f}s')
        return profile
    def planar_ik_j5_fixed(self, x_t, z_t, j5_target_deg,
                            j2_min=0.0, j2_max=90.0,
                            j3_min=-89.0, j3_max=89.0,
                            j1_deg=0.0, use_offline=False,
                            seed_j2=None, seed_j3=None,
                            seed_range=5.0):
        """两阶段搜索：粗搜 + 精搜
           seed_j2, seed_j3: 如果提供，先在该 seed ±seed_range 内搜
        """
        # ★ 命中统计
        if not hasattr(self, '_ik_stats'):
            self._ik_stats = {'fast': 0, 'full': 0}

        best_j2 = None
        best_j3 = None
        best_err2 = 1e9

        # ===== 快速路径：seed 附近搜索 =====
        if seed_j2 is not None and seed_j3 is not None:
            j2_lo = max(j2_min, seed_j2 - seed_range)
            j2_hi = min(j2_max, seed_j2 + seed_range)
            j3_lo = max(j3_min, seed_j3 - seed_range)
            j3_hi = min(j3_max, seed_j3 + seed_range)

            # 粗搜：步长 1°（±5° = 121 次，速度快）
            j2 = j2_lo
            while j2 <= j2_hi + 1e-9:
                j3 = j3_lo
                while j3 <= j3_hi + 1e-9:
                    x, z = self.planar_fk(j2, j3, j5_target_deg,
                                          j1_deg=j1_deg, use_offline=use_offline)
                    err2 = (x - x_t)**2 + (z - z_t)**2
                    if err2 < best_err2:
                        best_err2 = err2
                        best_j2 = j2
                        best_j3 = j3
                    j3 += 1.0
                j2 += 1.0

            # ★ 不管粗搜误差多大，都精搜 ±1° 内 0.05°
            if best_j2 is not None:
                j2_lo2 = max(j2_min, best_j2 - 1.0)
                j2_hi2 = min(j2_max, best_j2 + 1.0)
                j3_lo2 = max(j3_min, best_j3 - 1.0)
                j3_hi2 = min(j3_max, best_j3 + 1.0)
                j2 = j2_lo2
                while j2 <= j2_hi2 + 1e-9:
                    j3 = j3_lo2
                    while j3 <= j3_hi2 + 1e-9:
                        x, z = self.planar_fk(j2, j3, j5_target_deg,
                                              j1_deg=j1_deg, use_offline=use_offline)
                        err2 = (x - x_t)**2 + (z - z_t)**2
                        if err2 < best_err2:
                            best_err2 = err2
                            best_j2 = j2
                            best_j3 = j3
                        j3 += 0.05
                    j2 += 0.05

                # ★ 精搜后误差 < 1mm 才命中（走全范围前先看精搜结果）
                if best_err2 < 1e-6:
                    self._ik_stats['fast'] += 1
                    return (best_j2, best_j3, math.sqrt(best_err2)*1000)

        # ===== 全范围保底搜索 =====
        best_j2 = None
        best_j3 = None
        best_err2 = 1e9

        # 阶段 1：粗搜 1°
        j2 = j2_min
        while j2 <= j2_max + 1e-9:
            j3 = j3_min
            while j3 <= j3_max + 1e-9:
                x, z = self.planar_fk(j2, j3, j5_target_deg,
                                       j1_deg=j1_deg, use_offline=use_offline)
                err2 = (x - x_t)**2 + (z - z_t)**2
                if err2 < best_err2:
                    best_err2 = err2
                    best_j2 = j2
                    best_j3 = j3
                j3 += 1.0
            j2 += 1.0

        if best_j2 is None:
            self._ik_stats['full'] += 1
            return (None, None, 1e9)

        # 阶段 2：精搜 ±1° 内 0.05°
        j2_lo = max(j2_min, best_j2 - 1.0)
        j2_hi = min(j2_max, best_j2 + 1.0)
        j3_lo = max(j3_min, best_j3 - 1.0)
        j3_hi = min(j3_max, best_j3 + 1.0)
        j2 = j2_lo
        while j2 <= j2_hi + 1e-9:
            j3 = j3_lo
            while j3 <= j3_hi + 1e-9:
                x, z = self.planar_fk(j2, j3, j5_target_deg,
                                       j1_deg=j1_deg, use_offline=use_offline)
                err2 = (x - x_t)**2 + (z - z_t)**2
                if err2 < best_err2:
                    best_err2 = err2
                    best_j2 = j2
                    best_j3 = j3
                j3 += 0.05
            j2 += 0.05

        self._ik_stats['full'] += 1
        return (best_j2, best_j3, math.sqrt(best_err2)*1000)
    def lay_down_tip_fixed(self, start_q5, j5_target_deg=-210.0,
                            j4_target=0.0, label='躺平', vel=OFFLINE_STEP_VEL):
        """主躺平：tip 严格固定（物理位置），J1 锁死，J4→0，J5 向 j5_target_deg 推进
           - 规划时用离线表（use_offline=True），考虑柔性补偿
           - 目标位置用 tip_offline（物理位置），不用 tip_urdf（URDF 位置）
           - j5 位置用 smootherstep，时间均匀分布
        """
        if start_q5 is None:
            return False, None

        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        from moveit_msgs.msg import RobotTrajectory

        # ===== 起点信息（★ 用 tip_offline 得物理位置）=====
        p_tip_urdf = self.tip_urdf(list(start_q5))
        p_tip_off = self.tip_offline(list(start_q5))
        if p_tip_off is None or p_tip_urdf is None:
            print(f'  ❌ {label}: FK 失败')
            return False, None
        p_tip = np.array(p_tip_off)   # ★ 诊断参照 = 物理位置
        r_B = math.sqrt(p_tip[0]**2 + p_tip[1]**2)
        z_B = p_tip[2]
        j1_actual_deg = math.degrees(start_q5[0])
        j4s = math.degrees(start_q5[3])
        j5s = math.degrees(start_q5[4])

        print(f'  🎯 {label}: tip 物理位置  r={r_B*1000:.1f}mm  z={z_B*1000:.1f}mm')
        print(f'  🎯 {label}: tip URDF位置 r={math.sqrt(p_tip_urdf[0]**2+p_tip_urdf[1]**2)*1000:.1f}mm  '
              f'z={p_tip_urdf[2]*1000:.1f}mm  '
              f'(柔性差 {np.linalg.norm(p_tip_off - p_tip_urdf)*1000:.1f}mm)')
        print(f'  🔒 {label}: J1 锁死 = {j1_actual_deg:+.2f}°  J4 → {math.degrees(j4_target):+.2f}°')
        print(f'  🎯 {label}: J5 {j5s:+.1f}° → {j5_target_deg:+.1f}°')

        # ===== 步 1：仅 J4 → 目标 =====
        d_j4 = math.degrees(j4_target - start_q5[3])
        if abs(d_j4) > 0.05:
            print(f'  🔧 {label}-步1: 仅 J4 {j4s:+.2f}° → {math.degrees(j4_target):+.2f}°  (Δ={d_j4:+.2f}°)')

            if self.preview_mode:
                q_start6 = list(start_q5) + ([0.0] if len(start_q5) < 6 else [])
                q_start6 = (q_start6 + [0.0] * 6)[:6]
            else:
                q_now_step1 = self.get_q_enc_5()
                if q_now_step1 is not None:
                    q_start6 = list(q_now_step1[:5]) + [0.0]
                    q_start6 = (q_start6 + [0.0] * 6)[:6]
                    dev1 = max(abs(math.degrees(q_now_step1[i] - start_q5[i])) for i in range(5))
                    if dev1 > 1.0:
                        print(f'  ⚠️ {label}-步1: 起点偏差 {dev1:.2f}°，用实际值')
                else:
                    q_start6 = list(start_q5) + ([0.0] if len(start_q5) < 6 else [])
                    q_start6 = (q_start6 + [0.0] * 6)[:6]
            q_end6 = list(q_start6)
            q_end6[3] = j4_target

            jt1 = JointTrajectory()
            jt1.header.frame_id = BASE_FRAME
            jt1.joint_names = list(JOINT_ALL)
            n1 = 20
            T1 = 1.5
            for i in range(n1 + 1):
                alpha = i / n1
                phi = alpha * alpha * alpha * (alpha * (alpha * 6.0 - 15.0) + 10.0)
                q_i = [q_start6[j] * (1 - phi) + q_end6[j] * phi for j in range(6)]
                t_sec = T1 * phi
                sec = int(t_sec)
                nsec = int(round((t_sec - sec) * 1e9))
                if nsec >= 1_000_000_000:
                    sec += 1
                    nsec -= 1_000_000_000
                jp = JointTrajectoryPoint()
                jp.positions = list(q_i)
                jp.time_from_start = Duration(sec=sec, nanosec=nsec)
                jt1.points.append(jp)
            if jt1.points:
                sec = int(T1)
                nsec = int(round((T1 - sec) * 1e9))
                if nsec >= 1_000_000_000:
                    sec += 1
                    nsec -= 1_000_000_000
                jt1.points[-1].time_from_start = Duration(sec=sec, nanosec=nsec)

            rt1 = RobotTrajectory()
            rt1.joint_trajectory = jt1
            ok1, msg1 = self.execute_traj_blocking(rt1, timeout=T1 + 10.0)
            if not ok1:
                print(f'  ❌ {label}: 步 1 执行失败 {msg1}')
                return False, None
            self.settle(0.5)
            if self.preview_mode:
                start2 = list(q_end6[:5])
            else:
                q_actual = self.get_q_enc_5()
                start2 = list(q_actual) if q_actual is not None else list(q_end6[:5])
                if q_actual is not None:
                    print(f'  📌 步1后实际 j4 = {math.degrees(q_actual[3]):+.3f}°  '
                          f'(目标 {math.degrees(j4_target):+.3f}°)')
        else:
            print(f'  ✅ {label}-步1: J4 已在目标 ±0.05° 内，跳过')
            start2 = list(start_q5)

        # ===== 步 2 起点信息（★ 用 tip_offline 得物理位置作规划目标）=====
        p_tip_step2 = self.tip_offline(list(start2[:5]))
        if p_tip_step2 is None:
            print(f'  ❌ {label}: 步 2 起点 tip FK 失败')
            return False, None
        r_B2 = math.sqrt(p_tip_step2[0]**2 + p_tip_step2[1]**2)
        z_B2 = p_tip_step2[2]
        print(f'  📌 {label}-步2: tip 物理目标 r={r_B2*1000:.1f}mm z={z_B2*1000:.1f}mm')

        j5s2 = math.degrees(start2[4])
        j1_for_ik = math.degrees(start2[0])

        # ===== 扫描：j5 最远可达点（use_offline=True）=====
        print(f'  🔍 {label}: 扫描 j5 可达极限（{j5s2:+.2f}° → {j5_target_deg:+.2f}°）')

        # ★ seed 跟踪（从上一次解出发，±5° 范围搜，20 倍加速）
        _seed_holder = {
            'j2': math.degrees(start2[1]),
            'j3': math.degrees(start2[2]),
        }

        def _check_reachable(j5_deg):
            j2_t, j3_t, err_t = self.planar_ik_j5_fixed(
                r_B2, z_B2, j5_deg,
                j1_deg=j1_for_ik, use_offline=True,
                seed_j2=_seed_holder['j2'],
                seed_j3=_seed_holder['j3'],
                seed_range=8.0)
            if j2_t is None:
                return (None, None, err_t, False)
            ok = (err_t < 3.0
                  and 0.0 <= j2_t <= 90.0
                  and -89.0 <= j3_t <= 89.0)
            if ok:
                _seed_holder['j2'] = j2_t
                _seed_holder['j3'] = j3_t
            return (j2_t, j3_t, err_t, ok)

        # ★ 二分法扫描（10 次 IK 代替 130 次）
        import time as _perf_t
        _scan_t0 = _perf_t.perf_counter()

        # 先测目标是否可达
        j2_t, j3_t, err_t, ok_target = _check_reachable(j5_target_deg)
        if ok_target:
            j5_last_reachable = j5_target_deg
            print(f'    ✅ 目标 j5={j5_target_deg:.1f}° 直接可达')
        else:
            # 目标不可达，二分找边界
            j2_s = f'{j2_t:.1f}' if j2_t is not None else 'None'
            j3_s = f'{j3_t:.1f}' if j3_t is not None else 'None'
            print(f'    ⚠️ 目标 j5={j5_target_deg:.1f}° 不可达（err={err_t:.1f}mm '
                  f'j2={j2_s}° j3={j3_s}°），二分搜索边界')

            j5_lo = j5s2          # 起点可达
            j5_hi = j5_target_deg # 目标不可达
            for _iter in range(9):   # 9 次二分，精度 ≈ 184° / 512 ≈ 0.36°
                j5_mid = (j5_lo + j5_hi) / 2.0
                j2_t, j3_t, err_t, ok_mid = _check_reachable(j5_mid)
                if ok_mid:
                    j5_lo = j5_mid
                else:
                    j5_hi = j5_mid
            j5_last_reachable = j5_lo
            print(f'    ✅ 二分结果：可达 {j5_lo:.2f}° / 不可达 {j5_hi:.2f}°')

        _scan_t1 = _perf_t.perf_counter()
        print(f'  ⏱️ 扫描耗时 {(_scan_t1-_scan_t0):.1f}s')

        j5_target_actual = j5_last_reachable
        print(f'  🎯 {label}: j5 最远可达 {j5_target_actual:+.2f}° '
              f'（目标 {j5_target_deg:+.1f}°，差 {j5_target_actual - j5_target_deg:+.1f}°）')
        if abs(j5_target_actual - j5_target_deg) > 2.0:
            print(f'  ⚠️ {label}: 受 j2/j3 限位影响，j5 最多只能到 {j5_target_actual:.2f}°')

        if abs(j5_target_actual - j5s2) < 1.0:
            print(f'  ❌ {label}: j5 几乎无法推进（{j5s2:.1f}° → {j5_target_actual:.1f}°）')
            return False, None

        j5_success_threshold_deg = -90.0
        if j5_target_actual > j5_success_threshold_deg:
            print(f'  🛑 {label}: j5 最远 {j5_target_actual:.1f}° > 成功阈值 '
                  f'{j5_success_threshold_deg:.1f}°，不执行主躺平轨迹')
            print(f'  🛑 {label}: 直接返回（跳过 40 点轨迹计算）')
            q_not_moved = list(start_q5) + ([0.0] if len(start_q5) < 6 else [])
            q_not_moved = q_not_moved[:5]
            return False, list(q_not_moved)

        # ===== 步 2：生成轨迹（j5 位置 smootherstep + use_offline=True）=====
        n_steps = 140
        traj_qs = []
        import time as _perf_t
        _gen_t0 = _perf_t.perf_counter()
        # ★ seed 跟踪（从上一次解出发）
        _seed_j2_b = math.degrees(start2[1])
        _seed_j3_b = math.degrees(start2[2])

        for k in range(1, n_steps + 1):
            if self._stop_requested:
                return False, None
            p = k / n_steps
            phi = p * p * p * (p * (p * 6.0 - 15.0) + 10.0)
            j5_k = j5s2 + (j5_target_actual - j5s2) * phi

            j2_k, j3_k, err = self.planar_ik_j5_fixed(
                r_B2, z_B2, j5_k,
                j1_deg=j1_for_ik, use_offline=True,
                seed_j2=_seed_j2_b, seed_j3=_seed_j3_b,
                seed_range=8.0)
            if j2_k is not None and err < 5.0:
                _seed_j2_b = j2_k
                _seed_j3_b = j3_k
            if j2_k is None or err > 5.0:
                print(f'  ❌ {label}: 第 {k}/{n_steps} 点 j5={j5_k:.2f}° '
                      f'无解（误差 {err if err else -1:.1f}mm），提前停止')
                break

            q6 = [
                start2[0],
                math.radians(j2_k),
                math.radians(j3_k),
                j4_target,
                math.radians(j5_k),
                0.0,
            ]
            traj_qs.append(q6)
            if k == 1 or k == n_steps or k % 10 == 0:
                _elapsed = _perf_t.perf_counter() - _gen_t0
                _ms_per_pt = _elapsed / k * 1000
                print(f'    [点 {k:2d}/{n_steps}] j5={j5_k:+7.2f}° → '
                      f'j2={j2_k:+6.2f}° j3={j3_k:+6.2f}°  误差={err:.2f}mm  '
                      f'[累计 {_elapsed:.1f}s, {_ms_per_pt:.0f}ms/点]')

        if len(traj_qs) < 3:
            print(f'  ❌ {label}: 有效点太少（{len(traj_qs)}）')
            return False, None
        _gen_t1 = _perf_t.perf_counter()
        print(f'  ⏱️ 生成阶段总耗时 {(_gen_t1-_gen_t0):.1f}s')
        if hasattr(self, '_ik_stats'):
            _s = self._ik_stats
            _total = _s.get('fast', 0) + _s.get('full', 0)
            if _total > 0:
                print(f'  ⏱️ IK 命中：快速 {_s.get("fast",0)}/{_total} '
                      f'({_s.get("fast",0)*100/_total:.0f}%)  '
                      f'全范围 {_s.get("full",0)}/{_total}')
        # ★ 诊断：离线表视角 vs 物理目标位置
        print(f'  🔍 {label}: 离线表视角 tip 偏移（每 20 点，目标=物理起点）')
        for kk in range(0, len(traj_qs), 20):
            q6 = traj_qs[kk]
            p_off_kk = self.tip_offline(list(q6[:5]))
            p_urdf_kk = self.tip_urdf(list(q6[:5]))
            if p_off_kk is not None and p_urdf_kk is not None:
                dz_off = (p_off_kk[2] - p_tip_step2[2]) * 1000
                dz_urdf = (p_urdf_kk[2] - p_tip_step2[2]) * 1000
                print(f'    点{kk:3d}: j2_enc={math.degrees(q6[1]):+6.2f}°  '
                      f'离线表Δz={dz_off:+7.2f}mm  URDFΔz={dz_urdf:+7.2f}mm')

        # ===== 构造轨迹：时间均匀 =====
        jt = JointTrajectory()
        jt.header.frame_id = BASE_FRAME
        jt.joint_names = list(JOINT_ALL)
        total_duration = 30.0
        n_pts = len(traj_qs)

        j5_range = j5_target_actual - j5s2
        if abs(j5_range) < 1e-6:
            j5_range = 1.0

        # ★ t=0 帧
        if self.preview_mode:
            start_q6 = list(start2[:5]) + [0.0]
            if len(start_q6) < 6:
                start_q6 += [0.0] * (6 - len(start_q6))
            start_q6 = start_q6[:6]
        else:
            q_now_step2 = self.get_q_enc_5()
            if q_now_step2 is not None:
                start_q6 = list(q_now_step2[:5]) + [0.0]
                if len(start_q6) < 6:
                    start_q6 += [0.0] * (6 - len(start_q6))
                start_q6 = start_q6[:6]
                dev_step2 = max(abs(math.degrees(q_now_step2[i] - start2[i])) for i in range(5))
                if dev_step2 > 1.0:
                    print(f'  ⚠️ {label}: 步2起点偏差 {dev_step2:.2f}°（规划值 vs 实际值），用实际值作 t=0')
            else:
                start_q6 = list(start2[:5]) + [0.0]
                if len(start_q6) < 6:
                    start_q6 += [0.0] * (6 - len(start_q6))
                start_q6 = start_q6[:6]

        jp_start = JointTrajectoryPoint()
        jp_start.positions = list(start_q6)
        jp_start.time_from_start = Duration(sec=0, nanosec=0)
        jt.points.append(jp_start)

        # 过渡帧（偏差 > 0.5° 时加）
        T_SETTLE = 0.3
        if not self.preview_mode:
            q_plan_start = list(start2[:5]) + [0.0]
            if len(q_plan_start) < 6:
                q_plan_start += [0.0] * (6 - len(q_plan_start))
            q_plan_start = q_plan_start[:6]
            dev_start = max(abs(q_plan_start[i] - start_q6[i]) for i in range(6))
            if math.degrees(dev_start) > 0.5:
                jp_settle = JointTrajectoryPoint()
                jp_settle.positions = list(q_plan_start)
                sec_s = int(T_SETTLE)
                nsec_s = int(round((T_SETTLE - sec_s) * 1e9))
                jp_settle.time_from_start = Duration(sec=sec_s, nanosec=nsec_s)
                jt.points.append(jp_settle)
                t_offset = T_SETTLE
            else:
                t_offset = 0.0
        else:
            t_offset = 0.0

        # 时间戳验证
        print(f'  🔍 {label}: 轨迹时间戳（前 3 点）')
        for i in range(min(3, len(jt.points))):
            pt = jt.points[i]
            t = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            j5d = math.degrees(pt.positions[4])
            j2d = math.degrees(pt.positions[1])
            print(f'     点{i}: t={t:.3f}s  j2={j2d:+.2f}°  j5={j5d:+.2f}°')

        # 正常点：时间均匀
        for i, q6 in enumerate(traj_qs):
            if t_offset > 0.0 and i == 0:
                continue
            if t_offset > 0.0:
                frac = i / max(1, n_pts - 1)
            else:
                frac = (i + 1) / n_pts
            t_sec = t_offset + total_duration * frac
            sec = int(t_sec)
            nsec = int(round((t_sec - sec) * 1e9))
            if nsec >= 1_000_000_000:
                sec += 1
                nsec -= 1_000_000_000
            jp = JointTrajectoryPoint()
            jp.positions = list(q6)
            jp.time_from_start = Duration(sec=sec, nanosec=nsec)
            jt.points.append(jp)

        T_FINAL = t_offset + total_duration
        if jt.points:
            sec = int(T_FINAL)
            nsec = int(round((T_FINAL - sec) * 1e9))
            if nsec >= 1_000_000_000:
                sec += 1
                nsec -= 1_000_000_000
            jt.points[-1].time_from_start = Duration(sec=sec, nanosec=nsec)

        # smootherstep 验证
        if len(jt.points) > 0:
            print(f'  📊 {label}: smootherstep 位置分布验证')
            for target_p, tag in [(0.35, 'p=35%'), (0.70, 'p=70%')]:
                target_j5 = j5s2 + j5_range * target_p
                for pt in jt.points:
                    j5_pt = math.degrees(pt.positions[4])
                    if (j5_pt - target_j5) * (j5_range / abs(j5_range)) >= -1.0:
                        t_pt = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
                        print(f'     j5={target_j5:+.1f}° ({tag})  实际 t={t_pt:.2f}s')
                        break

        # 起点三帧对比（诊断）
        print(f'  🔍 {label}: 起点三帧对比')
        print(f'     start2:  '
              f'j1={math.degrees(start2[0]):+.2f} '
              f'j2={math.degrees(start2[1]):+.2f} '
              f'j3={math.degrees(start2[2]):+.2f} '
              f'j4={math.degrees(start2[3]):+.2f} '
              f'j5={math.degrees(start2[4]):+.2f}')
        if len(jt.points) > 0:
            pt0 = jt.points[0]
            t0_s = pt0.time_from_start.sec + pt0.time_from_start.nanosec * 1e-9
            print(f'     t=0帧:   '
                  f'j1={math.degrees(pt0.positions[0]):+.2f} '
                  f'j2={math.degrees(pt0.positions[1]):+.2f} '
                  f'j3={math.degrees(pt0.positions[2]):+.2f} '
                  f'j4={math.degrees(pt0.positions[3]):+.2f} '
                  f'j5={math.degrees(pt0.positions[4]):+.2f}  '
                  f'(t={t0_s:.3f}s)')
        if len(traj_qs) > 0 and len(jt.points) > 1:
            q1 = traj_qs[0]
            pt1 = jt.points[1]
            t1_s = pt1.time_from_start.sec + pt1.time_from_start.nanosec * 1e-9
            print(f'     点1:     '
                  f'j1={math.degrees(q1[0]):+.2f} '
                  f'j2={math.degrees(q1[1]):+.2f} '
                  f'j3={math.degrees(q1[2]):+.2f} '
                  f'j4={math.degrees(q1[3]):+.2f} '
                  f'j5={math.degrees(q1[4]):+.2f}  '
                  f'(t={t1_s:.3f}s)')
            if t1_s > 0:
                print(f'     ★ 第一段速度 (°/s) [t={t0_s:.3f} 到 t={t1_s:.3f}]：')
                for j_idx in range(5):
                    dv = math.degrees(q1[j_idx] - jt.points[0].positions[j_idx]) / max(1e-6, t1_s - t0_s)
                    flag = ' ⚠️' if abs(dv) > 10.0 else ''
                    print(f'       j{j_idx+1}: {dv:+7.2f}°/s{flag}')

        rt = RobotTrajectory()
        rt.joint_trajectory = jt
        print(f'  🚀 {label}-步2: 执行 {n_pts} 点轨迹（{T_FINAL:.1f}s）')
        ok, msg = self.execute_traj_blocking(rt, timeout=T_FINAL + 30.0)
        if not ok:
            print(f'  ⚠️ {label}: execute_traj_blocking 返回 {msg}，检查实际位置...')
            self.settle(0.5)
            q_check = self.get_q_enc_5()
            if q_check is not None:
                planned_end = traj_qs[-1][:5]
                diffs = [abs(math.degrees(q_check[i] - planned_end[i])) for i in range(5)]
                max_diff = max(diffs)
                print(f'  🔍 实际 vs 规划终点最大差: {max_diff:.2f}°')
                if max_diff < 5.0:
                    print(f'  ✅ 实际位置接近规划终点，认为成功')
                    ok = True
                    msg = ''
                else:
                    print(f'  ❌ 实际偏离规划终点 {max_diff:.2f}° > 5°，确认失败')
                    return False, None

        # ★ 保存轨迹
        q_final_planned = traj_qs[-1][:5]
        self._last_lay_down_traj = {
            'traj_qs': list(traj_qs),
            'start_q': list(start_q5),
            'end_q': list(q_final_planned),
            'total_duration': total_duration,
        }
        print(f'  💾 {label}: 已保存轨迹（{len(traj_qs)} 点）供反向回退')

        if self.preview_mode:
            p_planned_off = self.tip_offline(list(q_final_planned))
            if p_planned_off is not None:
                dx = (p_planned_off[0] - p_tip_step2[0]) * 1000
                dy = (p_planned_off[1] - p_tip_step2[1]) * 1000
                dz = (p_planned_off[2] - p_tip_step2[2]) * 1000
                d_tot = math.sqrt(dx*dx + dy*dy + dz*dz)
                print(f'  📐 {label}: [预览·离线表视角] 规划终点 tip 位移 '
                      f'({dx:+.1f}, {dy:+.1f}, {dz:+.1f})mm  总 {d_tot:.1f}mm')
            print(f'  📺 {label}: 预览模式（未实际执行）')
            return True, list(q_final_planned)

        # 执行模式验证
        self.settle(0.5)
        q_actual = self.get_q_enc_5()
        if q_actual is not None:
            planned_deg = [math.degrees(q) for q in q_final_planned]
            actual_deg = [math.degrees(q) for q in q_actual[:5]]
            print(f'  🔍 {label}: 执行后实际关节对比')
            for j_idx in range(5):
                diff = actual_deg[j_idx] - planned_deg[j_idx]
                flag = ' ⚠️' if abs(diff) > 5.0 else ''
                print(f'     j{j_idx+1}: 规划={planned_deg[j_idx]:+7.2f}°  '
                      f'实际={actual_deg[j_idx]:+7.2f}°  差={diff:+6.2f}°{flag}')

        p_planned_off = self.tip_offline(list(q_final_planned))
        if p_planned_off is not None:
            dx = (p_planned_off[0] - p_tip_step2[0]) * 1000
            dy = (p_planned_off[1] - p_tip_step2[1]) * 1000
            dz = (p_planned_off[2] - p_tip_step2[2]) * 1000
            d_tot = math.sqrt(dx*dx + dy*dy + dz*dz)
            print(f'  📐 {label}: 规划终点 tip 位移（离线表视角）'
                  f'({dx:+.1f}, {dy:+.1f}, {dz:+.1f})mm  总 {d_tot:.1f}mm')

        print(f'  ✅ {label}: 躺平完成（规划终点 j5={math.degrees(q_final_planned[4]):.2f}°）')
        return True, list(q_final_planned)

   
    def lay_down_reverse(self, start_q5, label='躺平反向回退', vel=OFFLINE_STEP_VEL):
        """躺平反向回退：从躺平终点回到 B 点姿态
           梯形速度曲线（起止速度 0，中间匀速，10 秒）
           ★ t=0 帧用执行时的实时值 + 0.3s 过渡帧
        """
        if start_q5 is None:
            return False, None
        if not hasattr(self, '_last_lay_down_traj') or self._last_lay_down_traj is None:
            print(f'  ❌ {label}: 无躺平轨迹可回退（请先跑一次躺平）')
            return False, None

        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        from moveit_msgs.msg import RobotTrajectory

        traj_info = self._last_lay_down_traj
        traj_qs_fwd = traj_info['traj_qs']
        start_q_orig = traj_info['start_q']
        total_duration = 30.0   # 反向固定 10 秒

        traj_qs_rev = list(reversed(traj_qs_fwd))

        print(f'  🔄 {label}: 执行反向回退')
        print(f'  🔄 {label}: 从 j5={math.degrees(traj_qs_rev[0][4]):+.1f}° '
              f'→ j5={math.degrees(traj_qs_rev[-1][4]):+.1f}°')
        print(f'  🔄 {label}: 共 {len(traj_qs_rev)} 点，时长 {total_duration:.1f}s（梯形）')

        # 构造反向轨迹
        jt = JointTrajectory()
        jt.header.frame_id = BASE_FRAME
        jt.joint_names = list(JOINT_ALL)
        n_pts = len(traj_qs_rev)

        # ★ t=0 帧：执行时的实时值
                # ★ t=0 帧：预览用规划值（traj_qs_rev[0]），执行用实时值
        if self.preview_mode:
            start_q6_rev = list(traj_qs_rev[0])
        else:
            q_now_rev = self.get_q_enc_5()
            if q_now_rev is not None:
                start_q6_rev = list(q_now_rev[:5]) + [0.0]
                if len(start_q6_rev) < 6:
                    start_q6_rev += [0.0] * (6 - len(start_q6_rev))
                start_q6_rev = start_q6_rev[:6]
                dev_rev = max(abs(math.degrees(q_now_rev[i] - start_q5[i])) for i in range(5))
                if dev_rev > 1.0:
                    print(f'  ⚠️ {label}: 起点偏差 {dev_rev:.2f}°（传入值 vs 实际值），用实际值')
            else:
                start_q6_rev = list(start_q5[:5]) + [0.0]
                if len(start_q6_rev) < 6:
                    start_q6_rev += [0.0] * (6 - len(start_q6_rev))
                start_q6_rev = start_q6_rev[:6]

        jp_start = JointTrajectoryPoint()
        jp_start.positions = list(start_q6_rev)
        jp_start.time_from_start = Duration(sec=0, nanosec=0)
        jt.points.append(jp_start)



        # ★ 过渡帧：只在执行模式加（承接实际起点偏差）
        if self.preview_mode:
            t_offset_rev = 0.0
        else:
            T_SETTLE = 0.3
            jp_settle = JointTrajectoryPoint()
            jp_settle.positions = list(traj_qs_rev[0])
            sec_s = int(T_SETTLE)
            nsec_s = int(round((T_SETTLE - sec_s) * 1e9))
            jp_settle.time_from_start = Duration(sec=sec_s, nanosec=nsec_s)
            jt.points.append(jp_settle)
            t_offset_rev = T_SETTLE

        # 梯形速度曲线时间分配
        j5_rev_start_deg = math.degrees(traj_qs_rev[0][4])
        j5_rev_end_deg = math.degrees(traj_qs_rev[-1][4])
        j5_range_rev = j5_rev_end_deg - j5_rev_start_deg
        if abs(j5_range_rev) < 1e-6:
            j5_range_rev = 1.0

        for i, q6 in enumerate(traj_qs_rev):
            # ★ i=0 已经作为过渡帧（t=T_SETTLE）加过了，跳过避免时间戳重复
            if i == 0:
                continue
            j5_cur_deg = math.degrees(q6[4])
            progress = (j5_cur_deg - j5_rev_start_deg) / j5_range_rev
            progress = max(0.0, min(1.0, progress))
            t_norm = _trapz_t_norm(progress, T_acc=0.2)
            t_sec = t_offset_rev + total_duration * t_norm
            sec = int(t_sec)
            nsec = int(round((t_sec - sec) * 1e9))
            if nsec >= 1_000_000_000:
                sec += 1
                nsec -= 1_000_000_000
            jp = JointTrajectoryPoint()
            jp.positions = list(q6)
            jp.time_from_start = Duration(sec=sec, nanosec=nsec)
            jt.points.append(jp)

        T_TOTAL = t_offset_rev + total_duration
        if jt.points:
            sec = int(T_TOTAL)
            nsec = int(round((T_TOTAL - sec) * 1e9))
            if nsec >= 1_000_000_000:
                sec += 1
                nsec -= 1_000_000_000
            jt.points[-1].time_from_start = Duration(sec=sec, nanosec=nsec)


        rt = RobotTrajectory()
        rt.joint_trajectory = jt

        print(f'  🚀 {label}: 执行 {n_pts + 2} 点反向轨迹（{T_TOTAL:.1f}s）')
        ok, msg = self.execute_traj_blocking(rt, timeout=T_TOTAL + 30.0)
        if not ok:
            print(f'  ❌ {label}: 执行失败 {msg}')
            return False, None

        # ★ 预览模式
        if self.preview_mode:
            print(f'  📺 {label}: 预览模式（未实际执行）')
            q_rev_end = traj_qs_rev[-1][:5]
            return True, list(q_rev_end)

        # 执行模式验证
        self.settle(0.3)
        q_final = self.get_q_enc_5()
        if q_final is None:
            q_final = traj_qs_rev[-1][:5]

        start_deg = [math.degrees(q) for q in start_q_orig[:5]]
        final_deg = [math.degrees(q) for q in q_final[:5]]
        max_err = max(abs(final_deg[i] - start_deg[i]) for i in range(5))
        print(f'  📐 {label}: 回退后与躺平起点最大误差 {max_err:.2f}°')
        print(f'  ✅ {label}: 反向回退完成')

        self._last_lay_down_traj = None
        return True, q_final
    
    
    
    def lay_down_cartesian_single_call(self, start_q5, angle_deg, yaw_deg=0.0,
                                        num_waypoints=12, max_step=0.003,
                                        j4_tol=3.0, label='躺平',
                                        total_duration=15.0):
        """躺平：
          第 0 段：平面归位（j1 → atan2(tip_y, tip_x)，其它关节重解，末端位置不变）
          段 A：j5 起始 → -88°（j1 锁死 ±1°，j2/j3/j5 多方向 seed 联动）
          段 B：j5 -88° → -92°（跨 -90°，末端 ≤1mm，j1 锁死）
          段 C：j5 -92° → -210° 或 工具轴 z < -0.85（j1 锁死，j4 自由）
        时间分配：归位 5%，其余 95% 按 5:3:2
        ★ 前提：j5 关节限位已改到 [-210°, 30°]
        """
        if start_q5 is None:
            return False, None

        start_q5_original = list(start_q5)

        # =====================================================
        # 第 0 段：平面归位
        # =====================================================
        tip_pose_init = self._fk_tip_pose_6(list(start_q5) + [0.0])
        if tip_pose_init is None:
            print(f'  ❌ {label}: 起点 FK 失败')
            return False, None
        tip_pos_init = (tip_pose_init.position.x,
                        tip_pose_init.position.y,
                        tip_pose_init.position.z)
        tip_quat_init = (tip_pose_init.orientation.x, tip_pose_init.orientation.y,
                         tip_pose_init.orientation.z, tip_pose_init.orientation.w)
        theta_planar_deg = math.degrees(math.atan2(tip_pos_init[1], tip_pos_init[0]))
        j1_current_deg = math.degrees(start_q5[0])
        print(f'  🔧 {label}: 平面归位——目标 j1={theta_planar_deg:+.2f}° '
              f'(当前 {j1_current_deg:+.2f}°，Δ={theta_planar_deg - j1_current_deg:+.2f}°)')

        q_planar = None
        for j1_offset_deg in [0.0, +2.0, -2.0, +5.0, -5.0, +8.0, -8.0]:
            seed_try = list(start_q5) + ([0.0] if len(start_q5) < 6 else [])
            seed_try[0] = math.radians(theta_planar_deg + j1_offset_deg)
            q_try = self.solve_ik_6dof(tip_pos_init, tip_quat_init, seed=seed_try)
            if q_try is None:
                continue
            if abs(math.degrees(q_try[0]) - theta_planar_deg) > 1.5:
                continue
            p_try = self._fk_tip_pose_6(q_try)
            if p_try is None:
                continue
            err = float(np.linalg.norm(
                np.array([p_try.position.x, p_try.position.y, p_try.position.z])
                - np.array(tip_pos_init))) * 1000
            if err > 1.0:
                continue
            q_planar = q_try
            print(f'  ✅ {label}: 平面归位成功  '
                  f'j1 {j1_current_deg:.2f}° → {math.degrees(q_try[0]):.2f}°  '
                  f'末端位置误差={err:.2f}mm')
            print(f'       新关节: j2={math.degrees(q_try[1]):+.1f}° '
                  f'j3={math.degrees(q_try[2]):+.1f}° j4={math.degrees(q_try[3]):+.1f}° '
                  f'j5={math.degrees(q_try[4]):+.1f}° j6={math.degrees(q_try[5]):+.1f}°')
            break

        if q_planar is not None:
            start_q5 = list(q_planar[:5])
            if len(q_planar) > 5:
                start_q5_for_j6 = float(q_planar[5])
            else:
                start_q5_for_j6 = 0.0
        else:
            print(f'  ⚠️ {label}: 平面归位 IK 严格解失败，尝试宽约束兜底')
            seed_try = list(start_q5) + ([0.0] if len(start_q5) < 6 else [])
            seed_try[0] = math.radians(theta_planar_deg)
            q_try = self.solve_ik_6dof(tip_pos_init, tip_quat_init, seed=seed_try)
            if q_try is not None:
                start_q5 = list(q_try[:5])
                start_q5_for_j6 = float(q_try[5]) if len(q_try) > 5 else 0.0
                print(f'  ⚠️ {label}: 近似归位  j1={math.degrees(q_try[0]):.2f}° '
                      f'(偏差 {math.degrees(q_try[0]) - theta_planar_deg:+.2f}°)')
            else:
                start_q5_for_j6 = 0.0
                print(f'  ⚠️ {label}: 平面归位完全失败，用原起点继续')
        # =====================================================
        # 归位结束，后续躺平从 start_q5 开始，j1 锁死
        # =====================================================

        # 起点（归位后）FK
        pose = self._fk_tip_pose_6(list(start_q5) + [0.0])
        if pose is None:
            print(f'  ❌ {label}: 归位后 FK 失败')
            return False, None
        tip_pos = np.array([pose.position.x, pose.position.y, pose.position.z])
        q_start_quat = (pose.orientation.x, pose.orientation.y,
                        pose.orientation.z, pose.orientation.w)

        horiz = np.array([-tip_pos[0], -tip_pos[1], 0.0])
        n = np.linalg.norm(horiz)
        horiz = horiz / n if n > 1e-6 else np.array([1.0, 0.0, 0.0])
        yaw_rad = math.radians(yaw_deg)
        Rz = np.array([
            [math.cos(yaw_rad), -math.sin(yaw_rad), 0],
            [math.sin(yaw_rad),  math.cos(yaw_rad), 0],
            [0,                  0,                 1]
        ])
        horiz_rot = Rz @ horiz
        horiz_rot = horiz_rot / np.linalg.norm(horiz_rot)
        rot_axis = np.cross(np.array([0, 0, 1.0]), horiz_rot)
        rot_axis = rot_axis / np.linalg.norm(rot_axis)

        use_offline_comp = not self.preview_mode
        if use_offline_comp:
            p_phys_target = self.tip_offline(start_q5)
            if p_phys_target is None:
                p_phys_target = np.array(tip_pos)
            p_enc0 = self.tip_urdf(start_q5)
            p_off0 = self.tip_offline(start_q5)
            delta_bend0 = (p_off0 - p_enc0) if (p_enc0 is not None and p_off0 is not None) \
                          else np.zeros(3)
        else:
            p_phys_target = np.array(tip_pos)
            delta_bend0 = np.zeros(3)
        wp_pos_end = p_phys_target - delta_bend0

        p_start_fk = np.array(tip_pos)
        print(f'  📌 {label}: 归位后起点 FK = '
              f'({p_start_fk[0]*1000:+.1f}, {p_start_fk[1]*1000:+.1f}, '
              f'{p_start_fk[2]*1000:+.1f})mm')

        j5_start_deg = math.degrees(start_q5[4])
        j6_start_deg = start_q5_for_j6
        j1_locked = start_q5[0]  # ★ j1 锁死值（归位后）
        print(f'  🔒 {label}: j1 锁死 {math.degrees(j1_locked):+.2f}°  '
              f'起始 j5={j5_start_deg:+.1f}° j2={math.degrees(start_q5[1]):+.1f}° '
              f'j3={math.degrees(start_q5[2]):+.1f}°')

        def _quat_at_theta(theta_rad):
            q_rot = _quat_from_axis_angle(rot_axis, theta_rad)
            return _quat_mul(q_rot, q_start_quat)

        def _tool_z_world(q6):
            pose_tool = self._fk_tip_pose_6(q6)
            if pose_tool is None:
                return None
            q = pose_tool.orientation
            R = quat_to_R((q.x, q.y, q.z, q.w))
            return R @ np.array([0, 0, 1.0])
       
       
       
        # ===== 验证：平面公式 FK vs URDF FK =====
        print(f'  🔍 [验证] 平面公式 vs URDF FK：')
        r_urdf = math.sqrt(tip_pos[0]**2 + tip_pos[1]**2)
        z_urdf = tip_pos[2]
        r_formula, z_formula = self._planar_chain_fk(
            math.degrees(start_q5[1]), math.degrees(start_q5[2]),
            math.degrees(start_q5[4]))
        print(f'    起点 URDF: r={r_urdf*1000:.1f}mm z={z_urdf*1000:.1f}mm')
        print(f'    起点公式: r={r_formula*1000:.1f}mm z={z_formula*1000:.1f}mm')
        print(f'    误差: Δr={(r_urdf-r_formula)*1000:+.1f}mm '
              f'Δz={(z_urdf-z_formula)*1000:+.1f}mm')
        # =====================================================
        # 段 A：j5 → -88°（j1 锁死，j2/j3/j5 联动）
        # =====================================================
        print(f'  === {label}-段A: j5 {j5_start_deg:+.1f}° → -88°（j1 锁死）===')
        qA_list = []
        q_prev_6 = list(start_q5) + ([0.0] if len(start_q5) < 6 else [])
        q_prev_6[5] = j6_start_deg
        j5_A_target_deg = -88.0
        j5_step_deg = -1.0
        j4_tol_A_rad = math.radians(12.0)
        j1_tol_lock = math.radians(1.5)
        n_steps_A_max = 200

        seed_combos_A = []
        for j2_off in [-3.0, -2.0, -1.0, 0.0, +1.0, +2.0]:
            for j3_off in [-3.0, -2.0, -1.0, 0.0, +1.0, +2.0, +3.0, +4.0]:
                seed_combos_A.append((j2_off, j3_off))

        for i_step in range(1, n_steps_A_max + 1):
            if self._stop_requested:
                return False, None
            j5_now_deg = math.degrees(q_prev_6[4])
            if j5_now_deg <= j5_A_target_deg + 0.5:
                print(f'  🛑 {label}-段A 到达 j5={j5_now_deg:.1f}°')
                break
            j5_target_deg = max(j5_A_target_deg, j5_now_deg + j5_step_deg)
            theta_rad = math.radians(j5_start_deg - j5_target_deg)
            quat_target = _quat_at_theta(theta_rad)

            q_ik = None
            for j2_off, j3_off in seed_combos_A:
                seed = list(q_prev_6)
                seed[0] = j1_locked
                seed[4] = math.radians(j5_target_deg)
                seed[2] = q_prev_6[2] + math.radians(j3_off)
                seed[1] = q_prev_6[1] + math.radians(j2_off)
                q_try = self.solve_ik_6dof(wp_pos_end, quat_target, seed=seed)
                if q_try is None:
                    continue
                if abs(q_try[0] - j1_locked) > j1_tol_lock:
                    continue
                if math.degrees(q_try[4]) > j5_now_deg + 1.0:
                    continue
                if abs(q_try[3] - q_prev_6[3]) > j4_tol_A_rad * 1.5:
                    continue
                p_try = self._fk_tip_pose_6(q_try)
                if p_try is None:
                    continue
                p_try_arr = np.array([p_try.position.x, p_try.position.y, p_try.position.z])
                err = max(float(np.linalg.norm(p_try_arr - np.array(wp_pos_end))) * 1000,
                          float(np.linalg.norm(p_try_arr - p_start_fk)) * 1000)
                if err > 3.0:
                    continue
                q_ik = q_try
                break

            if q_ik is None:
                print(f'  ❌ {label}-段A step {i_step}: j5={j5_now_deg:.1f}° → '
                      f'{j5_target_deg:.1f}° 无解')
                # 诊断：打印当前 j2/j3/j4/j6 + 目标位姿
                print(f'     当前: j2={math.degrees(q_prev_6[1]):+.1f}° '
                      f'j3={math.degrees(q_prev_6[2]):+.1f}° '
                      f'j4={math.degrees(q_prev_6[3]):+.1f}° '
                      f'j6={math.degrees(q_prev_6[5]):+.1f}°')
                # 尝试 j5 不动，看能否解出当前位姿（验证位姿本身可解）
                q_now_ik = self.solve_ik_6dof(wp_pos_end, quat_target, seed=q_prev_6)
                if q_now_ik is not None:
                    print(f'     位姿本身可解（j5 不动）：j5={math.degrees(q_now_ik[4]):.1f}°')
                else:
                    print(f'     ⚠️ 位姿本身无解，目标姿态不可达')
                break

            qA_list.append(q_ik)
            q_prev_6 = q_ik
            if i_step % 10 == 0:
                print(f'    [段A {i_step:3d}] j1={math.degrees(q_ik[0]):+6.2f}° '
                      f'j2={math.degrees(q_ik[1]):+6.1f}° j3={math.degrees(q_ik[2]):+6.1f}° '
                      f'j4={math.degrees(q_ik[3]):+6.1f}° j5={math.degrees(q_ik[4]):+6.1f}° '
                      f'j6={math.degrees(q_ik[5]):+6.1f}° err={err:.2f}mm')

        if not qA_list:
            print(f'  ❌ {label}-段A 无有效步')
            return False, None
        qA_end_6 = list(qA_list[-1])
        print(f'  ✅ {label}-段A: {len(qA_list)} 步  '
              f'j2 {math.degrees(start_q5[1]):.1f}° → {math.degrees(qA_end_6[1]):.1f}°  '
              f'j3 {math.degrees(start_q5[2]):.1f}° → {math.degrees(qA_end_6[2]):.1f}°  '
              f'j4 {math.degrees(start_q5[3]):.1f}° → {math.degrees(qA_end_6[3]):.1f}°  '
              f'j5 {j5_start_deg:.1f}° → {math.degrees(qA_end_6[4]):.1f}°  '
              f'j6 {j6_start_deg:.1f}° → {math.degrees(qA_end_6[5]):.1f}°')

        # =====================================================
        # 段 B：j5 -88° → -92°（跨 -90°，j1 锁死，j2/j3/j5 联动）
        # =====================================================
        print(f'  === {label}-段B: j5 {math.degrees(qA_end_6[4]):.1f}° → -92°（跨 -90°）===')
        qB_list = []
        q_prev_B = list(qA_end_6)
        j5_B_target_deg = -92.0
        j5_step_B_deg = -1.0
        j4_tol_B_rad = math.radians(15.0)
        n_steps_B_max = 30

        seed_combos_B = []
        for j2_off in [-2.0, -1.0, 0.0, +1.0]:
            for j3_off in [0.0, +1.0, +2.0]:
                for j5_off in [0.0, -0.5, -1.0]:
                    seed_combos_B.append((j2_off, j3_off, j5_off))

        for i_step in range(1, n_steps_B_max + 1):
            if self._stop_requested:
                return False, None
            j5_now_deg = math.degrees(q_prev_B[4])
            if j5_now_deg <= j5_B_target_deg + 0.3:
                print(f'  🛑 {label}-段B 到达 j5={j5_now_deg:.1f}°')
                break
            j5_target_deg = max(j5_B_target_deg, j5_now_deg + j5_step_B_deg)
            theta_rad = math.radians(j5_start_deg - j5_target_deg)
            quat_target = _quat_at_theta(theta_rad)

            q_ik = None
            for j2_off, j3_off, j5_off in seed_combos_B:
                seed = list(q_prev_B)
                seed[0] = j1_locked
                seed[4] = math.radians(j5_target_deg + j5_off)
                seed[2] = q_prev_B[2] + math.radians(j3_off)
                seed[1] = q_prev_B[1] + math.radians(j2_off)
                q_try = self.solve_ik_6dof(wp_pos_end, quat_target, seed=seed)
                if q_try is None:
                    continue
                if abs(q_try[0] - j1_locked) > j1_tol_lock:
                    continue
                if math.degrees(q_try[4]) > j5_now_deg + 0.5:
                    continue
                if abs(q_try[3] - q_prev_B[3]) > j4_tol_B_rad:
                    continue
                p_try = self._fk_tip_pose_6(q_try)
                if p_try is None:
                    continue
                p_try_arr = np.array([p_try.position.x, p_try.position.y, p_try.position.z])
                err = float(np.linalg.norm(p_try_arr - np.array(wp_pos_end))) * 1000
                if err > 1.0:
                    continue
                q_ik = q_try
                break

            if q_ik is None:
                print(f'  ⚠️ {label}-段B step {i_step}: j5={j5_now_deg:.1f}° 无解，停止')
                break

            qB_list.append(q_ik)
            q_prev_B = q_ik
            if i_step % 2 == 0:
                print(f'    [段B {i_step:2d}] j2={math.degrees(q_ik[1]):+6.1f}° '
                      f'j3={math.degrees(q_ik[2]):+6.1f}° j4={math.degrees(q_ik[3]):+6.1f}° '
                      f'j5={math.degrees(q_ik[4]):+6.1f}° j6={math.degrees(q_ik[5]):+6.1f}° '
                      f'err={err:.2f}mm')

        if not qB_list:
            print(f'  ⚠️ {label}-段B 无有效步')
            qB_end_6 = list(qA_end_6)
        else:
            qB_end_6 = list(qB_list[-1])
            print(f'  ✅ {label}-段B: {len(qB_list)} 步  '
                  f'j5 {math.degrees(qA_end_6[4]):.1f}° → {math.degrees(qB_end_6[4]):.1f}°  '
                  f'j4 {math.degrees(qA_end_6[3]):.1f}° → {math.degrees(qB_end_6[3]):.1f}°')
            pB_s_pose = self._fk_tip_pose_6(qA_end_6)
            pB_e_pose = self._fk_tip_pose_6(qB_end_6)
            if pB_s_pose is not None and pB_e_pose is not None:
                disp = float(np.linalg.norm(
                    np.array([pB_e_pose.position.x, pB_e_pose.position.y, pB_e_pose.position.z])
                    - np.array([pB_s_pose.position.x, pB_s_pose.position.y, pB_s_pose.position.z]))) * 1000
                print(f'  📐 {label}-段B 末端位移：{disp:.2f}mm')

        # =====================================================
        # 段 C：j5 -92° → -210° 或 工具朝下（j1 锁死，j4 自由）
        # =====================================================
        print(f'  === {label}-段C: j5 {math.degrees(qB_end_6[4]):.1f}° → -210° 或工具朝下 ===')
        qC_list = []
        q_prev_C = list(qB_end_6)
        j5_C_target_deg = -210.0
        j5_step_C_deg = -3.0
        n_steps_C_max = 200

        seed_combos_C = []
        for j2_off in [-3.0, -2.0, -1.0, 0.0, +1.0, -4.0]:
            for j3_off in [0.0, +1.0, +2.0, +3.0, +4.0, +5.0]:
                seed_combos_C.append((j2_off, j3_off))
        seed_combos_C += [(-5.0, +6.0), (-4.0, +8.0), (+2.0, +4.0), (-6.0, +8.0)]

        for i_step in range(1, n_steps_C_max + 1):
            if self._stop_requested:
                return False, None
            j5_now_deg = math.degrees(q_prev_C[4])
            if j5_now_deg <= j5_C_target_deg + 0.5:
                print(f'  🛑 {label}-段C 到达 j5={j5_now_deg:.1f}°')
                break
            tool_z = _tool_z_world(q_prev_C)
            if tool_z is not None and tool_z[2] < -0.85:
                print(f'  🛑 {label}-段C 工具朝下（工具轴z={tool_z[2]:.2f}），j5={j5_now_deg:.1f}°')
                break

            j5_target_deg = max(j5_C_target_deg, j5_now_deg + j5_step_C_deg)
            theta_rad = math.radians(j5_start_deg - j5_target_deg)
            if theta_rad > math.pi:
                theta_rad = math.pi
            quat_target = _quat_at_theta(theta_rad)

            q_ik = None
            for j2_off, j3_off in seed_combos_C:
                seed = list(q_prev_C)
                seed[0] = j1_locked
                seed[4] = math.radians(j5_target_deg)
                seed[2] = q_prev_C[2] + math.radians(j3_off)
                seed[1] = q_prev_C[1] + math.radians(j2_off)
                q_try = self.solve_ik_6dof(wp_pos_end, quat_target, seed=seed)
                if q_try is None:
                    continue
                if abs(q_try[0] - j1_locked) > j1_tol_lock:
                    continue
                if math.degrees(q_try[4]) > j5_now_deg + 1.5:
                    continue
                p_try = self._fk_tip_pose_6(q_try)
                if p_try is None:
                    continue
                p_try_arr = np.array([p_try.position.x, p_try.position.y, p_try.position.z])
                err = max(float(np.linalg.norm(p_try_arr - np.array(wp_pos_end))) * 1000,
                          float(np.linalg.norm(p_try_arr - p_start_fk)) * 1000)
                if err > 3.0:
                    continue
                q_ik = q_try
                break

            if q_ik is None:
                print(f'  ❌ {label}-段C step {i_step}: j5={j5_now_deg:.1f}° → '
                      f'{j5_target_deg:.1f}° 无解，停止')
                break

            qC_list.append(q_ik)
            q_prev_C = q_ik
            if i_step % 10 == 0:
                print(f'    [段C {i_step:3d}] j1={math.degrees(q_ik[0]):+6.2f}° '
                      f'j2={math.degrees(q_ik[1]):+6.1f}° j3={math.degrees(q_ik[2]):+6.1f}° '
                      f'j4={math.degrees(q_ik[3]):+6.1f}° j5={math.degrees(q_ik[4]):+6.1f}° '
                      f'j6={math.degrees(q_ik[5]):+6.1f}° err={err:.2f}mm')

        if not qC_list:
            print(f'  ⚠️ {label}-段C 无有效步')
            qC_end_6 = list(qB_end_6)
        else:
            qC_end_6 = list(qC_list[-1])
            print(f'  ✅ {label}-段C: {len(qC_list)} 步  '
                  f'j3 {math.degrees(qB_end_6[2]):.1f}° → {math.degrees(qC_end_6[2]):.1f}°  '
                  f'j4 {math.degrees(qB_end_6[3]):.1f}° → {math.degrees(qC_end_6[3]):.1f}°  '
                  f'j5 {math.degrees(qB_end_6[4]):.1f}° → {math.degrees(qC_end_6[4]):.1f}°  '
                  f'j6 {math.degrees(qB_end_6[5]):.1f}° → {math.degrees(qC_end_6[5]):.1f}°')

        # 终点误差
        q_end_5 = list(qC_end_6[:5])
        p_enc_end_pose = self._fk_tip_pose_6(qC_end_6)
        urdf_err_mm = -1.0
        disp_start_mm = -1.0
        if p_enc_end_pose is not None:
            p_enc_end = np.array([p_enc_end_pose.position.x, p_enc_end_pose.position.y,
                                  p_enc_end_pose.position.z])
            urdf_err_mm = float(np.linalg.norm(p_enc_end - np.array(wp_pos_end))) * 1000
            disp_start_mm = float(np.linalg.norm(p_enc_end - p_start_fk)) * 1000
        phys_err_mm = -1.0
        if use_offline_comp:
            p_off_end = self.tip_offline(q_end_5)
            if p_off_end is not None:
                phys_err_mm = np.linalg.norm(p_off_end - p_phys_target) * 1000
        msg = f'  {label} 终点: URDF误差={urdf_err_mm:.2f}mm'
        if use_offline_comp:
            msg += f'  物理误差={phys_err_mm:.2f}mm'
        if disp_start_mm >= 0:
            msg += f'  相对起点位移={disp_start_mm:.2f}mm'
        print(msg)

        tool_z_final = _tool_z_world(qC_end_6)
        if tool_z_final is not None:
            print(f'  🎯 最终 j5={math.degrees(qC_end_6[4]):.1f}°  '
                  f'工具轴=({tool_z_final[0]:+.2f},{tool_z_final[1]:+.2f},{tool_z_final[2]:+.2f})')

        # =====================================================
        # 合并所有段（第 0 段归位 + A + B + C）
        # =====================================================
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        from moveit_msgs.msg import RobotTrajectory

        # 段 0：平面归位（如果 j1 有变化）
        q_orig_6 = list(start_q5_original) + ([0.0] if len(start_q5_original) < 6 else [])
        q_planar_6 = list(start_q5) + ([0.0] if len(start_q5) < 6 else [])
        if len(q_planar_6) < 6:
            q_planar_6.append(0.0)
        if len(q_orig_6) < 6:
            q_orig_6.append(0.0)
        q_orig_6 = q_orig_6[:6]
        q_planar_6 = q_planar_6[:6]

        n_planar_steps = 20
        planar_steps = []
        if abs(math.degrees(q_planar_6[0] - q_orig_6[0])) > 0.5:
            for k in range(1, n_planar_steps + 1):
                alpha = k / n_planar_steps
                phi = alpha * alpha * alpha * (alpha * (alpha * 6.0 - 15.0) + 10.0)
                q_b = [q_orig_6[j] * (1 - phi) + q_planar_6[j] * phi for j in range(6)]
                planar_steps.append(q_b)
            print(f'  ✅ 段0 平面归位：{n_planar_steps} 步')

        all_q = list(planar_steps)
        for q in qA_list:
            all_q.append(q)
        for q in qB_list:
            all_q.append(q)
        for q in qC_list:
            all_q.append(q)

        n_planar_count = len(planar_steps)
        n_total = len(all_q)
        j5_end_actual_deg = math.degrees(qC_end_6[4])
        j5_total_travel = abs(j5_start_deg - j5_end_actual_deg)
        if j5_total_travel < 1.0:
            j5_total_travel = 1.0

        jt = JointTrajectory()
        jt.header.frame_id = BASE_FRAME
        jt.joint_names = list(JOINT_ALL)
        for i, q6 in enumerate(all_q):
            if i < n_planar_count:
                # 归位段：前 5% 时间
                t_sec = total_duration * 0.05 * (i + 1) / max(1, n_planar_count)
            else:
                j5_deg = math.degrees(q6[4])
                u_est = abs(j5_start_deg - j5_deg) / j5_total_travel
                u_est = min(1.0, max(0.0, u_est))
                t_norm = self._tilt_progress_to_time(u_est)
                t_sec = total_duration * 0.05 + total_duration * 0.95 * t_norm
            sec = int(t_sec)
            nsec = int(round((t_sec - sec) * 1e9))
            if nsec >= 1_000_000_000:
                sec += 1
                nsec -= 1_000_000_000
            jp = JointTrajectoryPoint()
            jp.positions = list(q6)
            jp.time_from_start = Duration(sec=sec, nanosec=nsec)
            jt.points.append(jp)
        if jt.points:
            last = jt.points[-1]
            t_sec = total_duration
            sec = int(t_sec)
            nsec = int(round((t_sec - sec) * 1e9))
            if nsec >= 1_000_000_000:
                sec += 1
                nsec -= 1_000_000_000
            last.time_from_start = Duration(sec=sec, nanosec=nsec)

        merged_rt = RobotTrajectory()
        merged_rt.joint_trajectory = jt
        orig_pts = jt.points
        print(f'  📊 {label}: 总 {len(orig_pts)} 点  总时长 {total_duration:.1f}s  '
              f'(归位 {n_planar_count} + A {len(qA_list)} + B {len(qB_list)} + C {len(qC_list)})')

        if orig_pts:
            j1_min = min(math.degrees(p.positions[0]) for p in orig_pts)
            j1_max = max(math.degrees(p.positions[0]) for p in orig_pts)
            j2_min = min(math.degrees(p.positions[1]) for p in orig_pts)
            j2_max = max(math.degrees(p.positions[1]) for p in orig_pts)
            j3_min = min(math.degrees(p.positions[2]) for p in orig_pts)
            j3_max = max(math.degrees(p.positions[2]) for p in orig_pts)
            j4_min = min(math.degrees(p.positions[3]) for p in orig_pts)
            j4_max = max(math.degrees(p.positions[3]) for p in orig_pts)
            j5_min = min(math.degrees(p.positions[4]) for p in orig_pts)
            j5_max = max(math.degrees(p.positions[4]) for p in orig_pts)
            j6_min = min(math.degrees(p.positions[5]) for p in orig_pts)
            j6_max = max(math.degrees(p.positions[5]) for p in orig_pts)
            print(f'  🔍 {label}: j1=[{j1_min:.2f},{j1_max:.2f}]°  '
                  f'j2=[{j2_min:.1f},{j2_max:.1f}]°  '
                  f'j3=[{j3_min:.1f},{j3_max:.1f}]°  '
                  f'j4=[{j4_min:.1f},{j4_max:.1f}]°  '
                  f'j5=[{j5_min:.1f},{j5_max:.1f}]°  '
                  f'j6=[{j6_min:.1f},{j6_max:.1f}]°')

        if self.preview_mode:
            if not self._preview_trajs:
                rs = RobotState()
                rs.joint_state.name = list(JOINT_ALL)
                rs.joint_state.position = list(start_q5_original) + [0.0]
                self._preview_start_state = rs
            self._preview_trajs.append(merged_rt)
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

        ok, msg = self.execute_traj_blocking(
            merged_rt, timeout=total_duration + 60.0)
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
        rot_axis = np.cross(np.array([0, 0, 1.0]), horiz_rot)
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
        self._reach_mask = None
        self._x_axis_px = None
        self._reach_mask = None   # ★ 可达区域蒙版
        
    def update_frame(self, frame_bgr):
        self.frame = frame_bgr
        self._render()

    def _render(self):
        if self.frame is None:
            return
        h, w = self.frame.shape[:2]
        disp = self.frame.copy()
                # 叠加可达蒙版
        reach_mask = getattr(self, '_reach_mask', None)
        if reach_mask is not None and reach_mask.shape[:2] == disp.shape[:2]:
            disp = cv2.addWeighted(disp, 0.6, reach_mask, 0.4, 0)

        reach_mask = getattr(self, '_reach_mask', None)

        if reach_mask is not None and reach_mask.shape[:2] == disp.shape[:2]:
            # 半透明叠加
            disp = cv2.addWeighted(disp, 0.6, reach_mask, 0.4, 0)
        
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
            # 根据可达性选颜色（默认粉 = 未评估，绿 = 主躺平OK，黄 = 侧躺平OK，红 = 都不可达）
            b_color = getattr(self, '_b_color', (255, 0, 128))
            cv2.circle(disp, (int(x), int(y)), 10, b_color, -1)
            cv2.putText(disp, 'B', (int(x)+14, int(y)-14),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, b_color, 2)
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
        self._reach_mask = None   # ★ 重置蒙版
        self._render()
        self.points_changed.emit(self.points)
        self.point_a_changed.emit(None)
        self.point_b_changed.emit(None)
        self._reach_mask = None
        self._x_axis_px = None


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
        # ★ 启动后强制确认大臂物理角度
        QTimer.singleShot(300, self._require_phys_j2)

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
        btn_reach = QPushButton('🔲 生成可达区域')
        btn_reach.setStyleSheet('background:#cfc; font-weight:bold;')
        btn_reach.clicked.connect(self._on_generate_reach)
        btn_row.addWidget(btn_reach)
        
        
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

 
 
    def _generate_reach_mask_from_bbox(self, bbox):
        """用包围盒生成蒙版（矩形内绿，外黄看 y≈0，其余红）"""
        r_min, r_max, z_min, z_max = bbox
        if self.T_cam_obj is None:
            return None
        frame = self.cam_widget.frame
        if frame is None:
            return None
        h, w = frame.shape[:2]

        pts = self.cam_widget.points
        if len(pts) < 4:
            return None
        poly = np.array(pts, dtype=np.int32).reshape((-1, 1, 2))

        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        x_min = int(max(0, min(xs)))
        x_max = int(min(w, max(xs)))
        y_min = int(max(0, min(ys)))
        y_max = int(min(h, max(ys)))

        step = 15
        mask_bgr = np.zeros((h, w, 3), dtype=np.uint8)

        import time as _time
        _t0 = _time.time()
        n_inside = 0
        n_green = 0
        n_yellow = 0

        for v in range(y_min, y_max, step):
            for u in range(x_min, x_max, step):
                if cv2.pointPolygonTest(poly, (float(u), float(v)), False) < 0:
                    continue
                n_inside += 1

                B = self._pixel_to_base(u, v)
                if B is None:
                    continue
                r = math.sqrt(B[0]**2 + B[1]**2)
                z = B[2]
                y_world = B[1]

                main_ok = (r_min <= r <= r_max and z_min <= z <= z_max)
                if main_ok:
                    color = (0, 180, 0)
                    n_green += 1
                else:
                    side_ok = (abs(y_world) < 0.02 and B[0] > 0.3)
                    if side_ok:
                        color = (0, 220, 255)
                        n_yellow += 1
                    else:
                        color = (0, 0, 200)

                mask_bgr[v:v+step, u:u+step] = color

        print(f'  ✅ 蒙版生成完成  框内 {n_inside} 像素  '
              f'绿={n_green} 黄={n_yellow}  耗时 {_time.time()-_t0:.3f}s')
        return mask_bgr

    def _precompute_reach_bbox(self):
        """预计算主躺平可达区域的 (r, z) 包围盒（4 次二分，约 15 秒）"""
        import time as _time
        _t0 = _time.time()
        print(f'  🔍 预计算可达包围盒 ...')

        def is_reachable(r, z):
            j2_t, j3_t, err = self.bridge.planar_ik_j5_fixed(r, z, -90.0)
            return (j2_t is not None and err < 5.0
                    and 0 <= j2_t <= 90 and -89 <= j3_t <= 89)

        r_mid = 1.2
        z_mid = -0.5

        # r_min
        r_lo, r_hi = 0.3, r_mid
        for _ in range(4):
            r_test = (r_lo + r_hi) / 2
            if is_reachable(r_test, z_mid):
                r_hi = r_test
            else:
                r_lo = r_test
        r_min = r_hi
        print(f'    r_min = {r_min:.2f}m  耗时 {_time.time()-_t0:.1f}s')

        # r_max
        r_lo, r_hi = r_mid, 2.2
        for _ in range(4):
            r_test = (r_lo + r_hi) / 2
            if is_reachable(r_test, z_mid):
                r_lo = r_test
            else:
                r_hi = r_test
        r_max = r_lo
        print(f'    r_max = {r_max:.2f}m  耗时 {_time.time()-_t0:.1f}s')

        # z_min
        z_lo, z_hi = -1.0, z_mid
        for _ in range(4):
            z_test = (z_lo + z_hi) / 2
            if is_reachable(r_mid, z_test):
                z_lo = z_test
            else:
                z_hi = z_test
        z_min = z_lo
        print(f'    z_min = {z_min:.2f}m  耗时 {_time.time()-_t0:.1f}s')

        # z_max
        z_lo, z_hi = z_mid, 0.1
        for _ in range(4):
            z_test = (z_lo + z_hi) / 2
            if is_reachable(r_mid, z_test):
                z_hi = z_test
            else:
                z_lo = z_test
        z_max = z_hi
        print(f'    z_max = {z_max:.2f}m  耗时 {_time.time()-_t0:.1f}s')

        print(f'  ✅ 包围盒  r∈[{r_min:.2f}, {r_max:.2f}]m  '
              f'z∈[{z_min:.2f}, {z_max:.2f}]m  '
              f'总耗时 {_time.time()-_t0:.1f}s')
        return (r_min, r_max, z_min, z_max)
    def _precompute_reach_profile(self):
        """预计算主躺平可达区域的 z-r 分层曲线（每层算 r_min, r_max）"""
        import time as _time
        _t0 = _time.time()
        print(f'  🔍 预计算可达区域分层曲线 ...')

        def is_reachable(r, z):
            j2_t, j3_t, err = self.bridge.planar_ik_j5_fixed(r, z, -90.0)
            return (j2_t is not None and err < 5.0
                    and 0 <= j2_t <= 90 and -89 <= j3_t <= 89)

        z_levels = [-0.75 + k * 0.075 for k in range(0, 11)]
        profile = []
        for i_z, z in enumerate(z_levels):
            r_scan = [0.5 + k * 0.1 for k in range(0, 18)]
            reachable = [r for r in r_scan if is_reachable(r, z)]
            if not reachable:
                profile.append((z, None, None))
                print(f'    z={z:.3f}m: 不可达  耗时 {_time.time()-_t0:.1f}s')
                continue

            r_min_coarse = min(reachable)
            r_lo = max(0.4, r_min_coarse - 0.1)
            r_hi = r_min_coarse
            for _ in range(3):
                r_mid = (r_lo + r_hi) / 2
                if is_reachable(r_mid, z):
                    r_hi = r_mid
                else:
                    r_lo = r_mid
            r_min = r_hi

            r_max_coarse = max(reachable)
            r_lo = r_max_coarse
            r_hi = min(2.3, r_max_coarse + 0.1)
            for _ in range(3):
                r_mid = (r_lo + r_hi) / 2
                if is_reachable(r_mid, z):
                    r_lo = r_mid
                else:
                    r_hi = r_mid
            r_max = r_lo

            profile.append((z, r_min, r_max))
            print(f'    z={z:.3f}m: r∈[{r_min:.2f}, {r_max:.2f}]  '
                  f'耗时 {_time.time()-_t0:.1f}s')

        print(f'  ✅ 分层曲线完成  {len(profile)} 层  总耗时 {_time.time()-_t0:.1f}s')
        return profile
    def _on_generate_reach(self):
        """按钮：生成可达区域（后台线程计算，UI 不阻塞）"""
        if len(self.cam_widget.points) < 4:
            QMessageBox.warning(self, '提示', '请先点 4 个角点')
            return
        if getattr(self, '_reach_computing', False):
            QMessageBox.warning(self, '提示', '正在计算中，请稍候...')
            return

        self._reach_computing = True
        self._log('🔲 生成可达区域（后台计算，约 15~30 秒）')
        QApplication.processEvents()

        import threading
        def _bg_worker():
            try:
                profile = self._precompute_reach_profile()
                mask, boundary = self._generate_reach_boundary(profile)
                x_axis_px = None   # ★ 删除中线绘制
                self._pending_reach_result = (mask, x_axis_px, profile, boundary)
            except Exception as e:
                import traceback
                self._pending_reach_error = f'{e}\n{traceback.format_exc()}'

        self._pending_reach_result = None
        self._pending_reach_error = None
        t = threading.Thread(target=_bg_worker, daemon=True)
        t.start()

        # 主线程轮询后台结果
        self._reach_poll_timer = QTimer()
        self._reach_poll_timer.timeout.connect(self._check_reach_result)
        self._reach_poll_timer.start(200)
    def _require_phys_j2(self):
        """启动时计算 j2 零点 offset，让物理计算完全匹配离线表
           离线表训练零点 δ0 = offline_j2_phys(j1, 0, j3)
           当前启动 j2_enc=0 对应物理 A（用户填）
           offset = A − δ0
        """
        global _GLOBAL_J2_OFFSET_DEG

        q = self.bridge.get_q_enc_5()
        if q is None:
            QMessageBox.warning(self, '无法读取关节', '/joint_states 未就绪')
            return

        j1_deg = math.degrees(q[0])
        j2_enc_deg = math.degrees(q[1])
        j3_deg = math.degrees(q[2])

        # 临时禁用 offset，计算训练零点 δ0
        _GLOBAL_J2_OFFSET_DEG = 0.0
        delta0_train = offline_j2_phys(j1_deg, 0.0, j3_deg)

        # 弹窗：用户填当前 A
        from PyQt5.QtWidgets import QInputDialog
        text, ok = QInputDialog.getDouble(
            self, '确认大臂物理角度（j2 编码器=0 时）',
            f'离线表训练零点 δ0 = {delta0_train:+.3f}°\n'
            f'  （训练时 j2 编码器=0 对应物理角）\n\n'
            f'当前编码器 j2 = {j2_enc_deg:+.3f}°\n\n'
            f'请输入：当前 j2 编码器=0 时大臂的实际物理角度 A\n'
            f'  · 大臂竖直向上 = 0°\n'
            f'  · 大臂水平朝前 = -90°\n'
            f'  · 大臂水平朝后 = +90°\n\n'
            f'如果无法测量，可接受默认值 = δ0（即假设和训练零点一致）',
            delta0_train,
            -180.0, 180.0, 3)

        if not ok:
            QMessageBox.warning(self, '未确认', '未确认物理角度，动作按钮禁用')
            self.btn_start.setEnabled(False)
            self.btn_demo_seq.setEnabled(False)
            return

        offset = text - delta0_train
        _GLOBAL_J2_OFFSET_DEG = offset
        self.bridge.j2_offset_deg = offset
        self.bridge.zero_phys = text

        print(f'📌 物理 j2 校准：')
        print(f'   训练零点 δ0 = {delta0_train:+.3f}°')
        print(f'   当前 A      = {text:+.3f}°')
        print(f'   offset = A − δ0 = {offset:+.3f}°')

        # 验证
        j2_phys_now = offline_j2_phys(j1_deg, j2_enc_deg, j3_deg)
        print(f'   验证：编码器 {j2_enc_deg:+.3f}° → 物理 {j2_phys_now:+.3f}°')
        self._log(f'物理 j2 校准：δ0={delta0_train:+.3f}°，A={text:+.3f}°，'
                  f'offset={offset:+.3f}°')

        if abs(offset) > 10.0:
            reply = QMessageBox.warning(
                self, 'offset 偏大',
                f'offset = {offset:+.2f}° > 10°，请确认填入角度正确。\n'
                f'（如果确实如此，继续；否则取消重启）',
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if reply != QMessageBox.Yes:
                _GLOBAL_J2_OFFSET_DEG = 0.0
                self.bridge.j2_offset_deg = 0.0
                self.btn_start.setEnabled(False)
                self.btn_demo_seq.setEnabled(False)
                return

        self.btn_start.setEnabled(True)
        self.btn_demo_seq.setEnabled(True)

    def _generate_reach_boundary(self, profile):
        """框内每隔 10 像素采样，查 profile 表判断主躺平可达，
           提取可达区域边界像素，连成多边形
        """
        if self.T_cam_obj is None:
            return None, None
        frame = self.cam_widget.frame
        if frame is None:
            return None, None
        h, w = frame.shape[:2]

        pts = self.cam_widget.points
        if len(pts) < 4:
            return None, None
        poly = np.array(pts, dtype=np.int32).reshape((-1, 1, 2))

        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        x_min = int(max(0, min(xs)))
        x_max = int(min(w, max(xs)))
        y_min = int(max(0, min(ys)))
        y_max = int(min(h, max(ys)))

        step = 10
        n_rows = (y_max - y_min) // step + 1
        n_cols = (x_max - x_min) // step + 1
        reachable = np.zeros((n_rows, n_cols), dtype=np.int8)

        import time as _time
        _t0 = _time.time()
        n_inside = 0
        n_reach = 0

        for i_row in range(n_rows):
            v = y_min + i_row * step
            for i_col in range(n_cols):
                u = x_min + i_col * step
                if cv2.pointPolygonTest(poly, (float(u), float(v)), False) < 0:
                    reachable[i_row, i_col] = 0
                    continue
                n_inside += 1

                B = self._pixel_to_base(u, v)
                if B is None:
                    reachable[i_row, i_col] = -1
                    continue
                r = math.sqrt(B[0]**2 + B[1]**2)
                z = B[2]

                nearest = min(profile, key=lambda p: abs(p[0] - z))
                z_near, r_min, r_max = nearest
                if (r_min is not None and r_max is not None
                    and r_min <= r <= r_max):
                    reachable[i_row, i_col] = 1
                    n_reach += 1
                else:
                    reachable[i_row, i_col] = -1

        print(f'  ✅ 框内采样完成  框内 {n_inside} 采样点  可达 {n_reach}  '
              f'耗时 {_time.time()-_t0:.3f}s')

        boundary_cells = []
        for i_row in range(n_rows):
            for i_col in range(n_cols):
                if reachable[i_row, i_col] != 1:
                    continue
                is_boundary = False
                for di, dj in [(-1,0), (1,0), (0,-1), (0,1)]:
                    ni, nj = i_row + di, i_col + dj
                    if 0 <= ni < n_rows and 0 <= nj < n_cols:
                        if reachable[ni, nj] != 1:
                            is_boundary = True
                            break
                    else:
                        is_boundary = True
                        break
                if is_boundary:
                    u = x_min + i_col * step
                    v = y_min + i_row * step
                    boundary_cells.append((u, v))

        print(f'  ✅ 提取边界像素 {len(boundary_cells)} 个')

        if len(boundary_cells) >= 3:
            pts_arr = np.array(boundary_cells, dtype=np.int32)
            hull = cv2.convexHull(pts_arr)
            boundary_cells = [(int(p[0][0]), int(p[0][1])) for p in hull]

        mask_bgr = np.zeros((h, w, 3), dtype=np.uint8)
        if len(boundary_cells) >= 2:
            pts_arr = np.array(boundary_cells, dtype=np.int32).reshape((-1, 1, 2))
            cv2.polylines(mask_bgr, [pts_arr], isClosed=True,
                          color=(0, 255, 255), thickness=3)

        return mask_bgr, boundary_cells
    def _check_reach_result(self):
        """轮询后台计算结果"""
        if self._pending_reach_error is not None:
            self._reach_poll_timer.stop()
            self._reach_computing = False
            self._log(f'❌ 可达性计算失败: {self._pending_reach_error}')
            return
        if self._pending_reach_result is None:
            return   # 还没算完
        self._reach_poll_timer.stop()
        self._reach_computing = False
        mask, x_axis_px, profile, boundary = self._pending_reach_result
        self.cam_widget._reach_mask = mask
        self.cam_widget._x_axis_px = x_axis_px
        self._reach_profile = profile
        self._reach_boundary = boundary
        self.cam_widget._render()
        self._log(f'✅ 可达边界已生成（{len(boundary)} 个边界像素）')
        for z, r_min, r_max in profile:
            if r_min is None:
                self._log(f'   z={z:.3f}m: 不可达')
            else:
                self._log(f'   z={z:.3f}m: r∈[{r_min:.2f}, {r_max:.2f}]m')
        self._log(f'   青色粗线=主躺平可达区域边界')
    def _generate_reach_mask_from_table(self, table, r_values, z_values):
        """用预计算好的表生成蒙版（不调 IK，快）"""
        if self.T_cam_obj is None:
            return None
        frame = self.cam_widget.frame
        if frame is None:
            return None
        h, w = frame.shape[:2]

        step = 15
        mask_bgr = np.zeros((h, w, 3), dtype=np.uint8)

        import time as _time
        _t0 = _time.time()

        for v in range(0, h, step):
            for u in range(0, w, step):
                B = self._pixel_to_base(u, v)
                if B is None:
                    continue
                r = math.sqrt(B[0]**2 + B[1]**2)
                z = B[2]
                j1_deg = math.degrees(math.atan2(B[1], B[0]))

                if not (0.4 <= r <= 2.1 and -1.0 <= z <= 0.1):
                    continue

                r_near = min(r_values, key=lambda x: abs(x - r))
                z_near = min(z_values, key=lambda x: abs(x - z))
                j5_min = table.get((round(r_near, 2), round(z_near, 2)), None)
                if j5_min is None:
                    continue

                side_ok = (abs(j1_deg) > 10.0 and 0.8 <= r <= 1.9)

                if j5_min <= -90.0:
                    color = (0, 180, 0)        # 绿：主躺平可达
                elif side_ok:
                    color = (0, 200, 255)      # 黄：仅侧躺平
                else:
                    color = (0, 0, 200)        # 红：都不可达

                mask_bgr[v:v+step, u:u+step] = color

        print(f'  ✅ 蒙版生成完成  耗时 {_time.time()-_t0:.1f}s')
        return mask_bgr
    def _check_reach_result(self):
        """轮询后台计算结果"""
        if self._pending_reach_error is not None:
            self._reach_poll_timer.stop()
            self._reach_computing = False
            self._log(f'❌ 可达性计算失败: {self._pending_reach_error}')
            return
        if self._pending_reach_result is None:
            return   # 还没算完
        self._reach_poll_timer.stop()
        self._reach_computing = False
        mask, x_axis_px, profile, boundary = self._pending_reach_result
        self.cam_widget._reach_mask = mask
        self.cam_widget._x_axis_px = x_axis_px
        self._reach_profile = profile
        self._reach_boundary = boundary
        self.cam_widget._render()
        self._log(f'✅ 可达边界已生成（{len(boundary)} 个边界像素）')
        for z, r_min, r_max in profile:
            if r_min is None:
                self._log(f'   z={z:.3f}m: 不可达')
            else:
                self._log(f'   z={z:.3f}m: r∈[{r_min:.2f}, {r_max:.2f}]m')
        self._log(f'   青色粗线=主躺平可达区域边界  细青线=+X 轴')
    def _generate_reach_mask_from_boundaries(self, boundaries):
        """从预计算的 z-r 边界表生成蒙版（只算框内，逐像素查表，瞬间完成）"""
        if self.T_cam_obj is None:
            return None
        frame = self.cam_widget.frame
        if frame is None:
            return None
        h, w = frame.shape[:2]

        pts = self.cam_widget.points
        if len(pts) < 4:
            return None
        poly = np.array(pts, dtype=np.int32).reshape((-1, 1, 2))

        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        x_min = int(max(0, min(xs)))
        x_max = int(min(w, max(xs)))
        y_min = int(max(0, min(ys)))
        y_max = int(min(h, max(ys)))

        step = 15
        mask_bgr = np.zeros((h, w, 3), dtype=np.uint8)

        import time as _time
        _t0 = _time.time()
        n_inside = 0
        n_green = 0
        n_yellow = 0

        for v in range(y_min, y_max, step):
            for u in range(x_min, x_max, step):
                # 只算多边形内
                if cv2.pointPolygonTest(poly, (float(u), float(v)), False) < 0:
                    continue
                n_inside += 1

                B = self._pixel_to_base(u, v)
                if B is None:
                    continue
                r = math.sqrt(B[0]**2 + B[1]**2)
                z = B[2]
                y_world = B[1]

                # 查边界表：按 z 找最近层
                nearest = min(boundaries, key=lambda b: abs(b[0] - z))
                z_near, r_min, r_max = nearest
                main_ok = (r_min is not None and r_max is not None
                           and r_min <= r <= r_max)

                if main_ok:
                    color = (0, 180, 0)     # 绿
                    n_green += 1
                else:
                    # 侧躺平：+X 轴（y≈0）
                    side_ok = (abs(y_world) < 0.02 and B[0] > 0.3)
                    if side_ok:
                        color = (0, 220, 255)   # 黄
                        n_yellow += 1
                    else:
                        color = (0, 0, 200)     # 红

                mask_bgr[v:v+step, u:u+step] = color

        print(f'  ✅ 蒙版生成完成  框内 {n_inside} 像素  '
              f'绿={n_green} 黄={n_yellow}  '
              f'耗时 {_time.time()-_t0*1:.3f}s')
        return mask_bgr 
 
 
    def _precompute_reach_boundaries(self):
        """预计算可达边界：按 z 分层，每层二分找 r_min, r_max
           只算 j5=-90° 的可达性
        """
        import time as _time
        _t0 = _time.time()
        print(f'  🔍 预计算可达边界（按 z 分层）...')

        # z 方向：-0.9 ~ 0.0，分 10 层
        z_values = [-0.9 + k * 0.09 for k in range(0, 11)]

        def is_reachable(r, z):
            j2_t, j3_t, err = self.bridge.planar_ik_j5_fixed(r, z, -90.0)
            return (j2_t is not None and err < 5.0
                    and 0 <= j2_t <= 90 and -89 <= j3_t <= 89)

        # 按 z 分层，每层找 r_min, r_max
        boundaries = []   # 每项：(z, r_min, r_max)
        for i_z, z in enumerate(z_values):
            # 粗扫 r 找连续可达区间
            r_scan_vals = [0.5 + k * 0.1 for k in range(0, 16)]  # 0.5 ~ 2.0m
            reachable_rs = []
            for r in r_scan_vals:
                if is_reachable(r, z):
                    reachable_rs.append(r)

            if not reachable_rs:
                boundaries.append((z, None, None))   # 该 z 完全不可达
                print(f'    z={z:.2f}m: 完全不可达')
                continue

            # 精搜 r_min
            r_min_coarse = min(reachable_rs)
            r_min_lo = max(0.4, r_min_coarse - 0.1)
            r_min_hi = r_min_coarse
            for _ in range(4):
                r_mid = (r_min_lo + r_min_hi) / 2
                if is_reachable(r_mid, z):
                    r_min_hi = r_mid
                else:
                    r_min_lo = r_mid
            r_min = r_min_hi

            # 精搜 r_max
            r_max_coarse = max(reachable_rs)
            r_max_lo = r_max_coarse
            r_max_hi = min(2.2, r_max_coarse + 0.1)
            for _ in range(4):
                r_mid = (r_max_lo + r_max_hi) / 2
                if is_reachable(r_mid, z):
                    r_max_lo = r_mid
                else:
                    r_max_hi = r_mid
            r_max = r_max_lo

            boundaries.append((z, r_min, r_max))
            print(f'    z={z:.2f}m: r∈[{r_min:.2f}, {r_max:.2f}]m  '
                  f'耗时 {_time.time()-_t0:.1f}s')

        print(f'  ✅ 边界预计算完成  {len(boundaries)} 层  '
              f'总耗时 {_time.time()-_t0:.1f}s')
        return boundaries



    def _generate_reach_mask(self):
        """生成可达区域蒙版，叠加到图像上"""
        if self.T_cam_obj is None:
            QMessageBox.warning(self, '提示', '请先点 4 个角点')
            return None
        if not hasattr(self, '_reach_table'):
            # 第一次点击，预计算表（约 1 分钟）
            self._reach_table, self._r_values, self._z_values = \
                self._precompute_main_reach_table()

        frame = self.cam_widget.frame
        if frame is None:
            return None
        h, w = frame.shape[:2]

        # 每 15 像素采一个（粗网格，蒙版看起来平滑）
        step = 15
        mask_bgr = np.zeros((h, w, 3), dtype=np.uint8)

        import time as _time
        _t0 = _time.time()

        for v in range(0, h, step):
            for u in range(0, w, step):
                B = self._pixel_to_base(u, v)
                if B is None:
                    continue
                r = math.sqrt(B[0]**2 + B[1]**2)
                z = B[2]
                j1_deg = math.degrees(math.atan2(B[1], B[0]))

                # 查表（就近取整）
                r_key = round(r, 1)   # 0.05 精度 → 0.1 精度查表
                z_key = round(z, 1)
                # 找最近的 key
                if not (0.4 <= r <= 2.1 and -1.0 <= z <= 0.1):
                    continue   # 超出表格范围

                # 二分查找最近的 r/z key
                r_near = min(self._r_values, key=lambda x: abs(x - r))
                z_near = min(self._z_values, key=lambda x: abs(x - z))
                j5_min = self._reach_table.get(
                    (round(r_near, 2), round(z_near, 2)), None)
                if j5_min is None:
                    continue

                # 判断颜色
                if j5_min <= -90.0:
                    # 主躺平可达 -90°
                    mask_bgr[v:v+step, u:u+step] = (0, 180, 0)       # 绿
                elif j5_min <= -60.0:
                    # 主躺平部分可达（-60 ~ -90），但不够
                    # 侧躺平看方位角
                    if abs(j1_deg) > 10.0 and 0.8 <= r <= 1.9:
                        mask_bgr[v:v+step, u:u+step] = (0, 200, 255) # 黄
                    else:
                        mask_bgr[v:v+step, u:u+step] = (0, 0, 200)   # 红
                else:
                    # j5 只能到 -60° 以上，完全不行
                    if abs(j1_deg) > 10.0 and 0.8 <= r <= 1.9:
                        mask_bgr[v:v+step, u:u+step] = (0, 200, 255) # 黄（侧躺平仍可试）
                    else:
                        mask_bgr[v:v+step, u:u+step] = (0, 0, 200)   # 红

        _t1 = _time.time()
        print(f'  ✅ 蒙版生成完成  耗时 {_t1 - _t0:.1f}s')
        return mask_bgr

    def _precompute_main_reach_table(self):
        """预计算 (r, z) → j5 最远可达（后台线程用）"""
        import time as _time
        _t0 = _time.time()
        print(f'  🔍 预计算可达性表 ...')

        # r: 0.5~2.0，步长 0.1（16 个值）
        r_values = [0.5 + k * 0.1 for k in range(0, 16)]
        # z: -0.9~0.0，步长 0.1（10 个值）
        z_values = [-0.9 + k * 0.1 for k in range(0, 10)]

        total = len(r_values) * len(z_values)
        table = {}
        idx = 0
        for r in r_values:
            for z in z_values:
                idx += 1
                if idx % 20 == 0:
                    print(f'    进度 {idx}/{total} ({idx*100//total}%)  '
                          f'耗时 {_time.time()-_t0:.1f}s')
                # 二分 4 次（精度 ~2°，够用）
                j2_t, j3_t, err = self.bridge.planar_ik_j5_fixed(r, z, -90.0)
                if (j2_t is not None and err < 5.0
                    and 0 <= j2_t <= 90 and -89 <= j3_t <= 89):
                    j5_lo, j5_hi = -90.0, -180.0
                else:
                    j5_lo, j5_hi = -40.0, -90.0
                for _ in range(4):
                    j5_mid = (j5_lo + j5_hi) / 2.0
                    j2_m, j3_m, err_m = self.bridge.planar_ik_j5_fixed(r, z, j5_mid)
                    ok_m = (j2_m is not None and err_m < 5.0
                            and 0 <= j2_m <= 90 and -89 <= j3_m <= 89)
                    if ok_m:
                        j5_lo = j5_mid
                    else:
                        j5_hi = j5_mid
                table[(round(r, 2), round(z, 2))] = j5_lo

        print(f'  ✅ 预计算完成  {len(table)} 项  耗时 {_time.time()-_t0:.1f}s')
        return table, r_values, z_values
  
    def _evaluate_B_reachability(self, B_world):
        """评估 B 点主躺平可达性（不用 ROS，纯数学）
           返回 (main_j5_min, main_ok)
        """
        q_current = self.bridge.get_q_enc_5()
        x_B, y_B, z_B = B_world
        r_B = math.sqrt(x_B**2 + y_B**2)

        print(f'  🔍 [B 点评估] r={r_B*1000:.1f}mm  z={z_B*1000:.1f}mm')
        print(f'  🔍 [B 点评估] 方位角 j1_target = {math.degrees(math.atan2(y_B, x_B)):+.1f}°')

        # ===== 主躺平：二分法扫 j5 最远可达 =====
        j1_deg_here = math.degrees(q_current[0]) if q_current is not None else 0.0
        seed_j2_here = math.degrees(q_current[1]) if q_current is not None else 30.0
        seed_j3_here = math.degrees(q_current[2]) if q_current is not None else 0.0

        def _check_reach_eval(j5_deg):
            j2_t, j3_t, err_t = self.bridge.planar_ik_j5_fixed(
                r_B, z_B, j5_deg,
                j1_deg=j1_deg_here, use_offline=True,
                seed_j2=seed_j2_here, seed_j3=seed_j3_here,
                seed_range=8.0)
            if j2_t is None:
                return (j2_t, j3_t, err_t, False)
            ok = (err_t < 3.0
                  and 0.0 <= j2_t <= 90.0
                  and -89.0 <= j3_t <= 89.0)
            return (j2_t, j3_t, err_t, ok)

        # 先测目标（-210°）是否可达
        j2_t, j3_t, err_t, ok_target = _check_reach_eval(-210.0)
        if ok_target:
            j5_min_reachable = -210.0
        else:
            # 二分搜索边界（-30° 到 -210°）
            j5_lo, j5_hi = -30.0, -210.0
            for _ in range(9):
                j5_mid = (j5_lo + j5_hi) / 2.0
                _, _, _, ok_mid = _check_reach_eval(j5_mid)
                if ok_mid:
                    j5_lo = j5_mid
                else:
                    j5_hi = j5_mid
            j5_min_reachable = j5_lo

        main_ok = (j5_min_reachable <= -90.0)

        return j5_min_reachable, main_ok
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

       
        # ★ 评估 B 点可达性（弹窗提示）
        self._log('🔍 评估 B 点可达性 ...')
        QApplication.processEvents()
        try:
            j5_min, main_ok = self._evaluate_B_reachability(B)
            self._log(f'  主躺平最远 j5={j5_min:.1f}°  '
                      f'{"✅ ≤ -90° 可达" if main_ok else "❌ 达不到 -90°"}')

            # 弹窗
            msg = f'B 点位置：\n'
            msg += f'  ({B[0]*1000:+.1f}, {B[1]*1000:+.1f}, {B[2]*1000:+.1f}) mm\n'
            msg += f'  水平 r = {math.sqrt(B[0]**2+B[1]**2)*1000:.1f}mm\n\n'
            msg += f'【主躺平】\n'
            msg += f'  j5 最远可达：{j5_min:.1f}°\n'
            if main_ok:
                msg += f'  ✅ ≤ -90° 可达（主躺平成功）\n'
                icon_type = QMessageBox.Information
            else:
                msg += f'  ❌ 达不到 -90°（主躺平会失败）\n'
                icon_type = QMessageBox.Warning

            box = QMessageBox(icon_type, 'B 点可达性评估', msg, QMessageBox.Ok)
            box.exec_()

            # 记录到属性（后续可用来调整策略）
            self._B_reachability = {
                'main_j5_min': j5_min,
                'main_ok': main_ok,
            }
        except Exception as e:
            self._log(f'  ⚠️ 可达性评估失败: {e}')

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
             'j5_target': -210.0,
             'angle': LAY_DOWN_ANGLE_DEG, 'yaw': LAY_DOWN_YAW_DEG,
             'waypoints': LAY_DOWN_NUM_WAYPOINTS},
            {'desc': '8. 躺平反向回退', 'type': 'lay_down_reverse'},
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
            # ★ 单步暂停后 q_cur 可能过时，执行前重读实时值
            if not self.bridge.preview_mode:
                q_latest = self.bridge.get_q_enc_5()
                if q_latest is not None:
                    dev_tilt = max(abs(math.degrees(q_latest[i] - q_cur[i])) for i in range(5))
                    if dev_tilt > 0.2:
                        print(f'  ℹ️ {step["desc"]}: q_cur 过时 {dev_tilt:.2f}°，用实时值')
                        q_cur = list(q_latest)
            return self.bridge.cartesian_rotate_step(
                q_cur, step['angle'], yaw_deg=0.0,
                j4_tol=CART_J4_TOL, label=step['desc'])
        elif t == 'lay_down':
            # ★ 执行前重读实时值（单步暂停后 q_cur 可能过时）
            if not self.bridge.preview_mode:
                q_latest = self.bridge.get_q_enc_5()
                if q_latest is not None:
                    dev = max(abs(math.degrees(q_latest[i] - q_cur[i])) for i in range(5))
                    if dev > 0.3:
                        print(f'  ℹ️ {step["desc"]}: q_cur 过时 {dev:.2f}°，用实时值')
                        q_cur = list(q_latest)

            ok_main, q_after = self.bridge.lay_down_tip_fixed(
                q_cur,
                j5_target_deg=step.get('j5_target', -210.0),
                j4_target=0.0,
                label=step['desc'] + '-主躺平',
                vel=OFFLINE_STEP_VEL)

            if ok_main and q_after is not None:
                j5_planned_deg = math.degrees(q_after[4])
                print(f'  📊 主躺平规划终点 j5={j5_planned_deg:.2f}°')
                if j5_planned_deg <= -90.0:
                    print(f'  ✅ 主躺平成功（j5={j5_planned_deg:.1f}° ≤ -90°）')
                else:
                    print(f'  ⚠️ 主躺平只到 j5={j5_planned_deg:.1f}°（需 ≤ -90° 才算成功）')
            else:
                q_now_lay = self.bridge.get_q_enc_5()
                if q_now_lay is not None:
                    j5_planned_deg = math.degrees(q_now_lay[4])
                    print(f'  ⚠️ 主躺平未成功，当前实际 j5={j5_planned_deg:.1f}°')
                else:
                    j5_planned_deg = math.degrees(q_cur[4])
                    print(f'  ⚠️ 主躺平未成功，无法读实际，用 q_cur j5={j5_planned_deg:.1f}°')

            return ok_main, q_after
        elif t == 'lay_down_reverse':
            return self.bridge.lay_down_reverse(
                q_cur, label=step['desc'], vel=OFFLINE_STEP_VEL)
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
