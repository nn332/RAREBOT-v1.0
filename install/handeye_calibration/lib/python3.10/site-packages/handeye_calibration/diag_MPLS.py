#!/usr/bin/env python3
"""手眼调参 + 纯离线表运动（IMU 仅记录，不参与控制）
   USE_IMU_FEEDBACK = True  → 原融合模式（IMU 实时反馈）
   USE_IMU_FEEDBACK = False → 纯离线表模式（IMU 仅记录）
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
import subprocess

import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import JointState, Imu
from moveit_msgs.srv import (GetPositionFK, GetPositionIK,
                              GetMotionPlan, ApplyPlanningScene)
from moveit_msgs.msg import (Constraints, JointConstraint,
                              MotionPlanRequest, WorkspaceParameters,
                              PlanningScene)
from moveit_msgs.action import ExecuteTrajectory
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped, Quaternion

from PyQt5.QtWidgets import (
    QMainWindow, QWidget, QLabel, QPushButton,
    QDoubleSpinBox, QVBoxLayout, QHBoxLayout, QGridLayout,
    QGroupBox, QMessageBox, QTextEdit,
    QCheckBox, QInputDialog, QLineEdit,
    QScrollArea, QSizePolicy,
)
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QImage, QPixmap

from PIL import Image, ImageDraw, ImageFont


# ============================================================
# 常量
# ============================================================
K = np.array([
    [736.071693, 0.0,        621.892771],
    [0.0,        739.307270, 369.468977],
    [0.0,        0.0,        1.0       ],
], dtype=np.float64)
DIST = np.array([0.13402329, -0.26260393, -0.00192636,
                 -0.00291790, 0.11255204], dtype=np.float64)

TOOL_T = np.array([-0.011790, -0.011140, -0.955610])
JOINT_NAMES = ['j1', 'j2', 'j3', 'j4', 'j5']
JOINT_ALL = JOINT_NAMES + ['j6']
GROUP_NAME = 'arm'
BASE_FRAME = 'base_link'

OBJ_W_MM = 900.0
OBJ_L_MM = 450.0
CORNER_LIFT_MM = 20.0

IMU_SIGN = -1.0
IMU_TIMEOUT_SEC = 3.0
IMU_FILTER_ALPHA = 0.15

# ===== 关键开关：IMU 是否参与控制 =====
#   True  → 原融合模式（IMU 实时反馈）
#   False → 纯离线表模式（IMU 仅记录）
USE_IMU_FEEDBACK = False

# 离线表一步到位 + IMU 检验（保留用于兼容/诊断）
OFFLINE_STEP_VEL = 0.12
OFFLINE_PREDICT_ITERS = 3

# ===== 运动参数 =====
FUSION_COARSE_MARGIN_MM = 8.0     # 粗定位沿起点→目标方向缩进的余量
FUSION_COARSE_VEL = 0.12          # 粗定位速度
FUSION_FINE_VEL = 0.04            # 精定位速度
FUSION_FINE_TOL_MM = 2.0          # 精定位收敛阈值
FUSION_FINE_MAX_ITER = 3          # 精定位后最大微调次数
FUSION_SMALL_MOVE_MM = 20.0       # 起点到目标 < 此值走小范围模式
FUSION_SMALL_VEL = 0.03           # 小范围模式速度
FUSION_IMU_SETTLE_S = 0.5         # 段间 settle
FUSION_IMU_WINDOW_S = 0.5         # 段间 IMU 平均窗口（仅记录时用）

# 兼容：原事后补偿参数
COMP_TRIGGER_MM = 10.0
COMP_TRIGGER_DEG = 0.5
MAX_COMP_ITERS = 6
COMP_TOL_MM = 3.0
COMP_SETTLE_SEC = 2.0
COMP_IMU_DUR = 0.5
COMP_VEL = 0.06
EARLY_STOP_MIN_IMPROVE_MM = 0.5
EARLY_STOP_N_TIMES = 2

DEFAULT_CAM = {
    'x': 120.9, 'y': 200.0, 'z': -190.0,
    'pitch': 31.47, 'yaw': 4.20, 'roll': 5.61,
}

PARAM_FILE = os.path.expanduser('~/ros2_ws/handeye_tune_params.json')
IMU_CAL_FILE = os.path.expanduser('~/ros2_ws/imu_cal_rt.json')
OFFLINE_MODEL_FILE = os.path.expanduser('~/ros2_ws/j2_phys_model_v3.json')


# ============================================================
# 离线表
# ============================================================
_OFFLINE_COEF = None


def load_offline_model():
    global _OFFLINE_COEF
    if not os.path.exists(OFFLINE_MODEL_FILE):
        print(f'❌ 找不到离线表 {OFFLINE_MODEL_FILE}')
        print(f'   请先跑 fit_offline_v3.py 生成模型')
        return None
    try:
        m = json.load(open(OFFLINE_MODEL_FILE))

        # 兼容 v2 / v3：resid_std/loo_mean 在 v3 里没单独存，
        # 用 cv 里的数值代替，仅用于显示
        resid_std = m.get('resid_std')
        if resid_std is None:
            cv = m.get('cv', {})
            tpr = cv.get('tri_plus_rbf') or cv.get('pure_tri')
            if tpr:
                resid_std = tpr.get('cv_mean', 0.0)
            else:
                resid_std = 0.0
        loo_mean = m.get('loo_mean')
        if loo_mean is None:
            cv = m.get('cv', {})
            tpr = cv.get('tri_plus_rbf') or cv.get('pure_tri')
            if tpr:
                loo_mean = tpr.get('cv_mean', 0.0)
            else:
                loo_mean = 0.0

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

        # ★ 预转换 RBF 参数为 np.array，避免每次调用 offline_j2_phys 时重复转换
        _OFFLINE_COEF['rbf_centers'] = None
        _OFFLINE_COEF['rbf_beta'] = None
        _OFFLINE_COEF['rbf_eps'] = None
        if _OFFLINE_COEF['use_rbf'] and _OFFLINE_COEF['rbf']:
            rbf = _OFFLINE_COEF['rbf']
            _OFFLINE_COEF['rbf_centers'] = np.asarray(
                rbf['centers'], dtype=np.float64)
            _OFFLINE_COEF['rbf_beta'] = np.asarray(
                rbf['beta'], dtype=np.float64)
            _OFFLINE_COEF['rbf_eps'] = float(rbf['epsilon'])

        print(f'✅ 离线表加载: {OFFLINE_MODEL_FILE}')
        print(f'   版本 {_OFFLINE_COEF["version"]}  '
              f'样本 {_OFFLINE_COEF["n_samples"]}')
        print(f'   CV/resid {_OFFLINE_COEF["resid_std"]:.4f}°')
        if _OFFLINE_COEF['use_rbf']:
            rbf = _OFFLINE_COEF['rbf']
            print(f'   ★ RBF 残差: 中心 {rbf["n_centers"]}  '
                  f'eps {rbf["epsilon"]:.1f}  '
                  f'ridge {rbf["ridge"]:.3f}')
        else:
            print(f'   ⚠️ 未启用 RBF（纯三角函数）')
        print(f'   j1_range {_OFFLINE_COEF["j1_range"]}')
        print(f'   j2_range {_OFFLINE_COEF["j2_range"]}')
        print(f'   j3_range {_OFFLINE_COEF["j3_range"]}')
        return _OFFLINE_COEF
    except Exception as e:
        print(f'❌ 加载离线表失败: {e}')
        return None

def offline_j2_phys(j1_deg, j2_enc_deg, j3_deg, load=1.0):
    """离线表预测 j2_phys = j2_enc + Δj2
    支持 v2（纯三角函数）和 v3（三角函数 + RBF 残差）"""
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

    # 负载项（v2/v3 都有）
    if (_OFFLINE_COEF.get('use_load')
            and load != 1.0
            and _OFFLINE_COEF.get('coef_load')):
        delta += math.sin(j2r) * float(_OFFLINE_COEF['coef_load'][0])

    # ★ RBF 残差（v3 新增）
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
# 中文字体
# ============================================================
_FONT_CACHE = {}

def find_cn_font(verbose=False):
    if 'path' in _FONT_CACHE:
        return _FONT_CACHE['path']
    candidates = [
        '/usr/share/fonts/truetype/wqy/wqy-microhei.ttc',
        '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc',
        '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
        '/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf',
    ]
    try:
        out = subprocess.check_output(
            ['fc-list', ':lang=zh', 'file'],
            stderr=subprocess.DEVNULL, timeout=3).decode()
        for line in out.splitlines():
            p = line.split(':')[0].strip()
            if p and p not in candidates:
                candidates.append(p)
    except Exception:
        pass
    for p in candidates:
        if not os.path.exists(p):
            continue
        try:
            font = ImageFont.truetype(p, 18)
            test_img = Image.new('L', (200, 40), 0)
            ImageDraw.Draw(test_img).text((5, 5), '测试中文',
                                           font=font, fill=255)
            if 100 < np.array(test_img).sum() / 255 < 7200:
                _FONT_CACHE['path'] = p
                if verbose:
                    print(f'[字体] 使用 {p}')
                return p
        except Exception:
            continue
    _FONT_CACHE['path'] = None
    if verbose:
        print('[字体] 无中文字体，将使用英文')
    return None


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


def R_to_quat(R):
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s; x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s; z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s; x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s; z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s; x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s; z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s; x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s; z = 0.25 * s
    return Quaternion(x=x, y=y, z=z, w=w)


def make_T_base_cam(params):
    x, y, z = params['x'], params['y'], params['z']
    p = math.radians(params['pitch'])
    yw = math.radians(params['yaw'])
    r = math.radians(params['roll'])
    z_cam = np.array([math.cos(p) * math.cos(yw),
                      math.cos(p) * math.sin(yw),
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


def T_to_params(T):
    x = float(T[0, 3]) * 1000
    y = float(T[1, 3]) * 1000
    z = float(T[2, 3]) * 1000
    R = np.array(T[:3, :3], dtype=np.float64)
    z_cam = R[:, 2] / np.linalg.norm(R[:, 2])
    pitch = math.degrees(math.atan2(
        -z_cam[2], math.sqrt(z_cam[0]**2 + z_cam[1]**2)))
    yaw = math.degrees(math.atan2(z_cam[1], z_cam[0]))
    up = np.array([0.0, 0.0, 1.0])
    x0 = np.cross(z_cam, up)
    if np.linalg.norm(x0) < 0.1:
        up = np.array([1.0, 0.0, 0.0])
        x0 = np.cross(z_cam, up)
    x0 /= np.linalg.norm(x0)
    y0 = np.cross(z_cam, x0)
    y0 /= np.linalg.norm(y0)
    R_noroll = np.column_stack([x0, y0, z_cam])
    R_delta = R_noroll.T @ R
    roll = math.degrees(math.atan2(R_delta[1, 0], R_delta[0, 0]))
    return {
        'x': x, 'y': y, 'z': z,
        'pitch': pitch, 'yaw': yaw, 'roll': roll,
    }


# ============================================================
# ROS 桥
# ============================================================
class ROSBridge:
    def __init__(self):
        rclpy.init()
        self.node = Node('handeye_tuner')

        self.sub_group = MutuallyExclusiveCallbackGroup()
        self.svc_group = MutuallyExclusiveCallbackGroup()

        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.latest_joints = None
        self.imu_msg = None
        self.imu_filtered = None
        self.imu_raw = None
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
        self.apply_scene_client = self.node.create_client(
            ApplyPlanningScene, '/apply_planning_scene',
            callback_group=self.svc_group)
        self.exec_client = ActionClient(
            self.node, ExecuteTrajectory, '/execute_trajectory')

        for name, cli in [('FK', self.fk_client),
                          ('IK', self.ik_client),
                          ('Plan', self.plan_client)]:
            if not cli.wait_for_service(timeout_sec=10.0):
                raise RuntimeError(f'{name} 不可用')
        if not self.exec_client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('/execute_trajectory 不可用')

        self._apply_scene_available = self.apply_scene_client.wait_for_service(
            timeout_sec=3.0)
        if self._apply_scene_available:
            print('✅ /apply_planning_scene 可用')
        else:
            print('⚠️ /apply_planning_scene 不可用（RViz 同步按钮无效）')

        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(self.node)
        self._running = True
        self._spin_thread = threading.Thread(
            target=self._spin_loop, daemon=True)
        self._spin_thread.start()

        t0 = time.time()
        while self.latest_joints is None and time.time() - t0 < 5.0:
            QApplication.processEvents()
            time.sleep(0.05)
        if self.latest_joints is None:
            raise RuntimeError('/joint_states 未就绪')

    def _spin_loop(self):
        while self._running and rclpy.ok():
            try:
                self.executor.spin_once(timeout_sec=0.02)
            except Exception:
                break

    def _joint_cb(self, msg):
        self.latest_joints = msg

    def _imu_cb(self, msg):
        self.imu_msg = msg
        q = msg.orientation
        sp = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
        pd = math.degrees(math.asin(sp))
        self.imu_raw = pd
        if self.imu_filtered is None:
            self.imu_filtered = pd
        else:
            self.imu_filtered = ((1 - IMU_FILTER_ALPHA) * self.imu_filtered
                                  + IMU_FILTER_ALPHA * pd)
        self.last_imu = time.time()

    def is_imu_alive(self):
        return (self.imu_filtered is not None
                and (time.time() - self.last_imu) < IMU_TIMEOUT_SEC)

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

    def settle(self, dur):
        t0 = time.time()
        while time.time() - t0 < dur:
            QApplication.processEvents()
            time.sleep(0.02)

    def get_imu_pitch_avg(self, dur=0.5):
        vals = []
        t0 = time.time()
        while time.time() - t0 < dur:
            QApplication.processEvents()
            time.sleep(0.01)
            if self.imu_filtered is not None:
                vals.append(self.imu_filtered)
        if not vals:
            return None, None
        return float(np.mean(vals)), float(np.std(vals))

    def _wait_future(self, fut, timeout=10.0):
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            QApplication.processEvents()
            time.sleep(0.01)
        return fut.done()

    def fk_link6(self, q_5):
        q6 = list(q_5) + [0.0]
        req = GetPositionFK.Request()
        req.header.frame_id = BASE_FRAME
        req.fk_link_names = ['link6']
        req.robot_state.joint_state.name = JOINT_ALL
        req.robot_state.joint_state.position = q6
        fut = self.fk_client.call_async(req)
        if not self._wait_future(fut, 3.0):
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

    def tip_urdf(self, q_5):
        res = self.fk_link6(q_5)
        if res is None:
            return None
        R6, p6 = res
        return R6 @ TOOL_T + p6

    def tip_offline(self, q_5):
        """离线表预测 j2_phys 后 FK 算物理末端"""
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

    def tip_realtime(self, q_5, imu_dur=COMP_IMU_DUR):
        """仅用于诊断，主流程不调用"""
        if self.imu_zero is None:
            return None
        imu_avg, _ = self.get_imu_pitch_avg(imu_dur)
        if imu_avg is None:
            return None
        j2_phys = self.zero_phys + IMU_SIGN * (imu_avg - self.imu_zero)
        q = list(q_5)
        q[1] = math.radians(j2_phys)
        res = self.fk_link6(q)
        if res is None:
            return None
        R6, p6 = res
        return R6 @ TOOL_T + p6

    def tip_realtime_fresh(self, imu_dur=COMP_IMU_DUR):
        """仅用于诊断/记录，主流程不调用"""
        if self.imu_zero is None:
            return None
        imu_avg, _ = self.get_imu_pitch_avg(imu_dur)
        if imu_avg is None:
            return None
        j2_phys = self.zero_phys + IMU_SIGN * (imu_avg - self.imu_zero)
        q_5 = self.get_q_enc_5()
        if q_5 is None:
            return None
        q = list(q_5)
        q[1] = math.radians(j2_phys)
        res = self.fk_link6(q)
        if res is None:
            return None
        R6, p6 = res
        return R6 @ TOOL_T + p6

    def get_j2_phys_imu(self, q_5, imu_dur=COMP_IMU_DUR):
        """仅用于记录，主流程不参与控制"""
        if self.imu_zero is None:
            return None
        imu_avg, _ = self.get_imu_pitch_avg(imu_dur)
        if imu_avg is None:
            return None
        return self.zero_phys + IMU_SIGN * (imu_avg - self.imu_zero)

    def solve_ik(self, pose_stamped, q_seed_5):
        req = GetPositionIK.Request()
        req.ik_request.group_name = GROUP_NAME
        req.ik_request.robot_state.joint_state.name = JOINT_ALL
        req.ik_request.robot_state.joint_state.position = (
            list(q_seed_5) + [0.0])
        req.ik_request.pose_stamped = pose_stamped
        req.ik_request.avoid_collisions = False
        req.ik_request.timeout.sec = 2
        fut = self.ik_client.call_async(req)
        if not self._wait_future(fut, 4.0):
            return None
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

    def plan_traj(self, q_target_5, vel=0.10, acc=0.10, timeout=15.0):
        req = GetMotionPlan.Request()
        mpr = MotionPlanRequest()
        mpr.group_name = GROUP_NAME
        mpr.num_planning_attempts = 10
        mpr.allowed_planning_time = 10.0
        mpr.max_velocity_scaling_factor = vel
        mpr.max_acceleration_scaling_factor = acc
        ws = WorkspaceParameters()
        ws.min_corner.x = -3.0
        ws.min_corner.y = -3.0
        ws.min_corner.z = -3.0
        ws.max_corner.x = 3.0
        ws.max_corner.y = 3.0
        ws.max_corner.z = 3.0
        mpr.workspace_parameters = ws
        jcs = []
        for name, pos in zip(JOINT_ALL, list(q_target_5) + [0.0]):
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
        fut = self.plan_client.call_async(req)
        if not self._wait_future(fut, timeout):
            return None
        r = fut.result()
        if r is None or r.motion_plan_response.error_code.val != 1:
            return None
        traj = r.motion_plan_response.trajectory
        if len(traj.joint_trajectory.points) < 2:
            return None
        return traj

    def execute_traj_blocking(self, traj, timeout=90.0):
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = traj
        send_fut = self.exec_client.send_goal_async(goal)
        if not self._wait_future(send_fut, 10.0):
            return False
        gh = send_fut.result()
        if gh is None or not gh.accepted:
            return False
        res_fut = gh.get_result_async()
        if not self._wait_future(res_fut, timeout):
            return False
        rw = res_fut.result()
        return rw.result.error_code.val == 1

    def plan_to_encoder(self, p_target_m, q_seed_5, vel=0.10, acc=0.10):
        R6, _ = self.fk_link6(q_seed_5)
        if R6 is None:
            return None
        quat = R_to_quat(R6)
        pose = PoseStamped()
        pose.header.frame_id = BASE_FRAME
        pose.pose.position.x = float(p_target_m[0])
        pose.pose.position.y = float(p_target_m[1])
        pose.pose.position.z = float(p_target_m[2])
        pose.pose.orientation = quat
        q_ik = self.solve_ik(pose, q_seed_5)
        if q_ik is None:
            return None
        return self.plan_traj(q_ik, vel=vel, acc=acc)

    def sync_planning_scene_to_current(self):
        if not self._apply_scene_available:
            return False, 'apply_planning_scene 服务不可用'
        q_5 = self.get_q_enc_5()
        if q_5 is None:
            return False, '无 joint_states'
        req = ApplyPlanningScene.Request()
        scene = PlanningScene()
        scene.is_diff = True
        js = JointState()
        js.name = list(JOINT_ALL)
        js.position = list(q_5) + [0.0]
        scene.robot_state.joint_state = js
        scene.robot_state.is_diff = True
        req.scene = scene
        fut = self.apply_scene_client.call_async(req)
        if not self._wait_future(fut, 3.0):
            return False, '调用超时'
        r = fut.result()
        if r is None:
            return False, '无响应'
        return bool(r.success), ('成功' if r.success else 'MoveIt 拒绝')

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
# 相机控件
# ============================================================
class CameraWidget(QLabel):
    points_changed = pyqtSignal(list)
    fifth_changed = pyqtSignal(object)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(640, 360)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setStyleSheet('background:#000;')
        self.points = []
        self.fifth_point = None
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
            cv2.putText(disp, str(i + 1), (int(x) + 10, int(y) - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        if len(self.points) == 4:
            cv2.polylines(disp, [np.array(self.points, np.int32)],
                          True, (0, 255, 0), 2)
        if self.fifth_point is not None:
            fx, fy = self.fifth_point
            cv2.circle(disp, (int(fx), int(fy)), 9, (255, 0, 255), -1)
            cv2.circle(disp, (int(fx), int(fy)), 11, (255, 255, 255), 2)
            cv2.putText(disp, "P5", (int(fx) + 15, int(fy) - 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 255), 2)
        if self.mode == 'fifth':
            cv2.putText(disp,
                        'CLICK ON PLATE TO PICK POINT 5',
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                        0.8, (255, 0, 255), 2)

        lw, lh = self.width(), self.height()
        sc = min(lw / w, lh / h)
        nw, nh = int(w * sc), int(h * sc)
        resized = cv2.resize(disp, (nw, nh))
        rgb = np.ascontiguousarray(cv2.cvtColor(resized,
                                                 cv2.COLOR_BGR2RGB))
        qi = QImage(rgb.data, nw, nh, 3 * nw,
                    QImage.Format_RGB888).copy()
        self.setPixmap(QPixmap.fromImage(qi))
        self._scale = sc
        self._offset = ((lw - nw) // 2, (lh - nh) // 2)

    def mousePressEvent(self, e):
        if self.frame is None:
            return
        if e.button() == Qt.LeftButton:
            ox = (e.pos().x() - self._offset[0]) / self._scale
            oy = (e.pos().y() - self._offset[1]) / self._scale
            h, w = self.frame.shape[:2]
            if not (0 <= ox < w and 0 <= oy < h):
                return
            if self.mode == 'fifth':
                self.fifth_point = (ox, oy)
                self._render()
                self.fifth_changed.emit(self.fifth_point)
                self.mode = 'corners'
            else:
                if len(self.points) < 4:
                    self.points.append((ox, oy))
                else:
                    self.points = [(ox, oy)]
                self._render()
                self.points_changed.emit(self.points)
        elif e.button() == Qt.RightButton:
            if self.mode == 'fifth':
                self.fifth_point = None
                self._render()
                self.fifth_changed.emit(None)
            else:
                if self.points:
                    self.points.pop()
                self._render()
                self.points_changed.emit(self.points)

    def clear_all(self):
        self.points = []
        self.fifth_point = None
        self.mode = 'corners'
        self._render()
        self.points_changed.emit(self.points)
        self.fifth_changed.emit(None)


# ============================================================
# 主窗口
# ============================================================
class MainWindow(QMainWindow):
    def __init__(self, bridge):
        super().__init__()
        self.bridge = bridge
        self.cam_params = dict(DEFAULT_CAM)
        self.corners_mm = None
        self.fifth_target_mm = None
        self.fifth_point_px = None
        self._T_cam_obj = None
        self._stop_flag = False
        self._imu_calibrated = False
        self._imu_sample = None
        self._results = [None, None, None, None, None]
        self._load_params()
        self._build_ui()
        self._start_timer()

    def _load_params(self):
        if os.path.exists(PARAM_FILE):
            try:
                d = json.load(open(PARAM_FILE))
                if 'params' in d:
                    self.cam_params.update(d['params'])
            except Exception:
                pass

    def _build_ui(self):
        mode_str = 'IMU融合' if USE_IMU_FEEDBACK else '纯离线表'
        self.setWindowTitle(
            f'手眼调参 · {mode_str}（粗定位→精定位→微调）')
        self.resize(1270, 950)

        central = QWidget()
        h = QHBoxLayout(central)
        h.setContentsMargins(4, 4, 4, 4)
        h.setSpacing(4)

        # 左侧
        left = QVBoxLayout()
        left.setContentsMargins(0, 0, 0, 0)
        left.setSpacing(3)

        self.cam_widget = CameraWidget()
        self.cam_widget.points_changed.connect(self._on_points_changed)
        self.cam_widget.fifth_changed.connect(self._on_fifth_changed)
        left.addWidget(self.cam_widget, stretch=1)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(4)
        btn_clear = QPushButton('清空全部')
        btn_clear.clicked.connect(self._on_clear_points)
        btn_row.addWidget(btn_clear)
        btn_save_frame = QPushButton('保存帧')
        btn_save_frame.clicked.connect(self._on_save_frame)
        btn_row.addWidget(btn_save_frame)
        self.btn_pick_fifth = QPushButton('🎯 点选第5点')
        self.btn_pick_fifth.setStyleSheet(
            'background:#ffe4e1; font-weight:bold;')
        self.btn_pick_fifth.clicked.connect(self._on_click_pick_fifth)
        btn_row.addWidget(self.btn_pick_fifth)
        btn_clear_fifth = QPushButton('❌ 清第5点')
        btn_clear_fifth.clicked.connect(self._on_clear_fifth)
        btn_row.addWidget(btn_clear_fifth)
        btn_row.addStretch()
        left.addLayout(btn_row)

        self.pts_display = QTextEdit()
        self.pts_display.setReadOnly(True)
        self.pts_display.setStyleSheet(
            'font-family:monospace; font-size:9pt;'
            'background:#111; color:#ddd;')
        self.pts_display.setMaximumHeight(150)
        self.pts_display.setPlainText(
            '点选 4 点后自动显示反推坐标\n'
            '可点"🎯 点选第5点"在平板上任意选一个测试点')
        left.addWidget(self.pts_display)

        h.addLayout(left, stretch=5)

        # 右侧
        right_scroll = QScrollArea()
        right_scroll.setWidgetResizable(True)
        right_scroll.setHorizontalScrollBarPolicy(
            Qt.ScrollBarAlwaysOff)
        right_scroll.setStyleSheet('QScrollArea { border: none; }')

        right_inner = QWidget()
        right = QVBoxLayout(right_inner)
        right.setContentsMargins(0, 0, 0, 0)
        right.setSpacing(4)

        grp_off = QGroupBox('离线表')
        l_off = QVBoxLayout()
        l_off.setSpacing(2)
        self.offline_status_label = QLabel('（加载中...）')
        self.offline_status_label.setStyleSheet(
            'font-family:monospace; font-size:9pt; color:#555;')
        self.offline_status_label.setWordWrap(True)
        l_off.addWidget(self.offline_status_label)
        grp_off.setLayout(l_off)
        right.addWidget(grp_off)

        grp_imu = QGroupBox('IMU 零位标定（仅用于记录，不参与控制）')
        l_imu = QVBoxLayout()
        l_imu.setSpacing(3)

        self.imu_status_label = QLabel(
            '🔴 未标定 — 点"采样"后填物理 j2 角度（仅记录用）')
        self.imu_status_label.setStyleSheet(
            'font-size:9pt; color:#c00; font-weight:bold;')
        self.imu_status_label.setWordWrap(True)
        l_imu.addWidget(self.imu_status_label)

        self.imu_readout_label = QLabel('j1=---  j2=---  j3=---')
        self.imu_readout_label.setStyleSheet(
            'font-family:monospace; font-size:9pt; color:#555;')
        l_imu.addWidget(self.imu_readout_label)

        self.imu_imu_label = QLabel('imu=---  std=---')
        self.imu_imu_label.setStyleSheet(
            'font-family:monospace; font-size:9pt; color:#555;')
        l_imu.addWidget(self.imu_imu_label)

        row_phys = QHBoxLayout()
        row_phys.setSpacing(4)
        row_phys.addWidget(QLabel('物理 j2:'))
        self.phys_j2_edit = QLineEdit('0.000')
        self.phys_j2_edit.setMaximumWidth(80)
        self.phys_j2_edit.setStyleSheet(
            'font-family:monospace; font-size:11pt;')
        self.phys_j2_edit.setToolTip(
            '大臂竖直 → 0\n'
            '大臂向下 3° → 3\n'
            '大臂仰 2° → -2')
        row_phys.addWidget(self.phys_j2_edit)
        row_phys.addWidget(QLabel('°'))
        row_phys.addStretch()
        l_imu.addLayout(row_phys)

        row_imu_btn = QHBoxLayout()
        row_imu_btn.setSpacing(4)
        self.btn_imu_sample = QPushButton('📡 采样')
        self.btn_imu_sample.clicked.connect(self._on_imu_sample)
        row_imu_btn.addWidget(self.btn_imu_sample)
        self.btn_imu_confirm = QPushButton('✅ 确认')
        self.btn_imu_confirm.clicked.connect(self._on_imu_confirm)
        self.btn_imu_confirm.setEnabled(False)
        row_imu_btn.addWidget(self.btn_imu_confirm)
        l_imu.addLayout(row_imu_btn)

        grp_imu.setLayout(l_imu)
        right.addWidget(grp_imu)

        grp = QGroupBox('相机参数')
        gl = QGridLayout()
        gl.setSpacing(2)
        gl.setContentsMargins(4, 4, 4, 4)
        self.spinboxes = {}
        defs = [
            ('x',     'X (mm)',   -300, 400, 0.5),
            ('y',     'Y (mm)',   -300, 400, 0.5),
            ('z',     'Z (mm)',   -500, 300, 0.5),
            ('pitch', 'Pitch (°)', -90, 90, 0.5),
            ('yaw',   'Yaw (°)',  -180, 180, 0.5),
            ('roll',  'Roll (°)',  -45, 45, 0.5),
        ]
        for i, (k, lb, lo, hi, st) in enumerate(defs):
            row = i // 2
            col = (i % 2) * 2
            gl.addWidget(QLabel(lb), row, col)
            sb = QDoubleSpinBox()
            sb.setRange(lo, hi)
            sb.setSingleStep(st)
            sb.setDecimals(2)
            sb.setValue(self.cam_params[k])
            sb.setMaximumWidth(80)
            sb.setStyleSheet('font-size:10pt;')
            sb.valueChanged.connect(
                lambda v, k=k: self._on_param_changed(k, v))
            gl.addWidget(sb, row, col + 1)
            self.spinboxes[k] = sb
        grp.setLayout(gl)
        right.addWidget(grp)

        grp_mat = QGroupBox('当前 T_BASE_CAM')
        l_mat = QVBoxLayout()
        l_mat.setContentsMargins(4, 4, 4, 4)
        self.mat_display = QTextEdit()
        self.mat_display.setReadOnly(True)
        self.mat_display.setStyleSheet(
            'font-family:monospace; font-size:8pt;'
            'background:#f4f4f4; color:#333;')
        self.mat_display.setMaximumHeight(70)
        l_mat.addWidget(self.mat_display)
        grp_mat.setLayout(l_mat)
        right.addWidget(grp_mat)

        grp3 = QGroupBox(f'运动验证（{mode_str}）')
        l3 = QVBoxLayout()
        l3.setSpacing(4)

        info_label = QLabel(
            f'大范围：粗定位(离线表,缩进{FUSION_COARSE_MARGIN_MM}mm) → '
            f'精定位(离线表) → 微调(≤{FUSION_FINE_MAX_ITER}次)\n'
            f'小范围(<{FUSION_SMALL_MOVE_MM}mm)：跳过粗定位，直接闭环\n'
            f'IMU：仅到位后记录 j2_phys 用于诊断')
        info_label.setStyleSheet('color:#666; font-size:8pt;')
        info_label.setWordWrap(True)
        l3.addWidget(info_label)

        row_pt = QHBoxLayout()
        row_pt.setSpacing(3)
        self.point_btns = []
        for i in range(4):
            btn = QPushButton(f'▶ 点{i+1}')
            btn.setStyleSheet('font-size:10pt;')
            btn.clicked.connect(
                lambda _, idx=i: self._on_run_one_point(idx))
            btn.setEnabled(False)
            row_pt.addWidget(btn)
            self.point_btns.append(btn)

        self.btn_point5 = QPushButton('▶ 点5')
        self.btn_point5.setStyleSheet(
            'font-size:10pt; background:#ffe4e1; font-weight:bold;')
        self.btn_point5.clicked.connect(
            lambda: self._on_run_one_point(4))
        self.btn_point5.setEnabled(False)
        row_pt.addWidget(self.btn_point5)
        self.point_btns.append(self.btn_point5)

        l3.addLayout(row_pt)

        row_run = QHBoxLayout()
        row_run.setSpacing(4)
        self.btn_start = QPushButton('🚀 依次执行全部')
        self.btn_start.clicked.connect(self._on_start_test)
        self.btn_start.setEnabled(False)
        row_run.addWidget(self.btn_start)
        self.btn_stop = QPushButton('⏹ 停止')
        self.btn_stop.clicked.connect(self._on_stop)
        self.btn_stop.setEnabled(False)
        row_run.addWidget(self.btn_stop)
        self.btn_sync_rviz = QPushButton('🔄 RViz同步')
        self.btn_sync_rviz.setStyleSheet('font-size:9pt;')
        self.btn_sync_rviz.setToolTip(
            '强制 MoveIt 内部 robot_state 同步到当前真实状态')
        self.btn_sync_rviz.clicked.connect(self._on_sync_rviz)
        row_run.addWidget(self.btn_sync_rviz)
        l3.addLayout(row_run)

        self.flip_compensation = QCheckBox(
            '⚠️ 反向补偿（仅诊断用，正常不勾！）')
        self.flip_compensation.setStyleSheet(
            'font-size:9pt; color:#c00;')
        l3.addWidget(self.flip_compensation)

        self.result_display = QTextEdit()
        self.result_display.setReadOnly(True)
        self.result_display.setStyleSheet(
            'font-family:monospace; font-size:9pt;'
            'background:#1a1a1a; color:#eee;')
        self.result_display.setMinimumHeight(200)
        self.result_display.setPlainText(
            f'模式：{mode_str}\n'
            f'  · 距离≥{FUSION_SMALL_MOVE_MM}mm → 粗定位→精定位→微调\n'
            f'  · 距离<{FUSION_SMALL_MOVE_MM}mm → 直接闭环\n'
            f'  · 精度阈值 {FUSION_FINE_TOL_MM}mm\n'
            f'  · IMU 只记录，不参与控制')
        l3.addWidget(self.result_display)

        grp3.setLayout(l3)
        right.addWidget(grp3)

        btn_row2 = QHBoxLayout()
        btn_row2.setSpacing(3)
        btn_save = QPushButton('💾 保存')
        btn_save.clicked.connect(self._on_save)
        btn_row2.addWidget(btn_save)
        btn_reset = QPushButton('🔄 重置参数')
        btn_reset.clicked.connect(self._on_reset)
        btn_row2.addWidget(btn_reset)
        btn_load = QPushButton('📂 载入矩阵')
        btn_load.clicked.connect(self._on_load_from_matrix)
        btn_row2.addWidget(btn_load)
        right.addLayout(btn_row2)

        right.addStretch()

        right_scroll.setWidget(right_inner)
        h.addWidget(right_scroll, stretch=4)

        self.setCentralWidget(central)
        if USE_IMU_FEEDBACK:
            self.statusBar().showMessage('🔴 请先完成 IMU 零位标定')
        else:
            self.statusBar().showMessage(
                '🟢 纯离线表模式（IMU 仅记录）——可开始点选')

        self._update_matrix_display()
        self._update_offline_label()

    def _update_offline_label(self):
        if _OFFLINE_COEF is None:
            self.offline_status_label.setText(
                '🔴 未加载离线表\n'
                f'   需 {OFFLINE_MODEL_FILE}')
            self.offline_status_label.setStyleSheet(
                'font-family:monospace; font-size:9pt; color:#c00;')
            return
        ver = _OFFLINE_COEF.get('version', '?')
        cv_val = _OFFLINE_COEF.get('resid_std', 0)
        rbf_flag = '＋RBF' if _OFFLINE_COEF.get('use_rbf') else ''
        self.offline_status_label.setText(
            f'🟢 {ver}{rbf_flag}  CV {cv_val:.4f}°  '
            f'n={_OFFLINE_COEF["n_samples"]}\n'
            f'   j1 {_OFFLINE_COEF["j1_range"]}  '
            f'j2 {_OFFLINE_COEF["j2_range"]}  '
            f'j3 {_OFFLINE_COEF["j3_range"]}')
        self.offline_status_label.setStyleSheet(
            'font-family:monospace; font-size:9pt; color:#080;')
    def _update_matrix_display(self):
        try:
            T = make_T_base_cam(self.cam_params)
            lines = []
            for row in T:
                lines.append(
                    f'[{row[0]: .4f} {row[1]: .4f} '
                    f'{row[2]: .4f} {row[3]: .4f}]')
            self.mat_display.setPlainText('\n'.join(lines))
        except Exception as e:
            self.mat_display.setPlainText(f'❌ {e}')

    def _start_timer(self):
        self.cap = cv2.VideoCapture(0)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

        self.timer = QTimer()
        self.timer.timeout.connect(self._on_tick)
        self.timer.start(50)

        self.recompute_timer = QTimer()
        self.recompute_timer.timeout.connect(self._recompute_targets)
        self.recompute_timer.start(300)

    def _on_tick(self):
        if self.cap.isOpened():
            ret, frame = self.cap.read()
            if ret:
                self.cam_widget.update_frame(frame)
        q = self.bridge.get_q_enc_5()
        if q is not None:
            joint_str = '  '.join(
                f'j{i+1}={math.degrees(q[i]):+6.1f}'
                for i in range(5))
            if not self._stop_flag:
                self.statusBar().showMessage(
                    f'当前关节 | {joint_str}')

    # ---------------- IMU 标定（仅记录用） ----------------
    def _on_imu_sample(self):
        self.statusBar().showMessage('📡 采样中（仅记录用）...')
        self.btn_imu_sample.setEnabled(False)
        QApplication.processEvents()

        try:
            self.bridge.settle(1.5)
            imu_avg, imu_std = self.bridge.get_imu_pitch_avg(1.5)
            q = self.bridge.get_q_enc_5()
        finally:
            self.btn_imu_sample.setEnabled(True)

        if imu_avg is None or q is None:
            QMessageBox.warning(self, '采样失败',
                                '无法读取 IMU 或 /joint_states')
            return

        j1 = math.degrees(q[0])
        j2 = math.degrees(q[1])
        j3 = math.degrees(q[2])

        self._imu_sample = {
            'imu_avg': imu_avg, 'imu_std': imu_std,
            'j1': j1, 'j2_enc': j2, 'j3': j3,
        }

        self.imu_readout_label.setText(
            f'j1={j1:+7.2f}  j2={j2:+7.2f}  j3={j3:+7.2f}')
        self.imu_imu_label.setText(
            f'imu={imu_avg:+8.3f}  std={imu_std:6.4f}')
        self.phys_j2_edit.setText(f'{j2:.3f}')

        self.btn_imu_confirm.setEnabled(True)
        self._imu_calibrated = False
        # 纯离线表模式下，IMU 标定不是必须的，仍允许点选执行
        self._set_point_btns_enabled(True)

        self.imu_status_label.setText(
            f'🟡 已采样，核对物理角度后确认 '
            f'(j2_enc={j2:+.3f}°)')
        self.imu_status_label.setStyleSheet(
            'font-size:9pt; color:#b80; font-weight:bold;')

    def _on_imu_confirm(self):
        if self._imu_sample is None:
            QMessageBox.warning(self, '提示', '请先"采样"')
            return

        text = self.phys_j2_edit.text().strip()
        try:
            zero_phys = float(text)
        except ValueError:
            QMessageBox.warning(self, '输入错误', f'无法解析 "{text}"')
            return

        if not (-90.0 <= zero_phys <= 90.0):
            QMessageBox.warning(self, '角度超范围',
                                f'{zero_phys:.2f}° 超出 ±90°')
            return

        sample = self._imu_sample
        j2_enc = sample['j2_enc']
        delta = zero_phys - j2_enc

        self.bridge.imu_zero = sample['imu_avg']
        self.bridge.zero_phys = zero_phys
        self._imu_calibrated = True

        self._set_point_btns_enabled(True)
        self.btn_start.setEnabled(True)

        self.imu_status_label.setText(
            f'🟢 已标定  zero_phys={zero_phys:+.3f}°  '
            f'Δ={delta:+.3f}°  imu_zero={sample["imu_avg"]:+.3f}°  '
            f'(仅记录用)')
        self.imu_status_label.setStyleSheet(
            'font-size:9pt; color:#080; font-weight:bold;')

        cal_data = {
            'imu_zero': sample['imu_avg'],
            'zero_phys': zero_phys,
            'j1_enc_at_cal': sample['j1'],
            'j2_enc_at_cal': j2_enc,
            'j3_enc_at_cal': sample['j3'],
            'delta_phys_vs_enc': delta,
            'imu_std': sample['imu_std'],
            'imu_sign': IMU_SIGN,
            'use_imu_feedback': USE_IMU_FEEDBACK,
            'timestamp': time.time(),
            'timestamp_str': time.strftime('%Y-%m-%d %H:%M:%S'),
        }
        try:
            json.dump(cal_data, open(IMU_CAL_FILE, 'w'),
                      indent=2, ensure_ascii=False)
        except Exception as e:
            print(f'[警告] 保存失败：{e}')

        print(f'\n═════ IMU 标定完成（仅记录用）═════')
        print(f'  imu_zero  = {sample["imu_avg"]:+.4f}°')
        print(f'  zero_phys = {zero_phys:+.3f}°')
        print(f'  j2_enc    = {j2_enc:+.3f}°')
        print(f'  Δ(物理-编码器) = {delta:+.3f}°')
        print(f'════════════════════════════════\n')

    def _set_point_btns_enabled(self, enabled):
        for btn in self.point_btns[:4]:
            btn.setEnabled(enabled)
        self.btn_point5.setEnabled(
            enabled and self.fifth_target_mm is not None)

    # ---------------- 相机参数 / 点选 ----------------
    def _on_param_changed(self, key, val):
        self.cam_params[key] = val
        self._update_matrix_display()
        self._recompute_targets()

    def _on_clear_points(self):
        self.cam_widget.clear_all()
        self.pts_display.setPlainText('（已清空）')
        self.corners_mm = None
        self.fifth_target_mm = None
        self.fifth_point_px = None
        self._T_cam_obj = None
        self._results = [None, None, None, None, None]
        self.btn_point5.setEnabled(False)

    def _on_click_pick_fifth(self):
        if self.corners_mm is None:
            QMessageBox.warning(self, '提示',
                                '请先点选 4 个角点')
            return
        self.cam_widget.mode = 'fifth'
        self.statusBar().showMessage(
            '🎯 请在画面上点选第5点（平板上任意位置）...')

    def _on_clear_fifth(self):
        self.cam_widget.fifth_point = None
        self.fifth_target_mm = None
        self.fifth_point_px = None
        self._results[4] = None
        self.btn_point5.setEnabled(False)
        self.cam_widget._render()
        self._show_summary()
        self.statusBar().showMessage('第5点已清除')

    def _on_fifth_changed(self, pt):
        if pt is None:
            self.fifth_target_mm = None
            self.fifth_point_px = None
            self.btn_point5.setEnabled(False)
            self._show_summary()
            return

        self.fifth_point_px = pt
        target_m = self._pixel_to_base_on_plane(pt[0], pt[1])
        if target_m is None:
            QMessageBox.warning(self, '第5点计算失败',
                                '无法通过 4 点 PnP 平面反推此像素')
            self.cam_widget.fifth_point = None
            self.cam_widget._render()
            return

        self.fifth_target_mm = target_m * 1000.0
        self._recompute_targets_display()
        self.btn_point5.setEnabled(True)
        self.statusBar().showMessage(
            f'🎯 第5点已选：'
            f'({self.fifth_target_mm[0]:+.1f}, '
            f'{self.fifth_target_mm[1]:+.1f}, '
            f'{self.fifth_target_mm[2]:+.1f}) mm')

    def _pixel_to_base_on_plane(self, u, v):
        if self._T_cam_obj is None:
            return None
        K_inv = np.linalg.inv(K)
        p_norm = K_inv @ np.array([u, v, 1.0])
        d_cam = p_norm / np.linalg.norm(p_norm)
        R_cam_obj = self._T_cam_obj[:3, :3]
        t_cam_obj = self._T_cam_obj[:3, 3]
        n_cam = R_cam_obj[:, 2]
        denom = float(n_cam @ d_cam)
        if abs(denom) < 1e-6:
            return None
        t = float(n_cam @ t_cam_obj) / denom
        if t <= 0:
            return None
        p_cam = t * d_cam
        p_cam_h = np.array([p_cam[0], p_cam[1], p_cam[2], 1.0])
        T_base_cam = make_T_base_cam(self.cam_params)
        p_base_h = T_base_cam @ p_cam_h
        return p_base_h[:3]

    def _on_points_changed(self, pts):
        if self.fifth_point_px is not None:
            self.fifth_target_mm = None
            self.btn_point5.setEnabled(False)
        self._recompute_targets()

    def _on_save_frame(self):
        if self.cam_widget.frame is None:
            return
        path = os.path.expanduser(
            f'~/ros2_ws/frame_{time.strftime("%Y%m%d_%H%M%S")}.png')
        cv2.imwrite(path, self.cam_widget.frame)
        self.statusBar().showMessage(f'帧已保存：{path}')

    def _recompute_targets(self):
        pts = self.cam_widget.points
        if len(pts) < 4:
            self._T_cam_obj = None
            return
        try:
            T_base_cam = make_T_base_cam(self.cam_params)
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
            T_cam_obj[:3, 3] = tvec.flatten() / 1000.0
            self._T_cam_obj = T_cam_obj

            T_base_obj = T_base_cam @ T_cam_obj
            R_bo = T_base_obj[:3, :3]
            t_bo = T_base_obj[:3, 3]
            corners_m = (R_bo @ (objp.T / 1000.0)).T + t_bo
            self.corners_mm = corners_m * 1000.0

            if self.fifth_point_px is not None:
                target_m = self._pixel_to_base_on_plane(
                    self.fifth_point_px[0], self.fifth_point_px[1])
                if target_m is not None:
                    self.fifth_target_mm = target_m * 1000.0
                    self.btn_point5.setEnabled(True)
                else:
                    self.fifth_target_mm = None
                    self.btn_point5.setEnabled(False)

            self._recompute_targets_display()
        except Exception as e:
            self.pts_display.setPlainText(f'❌ {e}')

    def _recompute_targets_display(self):
        if self.corners_mm is None:
            return
        pts = self.cam_widget.points
        pts_arr = np.array(pts, dtype=np.float32)
        objp = np.array([
            [-OBJ_W_MM/2, -OBJ_L_MM/2, 0],
            [ OBJ_W_MM/2, -OBJ_L_MM/2, 0],
            [ OBJ_W_MM/2,  OBJ_L_MM/2, 0],
            [-OBJ_W_MM/2,  OBJ_L_MM/2, 0],
        ], dtype=np.float32)
        ok, rvec, tvec = cv2.solvePnP(
            objp, pts_arr, K, DIST, flags=cv2.SOLVEPNP_SQPNP)
        if not ok:
            return
        rvec, tvec = cv2.solvePnPRefineLM(
            objp, pts_arr, K, DIST, rvec, tvec)
        proj, _ = cv2.projectPoints(objp, rvec, tvec, K, DIST)
        errs = np.linalg.norm(pts_arr - proj.reshape(-1, 2), axis=1)

        lines = [f'PnP: {errs.mean():.2f}px/{errs.max():.2f}px', '']
        for i in range(4):
            c = self.corners_mm[i]
            lines.append(
                f'P{i+1}:({c[0]:+7.1f},{c[1]:+7.1f},{c[2]:+7.1f})')
        if self.fifth_target_mm is not None:
            c5 = self.fifth_target_mm
            lines.append('')
            lines.append(
                f'P5:({c5[0]:+7.1f},{c5[1]:+7.1f},'
                f'{c5[2]:+7.1f})  ← 任意点')
        self.pts_display.setPlainText('\n'.join(lines))

    def _confirm(self, title, msg):
        r = QMessageBox.question(
            self, title, msg,
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.Yes)
        return r == QMessageBox.Yes

    def _on_stop(self):
        self._stop_flag = True
        self.statusBar().showMessage('▶ 已请求停止')

    def _on_sync_rviz(self):
        ok, msg = self.bridge.sync_planning_scene_to_current()
        if ok:
            self.statusBar().showMessage(
                f'🔄 RViz 已同步到当前状态（{msg}）')
            print(f'[RViz同步] 成功：{msg}')
        else:
            self.statusBar().showMessage(f'⚠️ RViz 同步失败：{msg}')
            print(f'[RViz同步] 失败：{msg}')

    # ---------------- 单点执行 ----------------
    def _on_run_one_point(self, idx):
        # 纯离线表模式：不强制 IMU 已标定
        if USE_IMU_FEEDBACK and not self._imu_calibrated:
            QMessageBox.warning(self, '未标定', '请先完成 IMU 标定')
            return
        if _OFFLINE_COEF is None:
            QMessageBox.warning(self, '无离线表',
                                '请先跑 fit_offline_v2.py 生成离线表')
            return
        if idx == 4:
            if self.fifth_target_mm is None:
                QMessageBox.warning(self, '提示', '请先点选第5点')
                return
        else:
            if self.corners_mm is None:
                QMessageBox.warning(self, '提示', '请先点选 4 点')
                return

        self._stop_flag = False
        self._set_point_btns_enabled(False)
        self.btn_start.setEnabled(False)
        self.btn_stop.setEnabled(True)

        try:
            self.statusBar().showMessage(f'▶ 点{idx+1} 执行中 ...')
            r = self._test_one_point(idx)
            self._results[idx] = r
            self._show_summary()
        finally:
            self._set_point_btns_enabled(True)
            self.btn_start.setEnabled(True)
            self.btn_stop.setEnabled(False)

        self.statusBar().showMessage(
            f'✓ 点{idx+1} 完成，可调参后重复执行')

    def _on_start_test(self):
        if USE_IMU_FEEDBACK and not self._imu_calibrated:
            QMessageBox.warning(self, '未标定', '请先完成 IMU 标定')
            return
        if _OFFLINE_COEF is None:
            QMessageBox.warning(self, '无离线表',
                                '请先跑 fit_offline_v2.py 生成离线表')
            return
        if self.corners_mm is None:
            QMessageBox.warning(self, '提示', '请先点选 4 点')
            return

        n_points = 5 if self.fifth_target_mm is not None else 4
        mode_str = 'IMU融合' if USE_IMU_FEEDBACK else '纯离线表'
        if not self._confirm(
                '确认依次执行',
                f'模式：{mode_str}\n'
                f'将依次执行点1~点{n_points}'
                f'{"" if n_points == 4 else "（含第5点）"}\n'
                f'每点：粗定位(离线表) → 精定位 → 微调\n\n'
                f'是否开始？'):
            return

        self._stop_flag = False
        self._set_point_btns_enabled(False)
        self.btn_start.setEnabled(False)
        self.btn_stop.setEnabled(True)

        try:
            for idx in range(n_points):
                if self._stop_flag:
                    done = sum(1 for x in self._results if x is not None)
                    self.statusBar().showMessage(
                        f'已停止（完成 {done}/{n_points}）')
                    break
                self.statusBar().showMessage(
                    f'▶ 点{idx+1}/{n_points} 执行中 ...')
                r = self._test_one_point(idx)
                self._results[idx] = r
                self._show_summary()

            self.statusBar().showMessage('✓ 全部完成')
        finally:
            self._set_point_btns_enabled(True)
            self.btn_start.setEnabled(True)
            self.btn_stop.setEnabled(False)

    # ---------------- 控制位置 / IK 预测（模式抽象） ----------------
    def _get_ctrl_pos(self, q_5, imu_dur=FUSION_IMU_WINDOW_S):
        """控制用末端位置
        USE_IMU_FEEDBACK=True:  IMU 实测 j2_phys + FK（原融合模式）
        USE_IMU_FEEDBACK=False: 离线表预测 j2_phys + FK（纯离线表模式）
        """
        if USE_IMU_FEEDBACK:
            return self.bridge.tip_realtime_fresh(imu_dur=imu_dur)
        return self.bridge.tip_offline(q_5)

    def _predict_ik_ctrl(self, p_target_m, q_seed_5,
                          imu_dur=FUSION_IMU_WINDOW_S):
        """用当前模式预测弯曲，反推 IK 目标
        返回 (p_ik_target_m, delta_bend_m, info) 或 None
        """
        p_enc = self.bridge.tip_urdf(q_seed_5)
        if p_enc is None:
            return None

        j1 = math.degrees(q_seed_5[0])
        j2_enc = math.degrees(q_seed_5[1])
        j3 = math.degrees(q_seed_5[2])

        j2_off = offline_j2_phys(j1, j2_enc, j3)
        j2_imu = None

        if USE_IMU_FEEDBACK:
            j2_imu = self.bridge.get_j2_phys_imu(
                q_seed_5, imu_dur=imu_dur)
            j2_used = j2_imu if j2_imu is not None else j2_off
            mode = 'imu' if j2_imu is not None else 'offline_fallback'
        else:
            j2_used = j2_off
            mode = 'offline'

        q = list(q_seed_5)
        q[1] = math.radians(j2_used)
        p_pred = self.bridge.tip_urdf(q)
        if p_pred is None:
            return None

        delta_bend = p_pred - p_enc
        info = {
            'mode': mode,
            'j2_used': j2_used,
            'j2_imu': j2_imu,
            'j2_off': j2_off,
        }
        return (p_target_m - delta_bend), delta_bend, info

    def _record_imu_snapshot(self, q_5, result):
        """记录一次 IMU 读数用于诊断（不参与控制）"""
        try:
            j2_imu = self.bridge.get_j2_phys_imu(q_5, imu_dur=1.0)
            if j2_imu is None:
                return
            j1 = math.degrees(q_5[0])
            j2_enc = math.degrees(q_5[1])
            j3 = math.degrees(q_5[2])
            j2_off = offline_j2_phys(j1, j2_enc, j3)
            result['j2_imu_record'] = j2_imu
            result['j2_off_record'] = j2_off
            result['j2_diff_record'] = j2_imu - j2_off
            print(f'  [IMU记录] j2_imu={j2_imu:+.3f}°  '
                  f'j2_off={j2_off:+.3f}°  '
                  f'diff={j2_imu - j2_off:+.3f}°')
        except Exception as e:
            print(f'  [IMU记录] 失败: {e}')

    # ---------------- 融合辅助方法 ----------------
    def _move_segment(self, p_target_m, q_seed_5, vel, label=''):
        """规划+执行+短 settle，返回 (ok, msg, q_after)"""
        traj = self.bridge.plan_to_encoder(p_target_m, q_seed_5,
                                            vel=vel, acc=0.10)
        if traj is None:
            return False, 'plan failed', None
        self.statusBar().showMessage(f'  {label}: 执行 ...')
        if not self.bridge.execute_traj_blocking(traj, timeout=90.0):
            return False, 'exec failed', None
        self.statusBar().showMessage(f'  {label}: 稳定 ...')
        self.bridge.settle(FUSION_IMU_SETTLE_S)
        q_after = self.bridge.get_q_enc_5()
        return True, 'ok', q_after

    def _predict_ik_offline(self, p_target_m, q_seed_5):
        """离线表迭代预测 IK 目标（粗定位用，仅用离线表）
        返回 (p_ik_target_m, delta_bend_m, q_predict) 或 None
        q_predict 是最终 IK 解，可直接用于 plan_traj，避免二次 IK 跳变
        """
        q_predict = q_seed_5.copy()
        p_ik_target = None
        delta_bend_at_target = None
        for _ in range(OFFLINE_PREDICT_ITERS):
            p_enc_at_q = self.bridge.tip_urdf(q_predict)
            p_offline_at_q = self.bridge.tip_offline(q_predict)
            if p_enc_at_q is None or p_offline_at_q is None:
                break
            delta_bend = p_offline_at_q - p_enc_at_q
            p_ik_target = p_target_m - delta_bend
            delta_bend_at_target = delta_bend

            R6, _ = self.bridge.fk_link6(q_predict)
            if R6 is None:
                break
            quat = R_to_quat(R6)
            pose = PoseStamped()
            pose.header.frame_id = BASE_FRAME
            pose.pose.position.x = float(p_ik_target[0])
            pose.pose.position.y = float(p_ik_target[1])
            pose.pose.position.z = float(p_ik_target[2])
            pose.pose.orientation = quat
            q_ik = self.bridge.solve_ik(pose, q_predict)
            if q_ik is None:
                break
            q_predict = q_ik

        if p_ik_target is None:
            return None
        return p_ik_target, delta_bend_at_target, q_predict
    def _test_small_move(self, idx, p_target, q_seed, result):
        """小范围移动：跳过粗定位，直接走当前模式闭环"""
        point_label = result.get('point_label', f'P{idx+1}')
        q_current = q_seed.copy()

        for it in range(FUSION_FINE_MAX_ITER + 1):
            p_real = self._get_ctrl_pos(q_current)
            if p_real is None:
                result['error'] = 'ctrl pos failed'
                return result
            p_real_mm = p_real * 1000.0
            e = p_real_mm - p_target
            err = float(np.linalg.norm(e))
            print(f'  [小范围 {it+1}] |e|={err:.1f}mm  '
                  f'e=({e[0]:+.1f},{e[1]:+.1f},{e[2]:+.1f})')

            if err < FUSION_FINE_TOL_MM:
                print(f'  ✅ 收敛')
                result['p_after_offline'] = p_real_mm.tolist()
                result['e_after_offline'] = e.tolist()
                result['err_after_offline'] = err
                result['fusion'] = True
                self._record_imu_snapshot(q_current, result)
                self.statusBar().showMessage(
                    f'{point_label}: ✅ 小范围到位 |e|={err:.1f}mm')
                return result

            if it >= FUSION_FINE_MAX_ITER:
                break

            pred = self._predict_ik_ctrl(p_target / 1000.0, q_current)
            if pred is None:
                result['error'] = 'small predict failed'
                return result
            p_ik, delta_bend, info = pred

            ok, msg, q_after = self._move_segment(
                p_ik, q_current, vel=FUSION_SMALL_VEL,
                label=f'小范围{it+1}')
            if not ok:
                result['error'] = f'small {msg}'
                return result
            if q_after is not None:
                q_current = q_after

        # 未完全收敛
        p_final = self._get_ctrl_pos(q_current, imu_dur=1.0)
        if p_final is not None:
            p_final_mm = p_final * 1000.0
            e_final = p_final_mm - p_target
            result['p_after_offline'] = p_final_mm.tolist()
            result['e_after_offline'] = e_final.tolist()
            result['err_after_offline'] = float(np.linalg.norm(e_final))
            result['fusion'] = True
            self._record_imu_snapshot(q_current, result)
        return result
    def _test_offline_direct(self, idx, p_target, q_seed, result):
        """纯离线表：一次规划到目标，不微调

        流程：
          1. 用离线表迭代预测 IK 目标（直接到目标，不缩进）
          2. 一次 MoveIt 规划 + 执行
          3. 离线表 FK 验证残差，记录 IMU 快照用于诊断
        """
        point_label = result.get('point_label', f'P{idx+1}')
        p_target_m = p_target / 1000.0

        # 起点位置（离线表）
        p_start_enc = self.bridge.tip_urdf(q_seed)
        p_start_offline = self.bridge.tip_offline(q_seed)
        if p_start_enc is None or p_start_offline is None:
            result['error'] = 'start FK failed'
            return result
        result['p_start_offline'] = (p_start_offline * 1000.0).tolist()
        p_start_mm = p_start_offline * 1000.0
        dist_mm = float(np.linalg.norm(p_target - p_start_mm))

        # 覆盖范围检查
        j1_t = math.degrees(q_seed[0])
        j2_t = math.degrees(q_seed[1])
        j3_t = math.degrees(q_seed[2])
        in_cov = offline_is_in_coverage(j1_t, j2_t, j3_t)
        result['in_coverage'] = in_cov
        cov_warn = '' if in_cov else ' ⚠️ 目标超出离线表覆盖范围'

        # 离线表迭代预测 IK 目标（直接到目标，不缩进）
        # 离线表迭代预测 IK 目标（直接到目标，不缩进）
        pred = self._predict_ik_offline(p_target_m, q_seed)
        if pred is None:
            result['error'] = 'offline predict failed'
            return result
        p_ik_target, delta_bend, q_ik_final = pred
        p_ik_target_mm = p_ik_target * 1000.0
        delta_bend_mm = delta_bend * 1000.0

        print(f'\n═ {point_label} [纯离线表·一步到位] ═')
        print(f'  起点 : {p_start_mm.round(1)}')
        print(f'  目标 : {p_target.round(1)}')
        print(f'  距离 : {dist_mm:.1f}mm')
        print(f'  离线表弯曲: {delta_bend_mm.round(1)}')
        print(f'  IK 目标   : {p_ik_target_mm.round(1)}')

        if not self._confirm(
                f'{point_label} 一步到位',
                f'── 起点(离线表) ──\n'
                f'  ({p_start_mm[0]:+.1f}, '
                f'{p_start_mm[1]:+.1f}, {p_start_mm[2]:+.1f})\n\n'
                f'── 目标 ──{cov_warn}\n'
                f'  ({p_target[0]:+.1f}, {p_target[1]:+.1f}, '
                f'{p_target[2]:+.1f})\n'
                f'  距离 {dist_mm:.1f}mm\n\n'
                f'── 离线表弯曲 ──\n'
                f'  ({delta_bend_mm[0]:+.1f}, '
                f'{delta_bend_mm[1]:+.1f}, '
                f'{delta_bend_mm[2]:+.1f})\n\n'
                f'── IK 目标 ──\n'
                f'  ({p_ik_target_mm[0]:+.1f}, '
                f'{p_ik_target_mm[1]:+.1f}, '
                f'{p_ik_target_mm[2]:+.1f})\n\n'
                f'── 执行 ──\n'
                f'  一次规划到 IK 目标\n'
                f'  vel={OFFLINE_STEP_VEL}\n'
                f'  不微调\n\n'
                f'是否开始？'):
            result['skipped'] = True
            return result

        # 一次规划 + 执行
        # 一次规划 + 执行（直接用 _predict_ik_offline 的 IK 解，避免二次 IK 跳变）
        traj = self.bridge.plan_traj(
            q_ik_final, vel=OFFLINE_STEP_VEL, acc=0.10)
        if traj is None:
            result['error'] = 'step plan failed'
            self.bridge.sync_planning_scene_to_current()
            return result
        self.statusBar().showMessage('  一步到位: 执行 ...')
        if not self.bridge.execute_traj_blocking(traj, timeout=90.0):
            result['error'] = 'step exec failed'
            self.bridge.sync_planning_scene_to_current()
            return result
        self.statusBar().showMessage('  一步到位: 稳定 ...')
        self.bridge.settle(FUSION_IMU_SETTLE_S)
        q_after = self.bridge.get_q_enc_5()

        # 最终验证（离线表 FK）
        q_final = q_after if q_after is not None else q_seed
        p_final = self.bridge.tip_offline(q_final)
        if p_final is not None:
            p_final_mm = p_final * 1000.0
            e_final = p_final_mm - p_target
            err_final = float(np.linalg.norm(e_final))
            result['p_after_offline'] = p_final_mm.tolist()
            result['e_after_offline'] = e_final.tolist()
            result['err_after_offline'] = err_final
            result['fusion'] = True
            self._record_imu_snapshot(q_final, result)
            self.statusBar().showMessage(
                f'{point_label}: ✅ 一步到位 |e|={err_final:.1f}mm')
            print(f'  ✅ 最终 |e|={err_final:.1f}mm')
            print(f'  e=({e_final[0]:+.1f}, '
                  f'{e_final[1]:+.1f}, {e_final[2]:+.1f})')

        return result
    # ---------------- 核心：单点执行 ----------------
    def _test_one_point(self, idx):
        if idx == 4:
            p_target = self.fifth_target_mm + np.array(
                [0.0, 0.0, CORNER_LIFT_MM])
            point_label = "点5(任意)"
        else:
            p_target = self.corners_mm[idx] + np.array(
                [0.0, 0.0, CORNER_LIFT_MM])
            point_label = f"点{idx+1}"

        result = {
            'idx': idx,
            'point_label': point_label,
            'p_visual': p_target.tolist(),
            'p_start_offline': None,
            'p_after_offline': None,
            'e_after_offline': None,
            'err_after_offline': None,
            'j2_imu_record': None,
            'j2_off_record': None,
            'j2_diff_record': None,
            'compensated': False,
            'fusion': False,
            'p_after_comp': None,
            'e_after_comp': None,
            'err_after_comp': None,
            'history': [],
            'skipped': False,
            'error': None,
            'in_coverage': False,
        }

        q_seed = self.bridge.get_q_enc_5()
        if q_seed is None:
            result['error'] = 'no joint_states'
            return result

        # ============ 纯离线表模式：一步到位，不微调 ============
        if not USE_IMU_FEEDBACK:
            return self._test_offline_direct(
                idx, p_target, q_seed, result)

        # ============ 以下为融合模式（原流程不变） ============
        # 起点
        p_start_enc = self.bridge.tip_urdf(q_seed)
        p_start_offline = self.bridge.tip_offline(q_seed)
        if p_start_enc is None or p_start_offline is None:
            result['error'] = 'start FK failed'
            return result
        result['p_start_offline'] = (p_start_offline * 1000.0).tolist()

        p_target_m = p_target / 1000.0
        p_start_mm = p_start_offline * 1000.0
        dist_mm = float(np.linalg.norm(p_target - p_start_mm))

        mode_str = 'IMU融合' if USE_IMU_FEEDBACK else '纯离线表'
        print(f'\n═ {point_label} [{mode_str}] ═')
        print(f'  起点(离线表): {p_start_mm.round(1)}')
        print(f'  目标        : {p_target.round(1)}')
        print(f'  距离        : {dist_mm:.1f}mm')

        # ============ 分支 1：小范围（<20mm） ============
        if dist_mm < FUSION_SMALL_MOVE_MM:
            print(f'  📦 小范围 {dist_mm:.1f}mm < '
                  f'{FUSION_SMALL_MOVE_MM}mm')
            print(f'     跳过粗定位，直接闭环微调')
            return self._test_small_move(idx, p_target, q_seed, result)

        # ============ 分支 2：大范围，两段式 ============
        print(f'  🚀 大范围 {dist_mm:.1f}mm，粗定位 → 精定位')

        # --- 阶段 1：粗定位（离线表，留余量） ---
        direction = (p_target_m - p_start_offline) / max(
            1e-9, np.linalg.norm(p_target_m - p_start_offline))
        p_coarse_m = p_target_m - direction * (
            FUSION_COARSE_MARGIN_MM / 1000.0)
        p_coarse_mm = p_coarse_m * 1000.0

        pred_c = self._predict_ik_offline(p_coarse_m, q_seed)
        if pred_c is None:
            result['error'] = 'coarse offline predict failed'
            return result
        p_ik_coarse, delta_bend_coarse = pred_c

        j1_t = math.degrees(q_seed[0])
        j2_t = math.degrees(q_seed[1])
        j3_t = math.degrees(q_seed[2])
        in_cov = offline_is_in_coverage(j1_t, j2_t, j3_t)
        result['in_coverage'] = in_cov
        cov_warn = '' if in_cov else ' ⚠️ 目标超出离线表覆盖范围'

        print(f'  [粗定位] 缩进 {FUSION_COARSE_MARGIN_MM}mm → '
              f'{p_coarse_mm.round(1)}')
        print(f'           离线表弯曲 {(delta_bend_coarse * 1000).round(1)}')

        if not self._confirm(
                f'{point_label} 两段式（{mode_str}）',
                f'── 起点 ──\n'
                f'  ({p_start_mm[0]:+.1f}, '
                f'{p_start_mm[1]:+.1f}, {p_start_mm[2]:+.1f})\n\n'
                f'── 目标 ──{cov_warn}\n'
                f'  ({p_target[0]:+.1f}, '
                f'{p_target[1]:+.1f}, {p_target[2]:+.1f})\n'
                f'  距离 {dist_mm:.1f}mm\n\n'
                f'── 阶段1 粗定位(离线表) ──\n'
                f'  缩进 {FUSION_COARSE_MARGIN_MM}mm\n'
                f'  vel={FUSION_COARSE_VEL}\n\n'
                f'── 阶段2 精定位({mode_str}) ──\n'
                f'  直接到目标\n'
                f'  vel={FUSION_FINE_VEL}\n'
                f'  收敛阈值 {FUSION_FINE_TOL_MM}mm\n'
                f'  最多微调 {FUSION_FINE_MAX_ITER} 次\n\n'
                f'是否开始？'):
            result['skipped'] = True
            return result

        ok, msg, q_after_coarse = self._move_segment(
            p_ik_coarse, q_seed, vel=FUSION_COARSE_VEL, label='粗定位')
        if not ok:
            result['error'] = f'coarse {msg}'
            self.bridge.sync_planning_scene_to_current()
            return result

        # --- 粗定位后残差评估（离线表） ---
        q_check = (q_after_coarse if q_after_coarse is not None
                    else q_seed)
        p_real_c = self._get_ctrl_pos(q_check)
        if p_real_c is None:
            result['error'] = 'ctrl pos after coarse failed'
            return result
        p_real_c_mm = p_real_c * 1000.0
        e_c = p_target - p_real_c_mm
        err_c = float(np.linalg.norm(e_c))
        print(f'  [粗定位后] 实际 {p_real_c_mm.round(1)}  '
              f'残差 {err_c:.1f}mm')

        # 已满足精度 → 跳过精定位
        if err_c < FUSION_FINE_TOL_MM:
            print(f'  ✅ 粗定位后已满足 {FUSION_FINE_TOL_MM}mm，'
                  f'跳过精定位')
            result['p_after_offline'] = p_real_c_mm.tolist()
            result['e_after_offline'] = (-e_c).tolist()
            result['err_after_offline'] = err_c
            result['fusion'] = True
            self._record_imu_snapshot(q_check, result)
            self.statusBar().showMessage(
                f'{point_label}: ✅ 粗定位即到位 |e|={err_c:.1f}mm')
            return result

        # --- 阶段 2：精定位 ---
        q_for_fine = q_check
        pred_f = self._predict_ik_ctrl(p_target_m, q_for_fine)
        if pred_f is None:
            result['error'] = 'fine predict failed'
            return result
        p_ik_fine, delta_bend_fine, info_f = pred_f

        if info_f['mode'] == 'offline':
            print(f'  [精定位] 离线表 j2_phys={info_f["j2_used"]:+.3f}°  '
                  f'弯曲 {(delta_bend_fine * 1000).round(1)}')
        elif info_f['mode'] == 'imu':
            print(f'  [精定位] IMU j2_phys={info_f["j2_used"]:+.3f}°  '
                  f'弯曲 {(delta_bend_fine * 1000).round(1)}')
        else:
            print(f'  [精定位] 回退离线表 j2_phys={info_f["j2_used"]:+.3f}°')

        ok, msg, q_after_fine = self._move_segment(
            p_ik_fine, q_for_fine, vel=FUSION_FINE_VEL, label='精定位')
        if not ok:
            result['error'] = f'fine {msg}'
            return result

        # --- 阶段 3：小步微调 ---
        q_current = (q_after_fine if q_after_fine is not None
                      else q_for_fine)
        for it in range(FUSION_FINE_MAX_ITER):
            p_now = self._get_ctrl_pos(q_current)
            if p_now is None:
                break
            p_now_mm = p_now * 1000.0
            e_now = p_target - p_now_mm
            err_now = float(np.linalg.norm(e_now))
            print(f'  [微调 {it+1}/{FUSION_FINE_MAX_ITER}] '
                  f'|e|={err_now:.1f}mm')
            if err_now < FUSION_FINE_TOL_MM:
                print(f'  ✅ 收敛')
                break

            pred = self._predict_ik_ctrl(p_target_m, q_current)
            if pred is None:
                break
            p_ik, _, _ = pred
            ok, msg, q_next = self._move_segment(
                p_ik, q_current, vel=FUSION_SMALL_VEL,
                label=f'微调{it+1}')
            if not ok:
                break
            if q_next is not None:
                q_current = q_next

        # --- 最终验证（离线表） ---
        p_final = self._get_ctrl_pos(q_current, imu_dur=1.0)
        if p_final is not None:
            p_final_mm = p_final * 1000.0
            e_final = p_final_mm - p_target
            err_final = float(np.linalg.norm(e_final))
            result['p_after_offline'] = p_final_mm.tolist()
            result['e_after_offline'] = e_final.tolist()
            result['err_after_offline'] = err_final
            result['fusion'] = True
            self._record_imu_snapshot(q_current, result)
            self.statusBar().showMessage(
                f'{point_label}: ✅ 到位 |e|={err_final:.1f}mm')
            print(f'  ✅ 最终 |e|={err_final:.1f}mm')

        return result

    # ---------------- 兼容：保留原迭代补偿（诊断用，不自动调用） ----------------
    def _do_compensate_iterative(self, p_target_mm, max_iter=6,
                                  tol_mm=3.0, flip=False):
        p_target = np.array(p_target_mm, dtype=np.float64)
        history = []
        prev_err = float('inf')
        not_improved_count = 0

        print(f'\n  ┌ 迭代补偿（<{tol_mm}mm，≤{max_iter}次）───')

        for it in range(max_iter):
            q_now = self.bridge.get_q_enc_5()
            if q_now is None:
                return None, history

            p_real = self._get_ctrl_pos(q_now)
            if p_real is None:
                print(f'  │ ❌ 位置读取失败')
                return None, history
            p_real_mm = p_real * 1000.0

            p_enc = self.bridge.tip_urdf(q_now)
            if p_enc is None:
                return None, history
            p_enc_mm = p_enc * 1000.0

            p_offline = self.bridge.tip_offline(q_now)
            if p_offline is None:
                return None, history
            p_offline_mm = p_offline * 1000.0

            delta_bend = p_offline_mm - p_enc_mm

            e = p_real_mm - p_target
            err = float(np.linalg.norm(e))

            improvement = prev_err - err if it > 0 else 999.0

            history.append({
                'iter': it + 1,
                'p_mm': p_real_mm.tolist(),
                'delta_bend_mm': delta_bend.tolist(),
                'e_mm': e.tolist(),
                'err_mm': err,
                'improvement_mm': float(improvement),
            })

            print(f'  │ [{it+1}/{max_iter}] |e|={err:.1f}mm  '
                  f'Δbend=({delta_bend[0]:+.1f},'
                  f'{delta_bend[1]:+.1f},{delta_bend[2]:+.1f})'
                  f'  改善={improvement:+.1f}')

            if err < tol_mm:
                print(f'  │ ✅ 收敛')
                print(f'  └─── 用 {it+1} 次 ───\n')
                return p_real, history

            if it > 0:
                if improvement < EARLY_STOP_MIN_IMPROVE_MM:
                    not_improved_count += 1
                    if not_improved_count >= EARLY_STOP_N_TIMES:
                        print(f'  │ ⚠️ 连续 '
                              f'{EARLY_STOP_N_TIMES} 次未改善，停')
                        print(f'  └─── 用 {it+1} 次 ───\n')
                        return p_real, history
                else:
                    not_improved_count = 0

            p_goal_m = (p_target - delta_bend) / 1000.0
            if flip:
                p_goal_m = (p_target + delta_bend) / 1000.0

            self.statusBar().showMessage(
                f'  迭代{it+1}/{max_iter}: 规划 ...')
            traj = self.bridge.plan_to_encoder(
                p_goal_m, q_now, vel=COMP_VEL, acc=0.10)
            if traj is None:
                print(f'  │ ❌ 规划失败')
                return p_real, history

            self.statusBar().showMessage(
                f'  迭代{it+1}/{max_iter}: 执行 ...')
            if not self.bridge.execute_traj_blocking(
                    traj, timeout=90.0):
                print(f'  │ ❌ 执行失败')
                return p_real, history

            self.statusBar().showMessage(
                f'  迭代{it+1}/{max_iter}: 稳定 ...')
            self.bridge.settle(COMP_SETTLE_SEC)

            prev_err = err

        print(f'  └─── 达最大迭代 ───\n')
        return None, history

    # ---------------- 结果汇总 ----------------
    def _show_summary(self):
        mode_str = 'IMU融合' if USE_IMU_FEEDBACK else '纯离线表'
        if all(r is None for r in self._results):
            self.result_display.setPlainText(
                f'模式：{mode_str}\n'
                f'  · 距离≥{FUSION_SMALL_MOVE_MM}mm → '
                f'粗定位→精定位→微调\n'
                f'  · 距离<{FUSION_SMALL_MOVE_MM}mm → 直接闭环\n'
                f'  · 精度阈值 {FUSION_FINE_TOL_MM}mm')
            return

        lines = [f'═══ 运动结果（{mode_str}） ═══', '']
        header = (f'{"点":<6}{"视觉目标":<22}{"到位":<22}'
                  f'{"偏差":<20}状态 Δj2(IMU-离线)')
        lines.append(header)
        lines.append('-' * 105)

        valid_errs = []
        n_compensated = 0
        n_no_comp = 0
        n_fusion = 0

        for i, r in enumerate(self._results):
            if r is None:
                lines.append(f'P{i+1}  （未执行）')
                continue
            if r.get('skipped'):
                lines.append(f'P{i+1}  （跳过）')
                continue
            if r.get('error'):
                lines.append(f'P{i+1}  错误:{r["error"]}')
                continue

            p_t = r['p_visual']
            if r.get('fusion'):
                p_f = r.get('p_after_offline')
                n_fusion += 1
                comp_str = '融合'
            elif r.get('compensated'):
                p_f = r.get('p_after_comp')
                n_compensated += 1
                comp_str = '✅补偿'
            else:
                p_f = r.get('p_after_offline')
                n_no_comp += 1
                comp_str = '—未补'

            if p_f is None:
                continue

            e = np.array(p_f) - np.array(p_t)
            valid_errs.append(e)
            lbl = r.get('point_label', f'P{i+1}')
            cov_mark = '' if r.get('in_coverage', True) else ' ⚠️'

            # IMU 记录：仅显示，不参与控制
            j2_diff = r.get('j2_diff_record')
            if j2_diff is not None:
                diff_str = f'{j2_diff:+.3f}°'
            else:
                diff_str = '---'

            lines.append(
                f'{lbl:<6}{cov_mark}'
                f'({p_t[0]:+6.1f},{p_t[1]:+6.1f},{p_t[2]:+6.1f}) '
                f'({p_f[0]:+6.1f},{p_f[1]:+6.1f},{p_f[2]:+6.1f}) '
                f'({e[0]:+5.1f},{e[1]:+5.1f},{e[2]:+5.1f}) '
                f'{np.linalg.norm(e):4.1f} {comp_str} {diff_str}')

        if valid_errs:
            lines.append('')
            lines.append(f'统计: 融合 {n_fusion} / '
                          f'补偿 {n_compensated} / '
                          f'未补偿 {n_no_comp}')

        if len(valid_errs) >= 2:
            errs = np.array(valid_errs)
            mean = errs.mean(axis=0)
            std = errs.std(axis=0)
            lines.append('')
            lines.append('═══ 系统偏差 ═══')
            lines.append(
                f'dx={mean[0]:+5.1f}±{std[0]:3.1f}  '
                f'dy={mean[1]:+5.1f}±{std[1]:3.1f}  '
                f'dz={mean[2]:+5.1f}±{std[2]:3.1f}')
            lines.append('')
            lines.append('═══ 建议 ═══')
            sugg = []
            if abs(mean[0]) > 5:
                sugg.append(
                    f'X: {mean[0]:+.1f}mm → '
                    f'{self.cam_params["x"] - mean[0]:.1f}')
            if abs(mean[1]) > 5:
                sugg.append(
                    f'Y: {mean[1]:+.1f}mm → '
                    f'{self.cam_params["y"] - mean[1]:.1f}')
            if abs(mean[2]) > 5:
                sugg.append(
                    f'Z: {mean[2]:+.1f}mm → '
                    f'{self.cam_params["z"] - mean[2]:.1f}')
            if max(std) > 5:
                sugg.append(
                    f'std大（{max(std):.1f}）→ 调 pitch/yaw/roll')
            if not sugg:
                sugg.append('✅ 偏差小，可保存')
            lines.extend(sugg)

            # IMU 一致性提示
            diffs = [r.get('j2_diff_record') for r in self._results
                     if r and r.get('j2_diff_record') is not None]
            if diffs:
                diffs = np.array(diffs)
                lines.append('')
                lines.append('═══ IMU 记录（诊断） ═══')
                lines.append(
                    f'Δj2(IMU-离线表): '
                    f'mean={diffs.mean():+.3f}°  '
                    f'std={diffs.std():.3f}°  '
                    f'max|.|={np.max(np.abs(diffs)):.3f}°')
                if np.max(np.abs(diffs)) > 0.5:
                    lines.append('⚠️ 离线表与 IMU 差异大 → '
                                  '离线表在该区域需补采样')
                else:
                    lines.append('✅ 离线表与 IMU 一致性好')

        self.result_display.setPlainText('\n'.join(lines))

    def _on_save(self):
        out = {'params': self.cam_params,
               'timestamp': time.time()}
        json.dump(out, open(PARAM_FILE, 'w'),
                  indent=2, ensure_ascii=False)
        T = make_T_base_cam(self.cam_params)
        code = 'T_BASE_CAM_RAW = np.array([\n'
        for row in T:
            code += (f'    [{row[0]: .6f}, {row[1]: .6f}, '
                     f'{row[2]: .6f}, {row[3]: .8f}],\n')
        code += '])'
        QMessageBox.information(
            self, '保存成功',
            f'已保存到：\n{PARAM_FILE}\n\n{code}')

    def _on_reset(self):
        self.cam_params = dict(DEFAULT_CAM)
        for k, sb in self.spinboxes.items():
            sb.blockSignals(True)
            sb.setValue(self.cam_params[k])
            sb.blockSignals(False)
        self._update_matrix_display()
        self._recompute_targets()

    def _on_load_from_matrix(self):
        text, ok = QInputDialog.getMultiLineText(
            self, '从矩阵载入',
            '粘贴 4×4 矩阵（4 行，每行 4 个数字）：',
            '[ 0.055164, -0.503480,  0.862244,  0.14089091]\n'
            '[-0.997495,  0.010504,  0.069951,  0.20200000]\n'
            '[-0.044275, -0.863943, -0.501639, -0.17000000]\n'
            '[ 0.0,       0.0,       0.0,       1.0       ]')
        if not ok or not text.strip():
            return
        try:
            rows = []
            for line in text.strip().splitlines():
                line = line.strip().strip('[],')
                if not line:
                    continue
                nums = [float(x) for x in line.replace(',', ' ')
                        .split() if x]
                if len(nums) != 4:
                    raise ValueError(f'每行需 4 个数字：{line}')
                rows.append(nums)
            if len(rows) != 4:
                raise ValueError(f'需要 4 行，实际 {len(rows)}')
            T = np.array(rows, dtype=np.float64)
            if abs(T[3, 3] - 1.0) > 1e-6:
                raise ValueError('最后一行应为 [0,0,0,1]')
            params = T_to_params(T)
            self.cam_params.update(params)
            for k, sb in self.spinboxes.items():
                sb.blockSignals(True)
                sb.setValue(self.cam_params[k])
                sb.blockSignals(False)
            self._update_matrix_display()
            self._recompute_targets()
            QMessageBox.information(
                self, '载入成功',
                f'x={params["x"]:.2f}  y={params["y"]:.2f}  '
                f'z={params["z"]:.2f}\n'
                f'pitch={params["pitch"]:.2f}°  '
                f'yaw={params["yaw"]:.2f}°  '
                f'roll={params["roll"]:.2f}°')
        except Exception as e:
            QMessageBox.warning(self, '解析失败', str(e))

    def closeEvent(self, e):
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
    mode_str = 'IMU融合' if USE_IMU_FEEDBACK else '纯离线表（IMU仅记录）'
    print(f'[启动] 模式：{mode_str}')
    print('[启动] 加载离线表 ...')
    if load_offline_model() is None:
        print('⚠️ 无离线表，将无法使用粗定位功能')
        print(f'   请先跑 fit_offline_v3.py 生成 {OFFLINE_MODEL_FILE}')
    print('\n[启动] 初始化 ROS ...')
    try:
        bridge = ROSBridge()
    except Exception as e:
        QMessageBox.critical(None, 'ROS 初始化失败', str(e))
        return 1

    win = MainWindow(bridge)
    win.show()

    QMessageBox.information(
        None, '使用说明',
        f'模式：{mode_str}\n\n'
        f'流程（大范围 ≥{FUSION_SMALL_MOVE_MM}mm）：\n'
        f'  1. 粗定位(离线表)：沿起点→目标缩进 '
        f'{FUSION_COARSE_MARGIN_MM}mm\n'
        f'  2. 残差评估（离线表）\n'
        f'  3. 精定位：用离线表预测 j2_phys 算弯曲\n'
        f'  4. 微调：残差 >{FUSION_FINE_TOL_MM}mm 则小步收敛\n\n'
        f'流程（小范围 <{FUSION_SMALL_MOVE_MM}mm）：\n'
        f'  跳过粗定位，直接闭环\n\n'
        f'IMU：只记录，不参与控制\n'
        f'      IMU 零位标定可选（用于记录 j2_phys 诊断值）\n\n'
        f'切换模式：修改文件顶部 USE_IMU_FEEDBACK 变量')

    return _qt_app.exec_()


if __name__ == '__main__':
    sys.exit(main())
