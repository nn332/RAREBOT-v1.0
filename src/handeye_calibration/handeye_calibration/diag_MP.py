#!/usr/bin/env python3
"""手眼手动调参 + 4点/第5点运动验证 + RViz 同步"""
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

COARSE_RATIO = 0.90
MAX_COMP_ITERS = 6
COMP_TOL_MM = 3.0
COMP_SETTLE_SEC = 2.0
COMP_IMU_DUR = 0.5
COMP_VEL = 0.06
COARSE_VEL = 0.10

EARLY_STOP_MIN_IMPROVE_MM = 0.5
EARLY_STOP_N_TIMES = 2

DEFAULT_CAM = {
    'x': 140.89, 'y': 202.0, 'z': -170.0,
    'pitch': 30.17, 'yaw': 4.64, 'roll': -0.31,
}

PARAM_FILE = os.path.expanduser('~/ros2_ws/handeye_tune_params.json')
IMU_CAL_FILE = os.path.expanduser('~/ros2_ws/imu_cal_rt.json')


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

        # apply_planning_scene 可能不可用，不阻塞启动
        self._apply_scene_available = self.apply_scene_client.wait_for_service(
            timeout_sec=3.0)
        if self._apply_scene_available:
            print('✅ /apply_planning_scene 可用（RViz 同步功能启用）')
        else:
            print('⚠️ /apply_planning_scene 不可用（RViz 同步按钮将无效）')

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

    def tip_realtime(self, q_5, imu_dur=COMP_IMU_DUR):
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
        """让 MoveIt 内部 robot_state 与真实 /joint_states 同步
        解决 RViz 显示停在"目标状态"而不是"当前状态"的问题
        """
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
# 相机控件（支持第5点模式）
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
        self.mode = 'corners'   # 'corners' 或 'fifth'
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
        # 4 角点
        for i, (x, y) in enumerate(self.points):
            cv2.circle(disp, (int(x), int(y)), 6, (0, 0, 255), -1)
            cv2.putText(disp, str(i + 1), (int(x) + 10, int(y) - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        if len(self.points) == 4:
            cv2.polylines(disp, [np.array(self.points, np.int32)],
                          True, (0, 255, 0), 2)
        # 第 5 点（品红色）
        if self.fifth_point is not None:
            fx, fy = self.fifth_point
            cv2.circle(disp, (int(fx), int(fy)), 9, (255, 0, 255), -1)
            cv2.circle(disp, (int(fx), int(fy)), 11, (255, 255, 255), 2)
            cv2.putText(disp, "P5", (int(fx) + 15, int(fy) - 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 255), 2)
        # 模式提示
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
                # 第5点模式
                self.fifth_point = (ox, oy)
                self._render()
                self.fifth_changed.emit(self.fifth_point)
                self.mode = 'corners'   # 完成后自动切回
            else:
                # 4 角点模式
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
        self.corners_mm = None           # 4 角点 base 坐标
        self.fifth_target_mm = None      # 第5点 base 坐标
        self.fifth_point_px = None       # 第5点像素
        self._T_cam_obj = None           # 平板在相机系下位姿（4点 PnP）
        self._stop_flag = False
        self._imu_calibrated = False
        self._imu_sample = None
        self._results = [None, None, None, None, None]   # 5 个槽位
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
        self.setWindowTitle(
            '手眼手动调参（支持第5点 + RViz 同步）')
        self.resize(1270, 950)

        central = QWidget()
        h = QHBoxLayout(central)
        h.setContentsMargins(4, 4, 4, 4)
        h.setSpacing(4)

        # ===== 左侧 =====
        left = QVBoxLayout()
        left.setContentsMargins(0, 0, 0, 0)
        left.setSpacing(3)

        self.cam_widget = CameraWidget()
        self.cam_widget.points_changed.connect(self._on_points_changed)
        self.cam_widget.fifth_changed.connect(self._on_fifth_changed)
        left.addWidget(self.cam_widget, stretch=1)

        # 按钮行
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

        # ===== 右侧 =====
        right_scroll = QScrollArea()
        right_scroll.setWidgetResizable(True)
        right_scroll.setHorizontalScrollBarPolicy(
            Qt.ScrollBarAlwaysOff)
        right_scroll.setStyleSheet('QScrollArea { border: none; }')

        right_inner = QWidget()
        right = QVBoxLayout(right_inner)
        right.setContentsMargins(0, 0, 0, 0)
        right.setSpacing(4)

        # IMU 面板
        grp_imu = QGroupBox('IMU 零位标定')
        l_imu = QVBoxLayout()
        l_imu.setSpacing(3)

        self.imu_status_label = QLabel(
            '🔴 未标定 — 点"采样"后填物理 j2 角度')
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

        # 相机参数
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

        # 矩阵显示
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

        # 运动验证
        grp3 = QGroupBox('运动验证（点1~点4为角点，点5为任意点）')
        l3 = QVBoxLayout()
        l3.setSpacing(4)

        info_label = QLabel(
            f'粗走: 编码器FK + delta_bend补偿, 走'
            f'{int(COARSE_RATIO*100)}%  ·  '
            f'IMU补偿 α={IMU_FILTER_ALPHA}, ≤{MAX_COMP_ITERS}次')
        info_label.setStyleSheet('color:#666; font-size:8pt;')
        info_label.setWordWrap(True)
        l3.addWidget(info_label)

        # 5 个点按钮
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

        # 第5点按钮（品红色）
        self.btn_point5 = QPushButton('▶ 点5')
        self.btn_point5.setStyleSheet(
            'font-size:10pt; background:#ffe4e1; font-weight:bold;')
        self.btn_point5.clicked.connect(
            lambda: self._on_run_one_point(4))
        self.btn_point5.setEnabled(False)
        row_pt.addWidget(self.btn_point5)
        self.point_btns.append(self.btn_point5)

        l3.addLayout(row_pt)

        # 全部执行 / 停止 / RViz 同步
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
            '点击让 MoveIt 内部 robot_state 强制同步到当前真实状态\n'
            '解决 RViz 显示停在"目标位置"的问题')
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
        self.result_display.setMinimumHeight(180)
        self.result_display.setPlainText(
            '单点执行后此处显示结果\n'
            '调完参数后可对同一点再执行验证')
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
        self.statusBar().showMessage(
            '🔴 请先完成 IMU 零位标定')

        self._update_matrix_display()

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
        # 相机帧
        if self.cap.isOpened():
            ret, frame = self.cap.read()
            if ret:
                self.cam_widget.update_frame(frame)
        # ★ 状态栏实时显示当前关节角
        q = self.bridge.get_q_enc_5()
        if q is not None:
            joint_str = '  '.join(
                f'j{i+1}={math.degrees(q[i]):+6.1f}'
                for i in range(5))
            if not self._stop_flag:
                self.statusBar().showMessage(
                    f'当前关节 | {joint_str}')

    # ================================================
    # IMU 标定
    # ================================================
    def _on_imu_sample(self):
        self.statusBar().showMessage('📡 采样中 ...')
        self.btn_imu_sample.setEnabled(False)
        QApplication.processEvents()

        try:
            self.bridge.settle(1.5)
            imu_avg, imu_std = self.bridge.get_imu_pitch_avg(1.5)
            q = self.bridge.get_q_enc_5()
        finally:
            self.btn_imu_sample.setEnabled(True)

        if imu_avg is None or q is None:
            QMessageBox.warning(
                self, '采样失败',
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
        self._set_point_btns_enabled(False)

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
            QMessageBox.warning(
                self, '输入错误', f'无法解析 "{text}"')
            return

        if not (-90.0 <= zero_phys <= 90.0):
            QMessageBox.warning(
                self, '角度超范围', f'{zero_phys:.2f}° 超出 ±90°')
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
            f'Δ={delta:+.3f}°  imu_zero={sample["imu_avg"]:+.3f}°')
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
            'timestamp': time.time(),
            'timestamp_str': time.strftime('%Y-%m-%d %H:%M:%S'),
        }
        try:
            json.dump(cal_data, open(IMU_CAL_FILE, 'w'),
                      indent=2, ensure_ascii=False)
        except Exception as e:
            print(f'[警告] 保存失败：{e}')

        print(f'\n═════ IMU 标定完成 ═════')
        print(f'  imu_zero  = {sample["imu_avg"]:+.4f}°')
        print(f'  zero_phys = {zero_phys:+.3f}°')
        print(f'  j2_enc    = {j2_enc:+.3f}°')
        print(f'  Δ(物理-编码器) = {delta:+.3f}°')
        print(f'════════════════════════\n')

    def _set_point_btns_enabled(self, enabled):
        for btn in self.point_btns[:4]:
            btn.setEnabled(enabled)
        # 第5点按钮单独判断
        self.btn_point5.setEnabled(
            enabled and self.fifth_target_mm is not None)

    # ================================================
    # 相机参数 / 点选
    # ================================================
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
            QMessageBox.warning(
                self, '提示',
                '请先点选 4 个角点，才能计算平板平面')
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
            QMessageBox.warning(
                self, '第5点计算失败',
                '无法通过 4 点 PnP 平面反推此像素\n'
                '请重新点选 4 个角点')
            self.cam_widget.fifth_point = None
            self.cam_widget._render()
            return

        self.fifth_target_mm = target_m * 1000.0
        # 更新显示（追加到 P4 之后）
        self._recompute_targets_display()
        self.btn_point5.setEnabled(self._imu_calibrated)
        self.statusBar().showMessage(
            f'🎯 第5点已选：'
            f'({self.fifth_target_mm[0]:+.1f}, '
            f'{self.fifth_target_mm[1]:+.1f}, '
            f'{self.fifth_target_mm[2]:+.1f}) mm')

    def _pixel_to_base_on_plane(self, u, v):
        """通过 4 点 PnP 得到的平板位姿，把像素 (u,v) 反推为 base 坐标
        原理：相机光心 → 像素射线，与平板平面求交点，再转 base
        """
        if self._T_cam_obj is None:
            return None

        K_inv = np.linalg.inv(K)
        p_norm = K_inv @ np.array([u, v, 1.0])
        d_cam = p_norm / np.linalg.norm(p_norm)

        R_cam_obj = self._T_cam_obj[:3, :3]
        t_cam_obj = self._T_cam_obj[:3, 3]
        n_cam = R_cam_obj[:, 2]   # 平板法向（相机系）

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
        # 用户改动 4 点时，第5点要重算（因为平板平面位姿可能变了）
        if self.fifth_point_px is not None:
            # 先清掉第5点结果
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
            self._T_cam_obj = T_cam_obj   # ★ 保存供第5点用

            T_base_obj = T_base_cam @ T_cam_obj
            R_bo = T_base_obj[:3, :3]
            t_bo = T_base_obj[:3, 3]
            corners_m = (R_bo @ (objp.T / 1000.0)).T + t_bo
            self.corners_mm = corners_m * 1000.0

            # 如果有第5点，重算 base 坐标
            if self.fifth_point_px is not None:
                target_m = self._pixel_to_base_on_plane(
                    self.fifth_point_px[0], self.fifth_point_px[1])
                if target_m is not None:
                    self.fifth_target_mm = target_m * 1000.0
                    self.btn_point5.setEnabled(self._imu_calibrated)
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
                f'P{i+1}:({c[0]:+7.1f},{c[1]:+7.1f},'
                f'{c[2]:+7.1f})')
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

    # ================================================
    # ★ RViz 同步
    # ================================================
    def _on_sync_rviz(self):
        ok, msg = self.bridge.sync_planning_scene_to_current()
        if ok:
            self.statusBar().showMessage(
                f'🔄 RViz 已同步到当前状态（{msg}）')
            print(f'[RViz同步] 成功：{msg}')
        else:
            self.statusBar().showMessage(f'⚠️ RViz 同步失败：{msg}')
            print(f'[RViz同步] 失败：{msg}')

    # ================================================
    # 单点执行
    # ================================================
    def _on_run_one_point(self, idx):
        if not self._imu_calibrated:
            QMessageBox.warning(
                self, '未标定', '请先完成 IMU 标定')
            return
        if idx == 4:
            if self.fifth_target_mm is None:
                QMessageBox.warning(
                    self, '提示', '请先点选第5点')
                return
        else:
            if self.corners_mm is None:
                QMessageBox.warning(
                    self, '提示', '请先点选 4 点')
                return

        self._stop_flag = False
        self._set_point_btns_enabled(False)
        self.btn_start.setEnabled(False)
        self.btn_stop.setEnabled(True)

        try:
            self.statusBar().showMessage(
                f'▶ 点{idx+1} 执行中 ...')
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
        if not self._imu_calibrated:
            QMessageBox.warning(
                self, '未标定', '请先完成 IMU 标定')
            return
        if self.corners_mm is None:
            QMessageBox.warning(
                self, '提示', '请先点选 4 点')
            return

        n_points = 5 if self.fifth_target_mm is not None else 4
        if not self._confirm(
                '确认依次执行',
                f'将依次执行点1~点{n_points}'
                f'{"" if n_points == 4 else "（含第5点）"}\n'
                f'每点：粗走{int(COARSE_RATIO*100)}% → '
                f'IMU迭代补偿（<{COMP_TOL_MM}mm）\n'
                f'每点前仍会弹窗确认。\n\n是否开始？'):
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

    def _test_one_point(self, idx):
        if idx == 4:
            p_target = self.fifth_target_mm + np.array(
                [0.0, 0.0, CORNER_LIFT_MM])
            point_label = "点5(任意点)"
        else:
            p_target = self.corners_mm[idx] + np.array(
                [0.0, 0.0, CORNER_LIFT_MM])
            point_label = f"点{idx+1}"

        result = {
            'idx': idx,
            'point_label': point_label,
            'p_visual': p_target.tolist(),
            'p_start_phys': None,
            'p_start_enc': None,
            'delta_bend_start': None,
            'p_coarse_target': None,
            'p_coarse_enc_target': None,
            'p_after_coarse': None,
            'p_after_comp': None,
            'history': [],
            'skipped': False,
            'error': None,
        }

        q_seed = self.bridge.get_q_enc_5()
        if q_seed is None:
            result['error'] = 'no joint_states'
            return result

        p_start_real = self.bridge.tip_realtime_fresh(imu_dur=1.0)
        p_start_enc = self.bridge.tip_urdf(q_seed)
        if p_start_real is None or p_start_enc is None:
            result['error'] = 'start FK failed'
            return result

        p_start_real_mm = p_start_real * 1000.0
        p_start_enc_mm = p_start_enc * 1000.0
        delta_bend_start = p_start_real_mm - p_start_enc_mm

        result['p_start_phys'] = p_start_real_mm.tolist()
        result['p_start_enc'] = p_start_enc_mm.tolist()
        result['delta_bend_start'] = delta_bend_start.tolist()

        p_start_m = p_start_real
        p_target_m = p_target / 1000.0

        p_coarse_real_m = p_start_m + COARSE_RATIO * (p_target_m - p_start_m)
        p_coarse_mm = p_coarse_real_m * 1000.0

        p_coarse_enc_m = p_coarse_real_m - delta_bend_start / 1000.0
        p_coarse_enc_mm = p_coarse_enc_m * 1000.0

        result['p_coarse_target'] = p_coarse_mm.tolist()
        result['p_coarse_enc_target'] = p_coarse_enc_mm.tolist()

        coarse_dist = float(np.linalg.norm(p_coarse_mm - p_start_real_mm))

        if not self._confirm(
                f'{point_label}  粗走（走 {int(COARSE_RATIO*100)}%）',
                f'  ── 视觉目标 (mm) ──\n'
                f'  ({p_target[0]:+.1f}, '
                f'{p_target[1]:+.1f}, {p_target[2]:+.1f})\n\n'
                f'  ── 物理起点 (IMU, mm) ──\n'
                f'  ({p_start_real_mm[0]:+.1f}, '
                f'{p_start_real_mm[1]:+.1f}, '
                f'{p_start_real_mm[2]:+.1f})\n'
                f'  Δbend: ({delta_bend_start[0]:+.1f}, '
                f'{delta_bend_start[1]:+.1f}, '
                f'{delta_bend_start[2]:+.1f})\n\n'
                f'  ── 粗走物理目标 (mm) ──\n'
                f'  ({p_coarse_mm[0]:+.1f}, {p_coarse_mm[1]:+.1f}, '
                f'{p_coarse_mm[2]:+.1f})\n'
                f'  ── IK 编码器目标 (mm) ──\n'
                f'  ({p_coarse_enc_mm[0]:+.1f}, '
                f'{p_coarse_enc_mm[1]:+.1f}, '
                f'{p_coarse_enc_mm[2]:+.1f})\n'
                f'  距离: {coarse_dist:.1f}mm\n\n'
                f'是否执行粗走？'):
            result['skipped'] = True
            return result

        self.statusBar().showMessage(
            f'  {point_label} 粗走：规划 ...')
        traj = self.bridge.plan_to_encoder(
            p_coarse_enc_m, q_seed,
            vel=COARSE_VEL, acc=0.10)
        if traj is None:
            result['error'] = 'coarse plan failed'
            QMessageBox.warning(self, '规划失败', '粗走规划失败')
            # 规划失败，同步 RViz 回 current
            self.bridge.sync_planning_scene_to_current()
            return result

        self.statusBar().showMessage(
            f'  {point_label} 粗走：执行 ...')
        if not self.bridge.execute_traj_blocking(traj, timeout=90.0):
            result['error'] = 'coarse exec failed'
            self.bridge.sync_planning_scene_to_current()
            return result

        self.statusBar().showMessage(
            f'  {point_label} 粗走：等稳定 ...')
        self.bridge.settle(COMP_SETTLE_SEC)

        q_after = self.bridge.get_q_enc_5()
        p_real = self.bridge.tip_realtime(q_after, imu_dur=1.0)
        if p_real is None:
            result['error'] = 'realtime IMU failed'
            return result
        p_real_mm = p_real * 1000.0
        result['p_after_coarse'] = p_real_mm.tolist()

        e_coarse = p_real_mm - p_target
        err_coarse = float(np.linalg.norm(e_coarse))

        print(f'\n═ {point_label} 粗走后 ═')
        print(f'  偏差 e = {e_coarse.round(1)}  '
              f'|e|={err_coarse:.1f}mm')

        if not self._confirm(
                f'{point_label}  迭代补偿',
                f'粗走到位（含 delta_bend 补偿）。\n\n'
                f'  实际:({p_real_mm[0]:+7.1f},'
                f'{p_real_mm[1]:+7.1f},{p_real_mm[2]:+7.1f})\n'
                f'  目标:({p_target[0]:+7.1f},'
                f'{p_target[1]:+7.1f},{p_target[2]:+7.1f})\n'
                f'  偏差:({e_coarse[0]:+7.1f},'
                f'{e_coarse[1]:+7.1f},{e_coarse[2]:+7.1f})  '
                f'|e|={err_coarse:.1f}mm\n\n'
                f'  迭代≤{MAX_COMP_ITERS}次，'
                f'收敛 <{COMP_TOL_MM}mm\n'
                f'  正常收敛到 3~6mm 后就会停\n\n'
                f'是否开始补偿？'):
            return result

        flip = self.flip_compensation.isChecked()
        if flip:
            print(f'  ⚠️ 反向补偿已启用')

        p_final, history = self._do_compensate_iterative(
            p_target, max_iter=MAX_COMP_ITERS,
            tol_mm=COMP_TOL_MM, flip=flip)

        result['history'] = history
        if p_final is not None:
            p_final_mm = p_final * 1000.0
            result['p_after_comp'] = p_final_mm.tolist()
            e_final = p_final_mm - p_target
            print(f'[{point_label} 最终] '
                  f'|e|={np.linalg.norm(e_final):.1f}mm  '
                  f'迭代 {len(history)} 次')

        return result

    def _do_compensate_iterative(self, p_target_mm, max_iter=6,
                                  tol_mm=3.0, flip=False):
        p_target = np.array(p_target_mm, dtype=np.float64)
        history = []
        prev_err = float('inf')
        not_improved_count = 0

        print(f'\n  ┌ 迭代补偿（<{tol_mm}mm，≤{max_iter}次）───')

        for it in range(max_iter):
            p_real = self.bridge.tip_realtime_fresh(
                imu_dur=COMP_IMU_DUR)
            if p_real is None:
                print(f'  │ ❌ IMU 读取失败')
                return None, history
            p_real_mm = p_real * 1000.0

            q_now = self.bridge.get_q_enc_5()
            if q_now is None:
                return None, history

            p_enc = self.bridge.tip_urdf(q_now)
            if p_enc is None:
                return None, history
            p_enc_mm = p_enc * 1000.0

            delta_bend = p_real_mm - p_enc_mm

            e = p_real_mm - p_target
            err = float(np.linalg.norm(e))

            improvement = prev_err - err if it > 0 else 999.0

            history.append({
                'iter': it + 1,
                'p_mm': p_real_mm.tolist(),
                'p_enc_mm': p_enc_mm.tolist(),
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

        p_final = self.bridge.tip_realtime_fresh(imu_dur=1.0)
        if p_final is not None:
            p_final_mm = p_final * 1000.0
            e = p_final_mm - p_target
            history.append({
                'iter': max_iter + 1,
                'p_mm': p_final_mm.tolist(),
                'e_mm': e.tolist(),
                'err_mm': float(np.linalg.norm(e)),
            })
        print(f'  └─── 达最大迭代 ───\n')
        return p_final, history

    def _show_summary(self):
        if all(r is None for r in self._results):
            self.result_display.setPlainText(
                '单点执行后此处显示结果\n'
                '调完参数后可对同一点再执行验证')
            return

        lines = ['═══ 运动结果 ═══', '']
        lines.append(
            f'{"点":<6}{"视觉目标":<22}{"到位":<22}'
            f'{"偏差":<20}|e| 迭代')
        lines.append('-' * 100)

        valid_errs = []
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
            p_f = (r.get('p_after_comp')
                   or r.get('p_after_coarse'))
            if p_f is None:
                continue
            e = np.array(p_f) - np.array(p_t)
            valid_errs.append(e)
            n_iter = len(r.get('history', []))
            lbl = r.get('point_label', f'P{i+1}')
            lines.append(
                f'{lbl:<6}'
                f'({p_t[0]:+6.1f},{p_t[1]:+6.1f},{p_t[2]:+6.1f}) '
                f'({p_f[0]:+6.1f},{p_f[1]:+6.1f},{p_f[2]:+6.1f}) '
                f'({e[0]:+5.1f},{e[1]:+5.1f},{e[2]:+5.1f}) '
                f'{np.linalg.norm(e):4.1f} {n_iter}')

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
        '本次新增：\n'
        '① 第5点支持（平板任意点）\n'
        '② RViz 关节同步\n\n'
        '第5点用法：\n'
        '  1. 先点选 4 个角点（得到平板平面位姿）\n'
        '  2. 点"🎯 点选第5点"按钮\n'
        '  3. 在画面上点一下平板的任意位置\n'
        '  4. 程序会自动反推 base 坐标并启用"▶ 点5"\n\n'
        'RViz 同步用法：\n'
        '  · 状态栏实时显示当前 5 个关节角\n'
        '  · 点"🔄 RViz同步"按钮强制 MoveIt 内部状态\n'
        '    回到当前真实状态（解决 RViz 停在目标位置）')

    return _qt_app.exec_()


if __name__ == '__main__':
    sys.exit(main())
