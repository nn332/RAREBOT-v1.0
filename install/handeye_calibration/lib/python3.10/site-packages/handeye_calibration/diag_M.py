#!/usr/bin/env python3
"""手眼矩阵手动调参工具（六参数完整诊断）

功能：
- 相机参数可视化调节（X/Y/Z 平移 + pitch/yaw/roll 姿态）
- 点选 4 点实时反推 base 坐标
- 6 个参数各自偏差 + 调参建议
- 关节 Jog + 末端对比验证
- 保存最终 T_BASE_CAM
"""
"""手眼矩阵手动调参工具（六参数完整诊断）"""
import os

# ============================================================
# ★★★ Qt 插件冲突修复：必须放在最开头 ★★★
# ============================================================
os.environ.setdefault('QT_QPA_PLATFORM', 'xcb')
# 强制 Qt 只用系统插件，不加载 cv2 自带的
os.environ['QT_QPA_PLATFORM_PLUGIN_PATH'] = \
    '/usr/lib/x86_64-linux-gnu/qt5/plugins'

import sys

# ★ 先创建 QApplication（关键！）
# PyQt5 先占 Qt 框架，后面 import cv2 时不会再加载自己的插件
from PyQt5.QtWidgets import QApplication
_qt_app = QApplication.instance()
if _qt_app is None:
    _qt_app = QApplication(sys.argv)

# ============================================================
# 现在可以安全 import 其他所有东西
# ============================================================
import time
import math
import json
import threading

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetPositionIK, GetPositionFK, GetMotionPlan
from moveit_msgs.msg import Constraints, JointConstraint
from moveit_msgs.msg import MotionPlanRequest, WorkspaceParameters
from moveit_msgs.action import ExecuteTrajectory
from rclpy.action import ActionClient

# ★ cv2 放在 QApplication 之后 import
import cv2
import numpy as np

from PyQt5.QtWidgets import (
    QMainWindow, QWidget, QLabel, QPushButton,
    QDoubleSpinBox, QVBoxLayout, QHBoxLayout, QGridLayout,
    QGroupBox, QComboBox, QMessageBox
)
from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QThread
from PyQt5.QtGui import QImage, QPixmap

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
GROUP_NAME = 'arm'
BASE_FRAME = 'base_link'

# 物体顶面尺寸（mm），匹配你的抓取目标
OBJ_W_MM = 900.0
OBJ_L_MM = 450.0

DEFAULT_CAM_PARAMS = {
    'x': 140.0, 'y': 202.0, 'z': -170.0,
    'pitch': 32.0, 'yaw': 4.5, 'roll': 0.0,
}


def make_T_base_cam(params):
    """物理参数 → T_BASE_CAM

    params: x,y,z (mm), pitch(光轴下倾), yaw(光轴方位), roll(绕光轴)
    """
    x, y, z = params['x'], params['y'], params['z']
    p = math.radians(params['pitch'])
    yw = math.radians(params['yaw'])
    r = math.radians(params['roll'])

    # 光轴（相机 z 轴）：从 +X 水平方向，向下倾斜 p，再绕 base Z 转 yw
    z_cam = np.array([
        math.cos(p) * math.cos(yw),
        math.cos(p) * math.sin(yw),
        -math.sin(p),
    ])
    z_cam /= np.linalg.norm(z_cam)

    # 无 roll 的相机 x 轴（图像向右）
    up_ref = np.array([0.0, 0.0, 1.0])
    x0 = np.cross(z_cam, up_ref)
    if np.linalg.norm(x0) < 0.1:
        up_ref = np.array([1.0, 0.0, 0.0])
        x0 = np.cross(z_cam, up_ref)
    x0 /= np.linalg.norm(x0)

    # 无 roll 的相机 y 轴（图像向下）
    y0 = np.cross(z_cam, x0)
    y0 /= np.linalg.norm(y0)

    R_base_noroll = np.column_stack([x0, y0, z_cam])

    # 绕光轴 roll
    R_roll = np.array([
        [math.cos(r), -math.sin(r), 0.0],
        [math.sin(r),  math.cos(r), 0.0],
        [0.0,          0.0,         1.0],
    ])
    R_cam = R_base_noroll @ R_roll

    T = np.eye(4)
    T[:3, :3] = R_cam
    T[:3, 3] = [x / 1000.0, y / 1000.0, z / 1000.0]
    return T


# ============================================================
# ROS 桥（独立线程 spin）
# ============================================================
class ROSBridge:
    def __init__(self):
        rclpy.init()
        self.node = Node('handeye_tuner')

        self.latest_joints = None
        self.node.create_subscription(
            JointState, '/joint_states', self._joint_cb, 10)

        self.fk_client = self.node.create_client(
            GetPositionFK, '/compute_fk')
        self.ik_client = self.node.create_client(
            GetPositionIK, '/compute_ik')
        self.plan_client = self.node.create_client(
            GetMotionPlan, '/plan_kinematic_path')
        self.exec_client = ActionClient(
            self.node, ExecuteTrajectory, '/execute_trajectory')

        # 独立线程 spin
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)
        self._running = True
        self._spin_thread = threading.Thread(
            target=self._spin_loop, daemon=True)
        self._spin_thread.start()

        # 等服务
        for name, c in [
            ('/compute_fk', self.fk_client),
            ('/compute_ik', self.ik_client),
            ('/plan_kinematic_path', self.plan_client),
        ]:
            if not c.wait_for_service(timeout_sec=10.0):
                raise RuntimeError(f'{name} 不可用')
        if not self.exec_client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('/execute_trajectory 不可用')

        # 等 joint_states
        t0 = time.time()
        while self.latest_joints is None and time.time() - t0 < 5.0:
            time.sleep(0.05)
        if self.latest_joints is None:
            raise RuntimeError('/joint_states 未就绪')

    def _spin_loop(self):
        while self._running and rclpy.ok():
            try:
                self.executor.spin_once(timeout_sec=0.05)
            except Exception:
                break

    def _joint_cb(self, msg):
        self.latest_joints = msg

    def _wait_future(self, fut, timeout=3.0):
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            time.sleep(0.005)
        return fut.done()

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
        if not self._wait_future(fut, 3.0):
            return None
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        pose = r.pose_stamped[0].pose
        x, y, z, w = (pose.orientation.x, pose.orientation.y,
                      pose.orientation.z, pose.orientation.w)
        R = np.array([
            [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
            [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
            [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)],
        ])
        return R, np.array([pose.position.x,
                             pose.position.y,
                             pose.position.z])

    def get_tip_pose(self, q_5=None):
        if q_5 is None:
            q_5 = self.get_q_enc_5()
        if q_5 is None:
            return None
        res = self.fk_link6(q_5)
        if res is None:
            return None
        R6, p6 = res
        return R6 @ TOOL_T + p6, R6

    def plan_and_execute(self, q_target_5, vel=0.10, acc=0.10,
                          timeout=30.0):
        req = GetMotionPlan.Request()
        mpr = MotionPlanRequest()
        mpr.group_name = GROUP_NAME
        mpr.num_planning_attempts = 5
        mpr.allowed_planning_time = 5.0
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
        for name, pos in zip(JOINT_NAMES + ['j6'],
                              list(q_target_5) + [0.0]):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(pos)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            jcs.append(jc)
        c = Constraints()
        c.joint_constraints = jcs
        mpr.goal_constraints = [c]
        req.motion_plan_request = mpr

        fut = self.plan_client.call_async(req)
        if not self._wait_future(fut, 10.0):
            return False, '规划超时'
        r = fut.result()
        if r is None or r.motion_plan_response.error_code.val != 1:
            return False, '规划失败'
        traj = r.motion_plan_response.trajectory

        goal = ExecuteTrajectory.Goal()
        goal.trajectory = traj
        send_fut = self.exec_client.send_goal_async(goal)
        if not self._wait_future(send_fut, 10.0):
            return False, '发送goal超时'
        gh = send_fut.result()
        if gh is None or not gh.accepted:
            return False, 'goal被拒绝'
        res_fut = gh.get_result_async()
        if not self._wait_future(res_fut, timeout):
            return False, '执行超时'
        rw = res_fut.result()
        if rw is None or rw.result.error_code.val != 1:
            return False, '执行失败'
        return True, ''

    def shutdown(self):
        self._running = False
        time.sleep(0.1)
        try:
            self.node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass


# ============================================================
# 相机图像标签
# ============================================================
class CameraImageLabel(QLabel):
    points_changed = pyqtSignal(list)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(640, 480)
        self.setStyleSheet("background-color: black;")
        self.points = []
        self.current_frame = None
        self._scale = 1.0
        self._offset_x = 0
        self._offset_y = 0

    def set_frame(self, frame):
        self.current_frame = frame
        self._update_display()

    def _update_display(self):
        if self.current_frame is None:
            return
        h, w = self.current_frame.shape[:2]
        disp = self.current_frame.copy()
        for i, (x, y) in enumerate(self.points):
            cv2.circle(disp, (int(x), int(y)), 6, (0, 0, 255), -1)
            cv2.putText(disp, str(i + 1), (int(x) + 10, int(y) - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        if len(self.points) == 4:
            cv2.polylines(disp, [np.array(self.points, np.int32)],
                          True, (0, 255, 0), 2)

        lw, lh = self.width(), self.height()
        scale = min(lw / w, lh / h)
        nw, nh = int(w * scale), int(h * scale)
        resized = cv2.resize(disp, (nw, nh))
        rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
        rgb_copy = np.ascontiguousarray(rgb)
        qimg = QImage(rgb_copy.data, nw, nh, 3 * nw,
                      QImage.Format_RGB888).copy()
        self.setPixmap(QPixmap.fromImage(qimg))
        self._scale = scale
        self._offset_x = (lw - nw) // 2
        self._offset_y = (lh - nh) // 2

    def mousePressEvent(self, event):
        if self.current_frame is None:
            return
        pos = event.pos()
        orig_x = (pos.x() - self._offset_x) / self._scale
        orig_y = (pos.y() - self._offset_y) / self._scale
        h, w = self.current_frame.shape[:2]
        if not (0 <= orig_x < w and 0 <= orig_y < h):
            return
        if event.button() == Qt.LeftButton:
            if len(self.points) < 4:
                self.points.append((orig_x, orig_y))
            else:
                self.points = [(orig_x, orig_y)]
        elif event.button() == Qt.RightButton:
            if self.points:
                self.points.pop()
        self._update_display()
        self.points_changed.emit(self.points)

    def clear_points(self):
        self.points = []
        self._update_display()
        self.points_changed.emit(self.points)


# ============================================================
# Jog 工作线程
# ============================================================
class JogWorker(QThread):
    finished_signal = pyqtSignal(bool, str)

    def __init__(self, bridge, delta_q):
        super().__init__()
        self.bridge = bridge
        self.delta_q = delta_q

    def run(self):
        try:
            q_cur = self.bridge.get_q_enc_5()
            if q_cur is None:
                self.finished_signal.emit(False, '无 joint_states')
                return
            q_target = q_cur + self.delta_q
            ok, msg = self.bridge.plan_and_execute(
                q_target, vel=0.10, acc=0.10, timeout=20.0)
            self.finished_signal.emit(ok, msg)
        except Exception as e:
            self.finished_signal.emit(False, str(e))


# ============================================================
# 主窗口
# ============================================================
class MainWindow(QMainWindow):
    def __init__(self, bridge):
        super().__init__()
        self.bridge = bridge
        self.cam_params = dict(DEFAULT_CAM_PARAMS)
        self._last_corners_mm = None
        self._last_pnp_err = None
        self.jog_worker = None

        self._build_ui()
        self._start_timers()
        self._update_status()
        self._compute_visual_targets()

    def _build_ui(self):
        self.setWindowTitle('手眼矩阵手动调参工具')
        self.resize(1400, 1000)

        top = QWidget()
        main_h = QHBoxLayout(top)

        # --- 左侧图像 ---
        left = QVBoxLayout()
        self.img_label = CameraImageLabel()
        self.img_label.points_changed.connect(self._on_points_changed)
        left.addWidget(self.img_label, stretch=1)

        btn_row = QHBoxLayout()
        btn_clear = QPushButton('清空点选')
        btn_clear.clicked.connect(self.img_label.clear_points)
        btn_row.addWidget(btn_clear)
        btn_save_frame = QPushButton('保存当前帧')
        btn_save_frame.clicked.connect(self._save_frame)
        btn_row.addWidget(btn_save_frame)
        left.addLayout(btn_row)

        main_h.addLayout(left, stretch=3)

        # --- 右侧参数 ---
        right = QVBoxLayout()

        cam_group = QGroupBox('相机矩阵参数 T_BASE_CAM')
        cam_layout = QGridLayout()
        self.cam_spinboxes = {}
        params_def = [
            ('x',     'X (mm)',              -300, 300, 0.5),
            ('y',     'Y (mm)',              -300, 300, 0.5),
            ('z',     'Z (mm)',              -400, 100, 0.5),
            ('pitch', '光轴下倾角 pitch (°)', -90, 90,  0.5),
            ('yaw',   '光轴方位 yaw (°)',    -180, 180, 0.5),
            ('roll',  '相机 roll (°)',       -30, 30,   0.5),
        ]
        for i, (key, label, lo, hi, step) in enumerate(params_def):
            cam_layout.addWidget(QLabel(label), i, 0)
            sb = QDoubleSpinBox()
            sb.setRange(lo, hi)
            sb.setSingleStep(step)
            sb.setDecimals(2)
            sb.setValue(self.cam_params[key])
            sb.valueChanged.connect(
                lambda v, k=key: self._on_cam_param_changed(k, v))
            cam_layout.addWidget(sb, i, 1)
            self.cam_spinboxes[key] = sb
        cam_group.setLayout(cam_layout)
        right.addWidget(cam_group)

        pts_group = QGroupBox('视觉反推 base 坐标 & 六参数诊断')
        pts_layout = QVBoxLayout()
        self.pts_display = QLabel('（需先点选 4 点）')
        self.pts_display.setStyleSheet(
            "font-family: monospace; font-size: 10pt;")
        self.pts_display.setWordWrap(True)
        self.pts_display.setAlignment(Qt.AlignTop | Qt.AlignLeft)
        self.pts_display.setTextInteractionFlags(
            Qt.TextSelectableByMouse)
        pts_layout.addWidget(self.pts_display)
        pts_group.setLayout(pts_layout)
        right.addWidget(pts_group, stretch=1)

        cmp_group = QGroupBox('视觉目标 vs 机器人末端')
        cmp_layout = QVBoxLayout()
        self.cmp_display = QLabel('（点选 4 点后点击下方按钮）')
        self.cmp_display.setStyleSheet(
            "font-family: monospace; font-size: 10pt;")
        self.cmp_display.setWordWrap(True)
        self.cmp_display.setAlignment(Qt.AlignTop | Qt.AlignLeft)
        self.cmp_display.setTextInteractionFlags(
            Qt.TextSelectableByMouse)
        cmp_layout.addWidget(self.cmp_display)
        btn_cmp = QPushButton('取当前末端位姿对比')
        btn_cmp.clicked.connect(self._compare_with_robot)
        cmp_layout.addWidget(btn_cmp)
        cmp_group.setLayout(cmp_layout)
        right.addWidget(cmp_group, stretch=1)

        act_row = QHBoxLayout()
        btn_save = QPushButton('💾 保存矩阵')
        btn_save.clicked.connect(self._save_matrix)
        act_row.addWidget(btn_save)
        btn_reset = QPushButton('🔄 重置参数')
        btn_reset.clicked.connect(self._reset_params)
        act_row.addWidget(btn_reset)
        right.addLayout(act_row)

        main_h.addLayout(right, stretch=2)

        # --- 底部 Jog ---
        bottom = QWidget()
        bottom_v = QVBoxLayout(bottom)

        jog_group = QGroupBox('关节 Jog')
        jog_v = QVBoxLayout()
        step_row = QHBoxLayout()
        step_row.addWidget(QLabel('步长:'))
        self.jog_step = QComboBox()
        self.jog_step.addItems(['0.5°', '1.0°', '2.0°', '5.0°'])
        self.jog_step.setCurrentIndex(1)
        step_row.addWidget(self.jog_step)
        step_row.addStretch()
        jog_v.addLayout(step_row)

        jog_grid = QGridLayout()
        for i, name in enumerate(JOINT_NAMES):
            jog_grid.addWidget(QLabel(name), 0, i * 3)
            btn_m = QPushButton('-')
            btn_m.clicked.connect(
                lambda _, idx=i: self._jog_joint(idx, -1))
            jog_grid.addWidget(btn_m, 0, i * 3 + 1)
            btn_p = QPushButton('+')
            btn_p.clicked.connect(
                lambda _, idx=i: self._jog_joint(idx, +1))
            jog_grid.addWidget(btn_p, 0, i * 3 + 2)
        jog_v.addLayout(jog_grid)
        jog_group.setLayout(jog_v)
        bottom_v.addWidget(jog_group)

        self.status_label = QLabel('就绪')
        self.status_label.setStyleSheet(
            "color: #444; font-family: monospace; font-size: 10pt;")
        bottom_v.addWidget(self.status_label)

        final = QWidget()
        fv = QVBoxLayout(final)
        fv.addWidget(top, stretch=5)
        fv.addWidget(bottom, stretch=1)
        self.setCentralWidget(final)

    def _start_timers(self):
        self.cap = cv2.VideoCapture(0)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

        self.cam_timer = QTimer()
        self.cam_timer.timeout.connect(self._update_camera)
        self.cam_timer.start(50)

        self.status_timer = QTimer()
        self.status_timer.timeout.connect(self._update_status)
        self.status_timer.start(200)

    def _update_camera(self):
        if not self.cap.isOpened():
            return
        ret, frame = self.cap.read()
        if ret:
            self.img_label.set_frame(frame)

    def _update_status(self):
        if self.bridge.latest_joints is None:
            self.status_label.setText('⚠️ 无 /joint_states')
            return
        q = self.bridge.get_q_enc_5()
        if q is None:
            return
        joints_str = '  '.join(
            f'{n}={math.degrees(q[i]):+.1f}°'
            for i, n in enumerate(JOINT_NAMES))
        tip = self.bridge.get_tip_pose(q)
        if tip is None:
            self.status_label.setText(f'{joints_str}  |  FK失败')
            return
        p_tip, _ = tip
        self.status_label.setText(
            f'{joints_str}  |  末端: '
            f'({p_tip[0]*1000:+.1f}, {p_tip[1]*1000:+.1f}, '
            f'{p_tip[2]*1000:+.1f}) mm')

    def _on_cam_param_changed(self, key, value):
        self.cam_params[key] = value
        self._compute_visual_targets()

    def _on_points_changed(self, points):
        self._compute_visual_targets()

    def _compute_visual_targets(self):
        """计算 4 点 base 坐标 + 六参数完整诊断"""
        pts = self.img_label.points
        if len(pts) < 4:
            self.pts_display.setText('（需先点选 4 点）')
            self.cmp_display.setText('（点选 4 点后点击下方按钮）')
            self._last_corners_mm = None
            return

        try:
            T_base_cam = make_T_base_cam(self.cam_params)
            w = OBJ_W_MM
            l = OBJ_L_MM
            objp = np.array([
                [-w/2, -l/2, 0], [w/2, -l/2, 0],
                [w/2,  l/2,  0], [-w/2, l/2,  0],
            ], dtype=np.float32)
            pts_arr = np.array(pts, dtype=np.float32)
            ok, rvec, tvec = cv2.solvePnP(
                objp, pts_arr, K, DIST, flags=cv2.SOLVEPNP_SQPNP)
            if not ok:
                self.pts_display.setText('❌ PnP 失败')
                return
            rvec, tvec = cv2.solvePnPRefineLM(
                objp, pts_arr, K, DIST, rvec, tvec)
            R_co, _ = cv2.Rodrigues(rvec)
            T_cam_obj = np.eye(4)
            T_cam_obj[:3, :3] = R_co
            T_cam_obj[:3, 3] = tvec.flatten() / 1000.0
            T_base_obj = T_base_cam @ T_cam_obj

            R_bo = T_base_obj[:3, :3]
            t_bo = T_base_obj[:3, 3]
            corners_m = (R_bo @ (objp.T / 1000.0)).T + t_bo
            corners_mm = corners_m * 1000.0

            proj, _ = cv2.projectPoints(objp, rvec, tvec, K, DIST)
            errs = np.linalg.norm(pts_arr - proj.reshape(-1, 2), axis=1)

            # ============================================
            # 完整六参数诊断
            # ============================================
            # 角点约定：
            # P1(-w/2,-l/2)  P2(+w/2,-l/2)  P3(+w/2,+l/2)  P4(-w/2,+l/2)
            P1 = corners_mm[0]
            P2 = corners_mm[1]
            P3 = corners_mm[2]
            P4 = corners_mm[3]

            # 1) 平面法向倾斜（综合）
            c = corners_mm.mean(axis=0)
            _, _, vh = np.linalg.svd(corners_mm - c)
            n_plane = vh[2]
            if n_plane[2] < 0:
                n_plane = -n_plane
            tilt_total_deg = math.degrees(
                math.acos(np.clip(n_plane @ np.array([0, 0, 1]), -1, 1)))

            # 2) 绕 X 轴倾斜（pitch 偏差）
            x_at_X_large = (P3[0] + P2[0]) / 2   # 后侧 X 大
            x_at_X_small = (P1[0] + P4[0]) / 2   # 前侧 X 小
            z_at_X_large = (P3[2] + P2[2]) / 2
            z_at_X_small = (P1[2] + P4[2]) / 2
            x_span_axis = abs(x_at_X_large - x_at_X_small)
            x_z_gradient = ((z_at_X_large - z_at_X_small) / x_span_axis
                            if x_span_axis > 1 else 0.0)
            pitch_gradient_deg = math.degrees(math.atan(x_z_gradient))

            # 3) 绕 Y 轴倾斜（roll 偏差）
            y_at_Y_large = (P4[1] + P3[1]) / 2   # 左侧 Y 大
            y_at_Y_small = (P1[1] + P2[1]) / 2   # 右侧 Y 小
            z_at_Y_large = (P4[2] + P3[2]) / 2
            z_at_Y_small = (P1[2] + P2[2]) / 2
            y_span_axis = abs(y_at_Y_large - y_at_Y_small)
            y_z_gradient = ((z_at_Y_large - z_at_Y_small) / y_span_axis
                            if y_span_axis > 1 else 0.0)
            roll_gradient_deg = math.degrees(math.atan(y_z_gradient))

            # 4) 三轴跨度
            xs = corners_mm[:, 0]
            ys = corners_mm[:, 1]
            zs = corners_mm[:, 2]
            x_span_total = float(xs.max() - xs.min())
            y_span_total = float(ys.max() - ys.min())
            z_span_total = float(zs.max() - zs.min())

            # 5) XY 比例（说明距离/pitch）
            xy_ratio = (x_span_total / y_span_total
                        if y_span_total > 1 else 0.0)
            xy_ratio_target = OBJ_W_MM / OBJ_L_MM
            xy_ratio_err = abs(xy_ratio - xy_ratio_target)

            # 6) 工作区
            cx, cy, cz = c
            in_workspace = (
                1000 <= cx <= 1600
                and -400 <= cy <= 600
                and -700 <= cz <= -400
            )

            # 7) 实际光轴
            z_axis = T_base_cam[:3, 2]
            actual_pitch = math.degrees(
                math.atan2(-z_axis[2],
                           math.sqrt(z_axis[0]**2 + z_axis[1]**2)))
            actual_yaw = math.degrees(
                math.atan2(z_axis[1], z_axis[0]))

            # ============================================
            # 显示
            # ============================================
            lines = [
                f'PnP err: {errs.mean():.2f}px / {errs.max():.2f}px',
                '',
                '── 4 点 base 坐标 (mm) ──',
            ]
            for i in range(4):
                cc = corners_mm[i]
                lines.append(
                    f'P{i+1}: ({cc[0]:+7.1f}, {cc[1]:+7.1f}, '
                    f'{cc[2]:+7.1f})')

            lines.append('')
            lines.append('── 平面姿态 ──')
            tilt_mark = ('✅' if tilt_total_deg < 2
                         else '⚠️' if tilt_total_deg < 5 else '❌')
            lines.append(
                f'总倾斜: {tilt_total_deg:5.2f}°  {tilt_mark}')
            lines.append(
                f'  X-Z 梯度: {pitch_gradient_deg:+5.2f}°  '
                f'→ 调 pitch')
            lines.append(
                f'  Y-Z 梯度: {roll_gradient_deg:+5.2f}°  '
                f'→ 调 roll')

            lines.append('')
            lines.append('── 三轴跨度 ──')
            lines.append(
                f'X: {x_span_total:7.1f}mm  '
                f'(期望≈{OBJ_W_MM:.0f}, 偏差 '
                f'{x_span_total - OBJ_W_MM:+6.1f})')
            lines.append(
                f'Y: {y_span_total:7.1f}mm  '
                f'(期望≈{OBJ_L_MM:.0f}, 偏差 '
                f'{y_span_total - OBJ_L_MM:+6.1f})')
            z_mark = ('✅' if z_span_total < 10
                      else '⚠️' if z_span_total < 20 else '❌')
            lines.append(
                f'Z: {z_span_total:7.1f}mm  {z_mark}')
            xy_mark = '✅' if xy_ratio_err < 0.1 else '⚠️'
            lines.append(
                f'XY 比例: {xy_ratio:.3f}  '
                f'(期望 {xy_ratio_target:.3f})  {xy_mark}')

            lines.append('')
            lines.append('── 工作区位置 ──')
            lines.append(
                f'中心: ({cx:+7.1f}, {cy:+7.1f}, {cz:+7.1f})')
            ws_mark = '✅' if in_workspace else '⚠️'
            lines.append(
                f'  {ws_mark} '
                f'{"在工作区" if in_workspace else "超出期望范围"}')

            lines.append('')
            lines.append('── 光轴方向 ──')
            lines.append(
                f'实际: pitch={actual_pitch:+6.2f}°  '
                f'yaw={actual_yaw:+6.2f}°')
            lines.append(
                f'预期: pitch=+32.30°  yaw=+3.50°')

            # ============================================
            # 调参建议（六参数全覆盖）
            # ============================================
            lines.append('')
            lines.append('═══════════════════════')
            lines.append('  📋 调参建议')
            lines.append('═══════════════════════')

            advice = []

            # roll 优先（Z 跨度是最大信号）
            if z_span_total > 15:
                if abs(roll_gradient_deg) > abs(pitch_gradient_deg):
                    new_roll = (self.cam_params['roll']
                                - roll_gradient_deg)
                    advice.append(
                        f'🔧 roll: {roll_gradient_deg:+.2f}° → '
                        f'调到 {new_roll:+.1f}°')
                    advice.append(
                        f'   (当前 {self.cam_params["roll"]:+.1f}°)')
                else:
                    new_pitch = (self.cam_params['pitch']
                                 + pitch_gradient_deg)
                    advice.append(
                        f'🔧 pitch: {pitch_gradient_deg:+.2f}° → '
                        f'调到 {new_pitch:+.1f}°')
                    advice.append(
                        f'   (当前 {self.cam_params["pitch"]:+.1f}°)')

            # 位置 X/Y/Z
            if not in_workspace:
                if cx < 1000:
                    advice.append(
                        f'🔧 X: 中心 {cx:.0f} < 1000mm → '
                        f'X 减小或检查光轴朝向')
                elif cx > 1600:
                    advice.append(
                        f'🔧 X: 中心 {cx:.0f} > 1600mm → '
                        f'X 增大')
                if abs(cy) > 500:
                    advice.append(
                        f'🔧 Y: 中心 {cy:.0f} 偏离 0 太远')

            # XY 跨度
            if abs(x_span_total - OBJ_W_MM) > 100:
                diff = x_span_total - OBJ_W_MM
                direction = '后移' if diff > 0 else '前移'
                advice.append(
                    f'🔧 X 跨度偏差 {diff:+.0f}mm → '
                    f'相机{direction}（调 Z）')
            if abs(y_span_total - OBJ_L_MM) > 50:
                diff = y_span_total - OBJ_L_MM
                advice.append(
                    f'🔧 Y 跨度偏差 {diff:+.0f}mm → '
                    f'调 pitch/yaw/Z')

            # XY 比例
            if xy_ratio_err > 0.15:
                if xy_ratio > xy_ratio_target:
                    advice.append(
                        f'🔧 pitch 或 Z: XY 比例 {xy_ratio:.2f} '
                        f'> 目标，视野"拉伸"')
                    advice.append(
                        f'   试 pitch '
                        f'{self.cam_params["pitch"]+2:.1f}° 或 Z 增加')
                else:
                    advice.append(
                        f'🔧 pitch 或 Z: XY 比例 {xy_ratio:.2f} '
                        f'< 目标，视野"压缩"')
                    advice.append(
                        f'   试 pitch '
                        f'{self.cam_params["pitch"]-2:.1f}° 或 Z 减小')

            # yaw（通过实际 yaw vs 预期）
            yaw_err = actual_yaw - 3.5
            if abs(yaw_err) > 3:
                advice.append(
                    f'🔧 yaw: 实际 {actual_yaw:+.1f}° 偏离 3.5° '
                    f'{-yaw_err:+.1f}°，调 yaw')

            # 光轴 pitch
            if abs(actual_pitch - 32.3) > 3:
                advice.append(
                    f'⚠️ 光轴 pitch {actual_pitch:+.1f}° '
                    f'偏离预期 32.3°')

            if not advice:
                advice.append(
                    '✅ 各项指标均在合理范围，可 Jog 验证')

            lines.extend(advice)

            self.pts_display.setText('\n'.join(lines))
            self._last_corners_mm = corners_mm
            self._last_pnp_err = float(errs.max())
        except Exception as e:
            import traceback
            self.pts_display.setText(
                f'❌ {e}\n\n{traceback.format_exc()[-500:]}')

    def _compare_with_robot(self):
        """Jog 后对比：看末端离哪个角点最近，偏差向量"""
        if self._last_corners_mm is None:
            self.cmp_display.setText('❌ 先点选 4 点')
            return
        tip = self.bridge.get_tip_pose()
        if tip is None:
            self.cmp_display.setText('❌ 无法读取末端位姿')
            return
        p_tip, _ = tip
        p_tip_mm = p_tip * 1000.0

        lines = [
            f'机器人末端: ({p_tip_mm[0]:+7.1f}, '
            f'{p_tip_mm[1]:+7.1f}, {p_tip_mm[2]:+7.1f}) mm',
            '',
            '── 与 4 个角点的偏差 (mm) ──',
        ]

        best_idx = 0
        best_dist = float('inf')
        for i in range(4):
            c = self._last_corners_mm[i]
            d = p_tip_mm - c
            dist = np.linalg.norm(d)
            if dist < best_dist:
                best_dist = dist
                best_idx = i

        for i in range(4):
            c = self._last_corners_mm[i]
            d = p_tip_mm - c
            dist = np.linalg.norm(d)
            marker = '⭐' if i == best_idx else '  '
            lines.append(
                f'{marker}P{i+1}: Δ=({d[0]:+7.1f}, '
                f'{d[1]:+7.1f}, {d[2]:+7.1f})  '
                f'|Δ|={dist:6.1f}')

        lines.append('')
        lines.append(
            f'最近点 P{best_idx+1}  距离 {best_dist:.1f}mm')

        if best_dist > 10:
            d = p_tip_mm - self._last_corners_mm[best_idx]
            lines.append('')
            lines.append('── 偏差分析 ──')
            if abs(d[0]) > 15:
                direction = '偏后(+X)' if d[0] > 0 else '偏前(-X)'
                lines.append(
                    f'X {direction} {abs(d[0]):.0f}mm → 调 X')
            if abs(d[1]) > 15:
                direction = '偏左(+Y)' if d[1] > 0 else '偏右(-Y)'
                lines.append(
                    f'Y {direction} {abs(d[1]):.0f}mm → 调 Y')
            if abs(d[2]) > 15:
                direction = '偏高(+Z)' if d[2] > 0 else '偏低(-Z)'
                lines.append(
                    f'Z {direction} {abs(d[2]):.0f}mm → 调 Z')
            lines.append('')
            lines.append('提示：偏差最大的轴优先调')
        else:
            lines.append('')
            lines.append('✅ 偏差 <10mm，当前矩阵可用')

        self.cmp_display.setText('\n'.join(lines))

    def _jog_joint(self, idx, direction):
        if self.jog_worker is not None and self.jog_worker.isRunning():
            return
        step_str = self.jog_step.currentText().rstrip('°')
        step = float(step_str)
        delta = np.zeros(5)
        delta[idx] = math.radians(step) * direction
        self.jog_worker = JogWorker(self.bridge, delta)
        self.jog_worker.finished_signal.connect(self._on_jog_done)
        self.jog_worker.start()
        self.status_label.setText(
            f'jog {JOINT_NAMES[idx]} {direction * step:+.1f}° ...')

    def _on_jog_done(self, ok, msg):
        if ok:
            self.status_label.setText('✅ jog 完成')
        else:
            self.status_label.setText(f'❌ jog 失败: {msg}')

    def _save_matrix(self):
        try:
            T = make_T_base_cam(self.cam_params)
        except Exception as e:
            QMessageBox.warning(self, '保存失败', str(e))
            return

        path = os.path.expanduser('~/ros2_ws/T_base_cam_manual.json')
        out = {
            'params': self.cam_params,
            'T_base_cam': T.tolist(),
            'timestamp': time.time(),
        }
        try:
            json.dump(out, open(path, 'w'),
                      indent=2, ensure_ascii=False)
        except Exception as e:
            QMessageBox.warning(self, '保存失败', str(e))
            return

        txt = f'已保存到 {path}\n\nT_BASE_CAM_RAW = np.array([\n'
        for row in T:
            txt += (f'    [{row[0]: .6f}, {row[1]: .6f}, '
                    f'{row[2]: .6f}, {row[3]: .8f}],\n')
        txt += '])'
        QMessageBox.information(self, '保存成功', txt)

    def _reset_params(self):
        self.cam_params = dict(DEFAULT_CAM_PARAMS)
        for key, sb in self.cam_spinboxes.items():
            sb.blockSignals(True)
            sb.setValue(self.cam_params[key])
            sb.blockSignals(False)
        self._compute_visual_targets()

    def _save_frame(self):
        if self.img_label.current_frame is None:
            return
        path = os.path.expanduser(
            f'~/ros2_ws/frame_{time.strftime("%Y%m%d_%H%M%S")}.png')
        cv2.imwrite(path, self.img_label.current_frame)
        self.status_label.setText(f'帧已保存: {path}')

    def closeEvent(self, event):
        if hasattr(self, 'cap'):
            self.cap.release()
        self.bridge.shutdown()
        event.accept()


# ============================================================
# 入口
# ============================================================
def main():
    # QApplication 已在模块级创建，直接用 _qt_app
    try:
        bridge = ROSBridge()
    except Exception as e:
        QMessageBox.critical(None, '初始化失败', str(e))
        return 1
    win = MainWindow(bridge)
    win.show()
    return _qt_app.exec_()


if __name__ == '__main__':
    sys.exit(main())
