#!/usr/bin/env python3
"""离线表采集 v2 + 全自动 + 急停 + IMU稳定20s超时停机
   v3: 新增 Phase D（局部加密），用于补充 j1∈[正负15,35] j2∈[30,45] 区域采样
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

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import JointState, Imu
from moveit_msgs.srv import GetMotionPlan
from moveit_msgs.msg import (Constraints, JointConstraint,
                              MotionPlanRequest, WorkspaceParameters)
from moveit_msgs.action import ExecuteTrajectory
from rclpy.action import ActionClient

from PyQt5.QtWidgets import (
    QMainWindow, QWidget, QLabel, QPushButton,
    QVBoxLayout, QHBoxLayout, QGridLayout,
    QGroupBox, QMessageBox, QTextEdit, QLineEdit,
)
from PyQt5.QtCore import Qt, QTimer


# ============================================================
# 常量
# ============================================================
JOINT_NAMES = ['j1', 'j2', 'j3', 'j4', 'j5']
JOINT_ALL = JOINT_NAMES + ['j6']
GROUP_NAME = 'arm'
BASE_FRAME = 'base_link'

IMU_SIGN = -1.0
IMU_TIMEOUT_SEC = 3.0
IMU_FILTER_ALPHA = 0.15

IMU_STD_THRES = 0.05
JOINT_STD_THRES = 0.2
STABLE_WINDOW = 0.3
STABLE_NEED = 3
STABLE_MAX_WAIT = 20.0
STABLE_FINAL_AVG = 1.0

PHASE_A_J2 = [10, 20, 30, 40, 50]
PHASE_A_J3 = [0, -10, -20, -30, -40]

PHASE_B_J1 = [-40, -20, 0, 20, 40]
PHASE_B_J2 = [10, 20, 30, 40, 50]
PHASE_B_J3 = 0

PHASE_C_J2 = [10, 20, 30, 40, 50]

# ★ 新增：Phase D 局部加密（覆盖用户工作点 j1=25, j2=37）
# 如需扩展，直接改这三个列表；注意点数 = len(J1)*len(J2)*len(J3)
PHASE_D_J1 = [15, 25, 35, -15, -25, -35]   # 正负对称
PHASE_D_J2 = [30, 37, 45]                  # 含 37
PHASE_D_J3 = [0, -20]                      # 0 和非零中间值，覆盖 j3 交叉效应
# Phase E：交叉区域补采（用户诊断的空白区）
# 覆盖 j1∈[20,30], j2∈[0,10], j3∈[-40,-20] 的交叉组合
# 如果某点规划失败/碰撞，可点"⏭ 跳过"
# Phase E：交叉区域补采（用户诊断的空白区）
# 覆盖 j1∈[-30,-20]∪[20,30], j2∈[0,10], j3∈[20,40] 的交叉组合
# 如果某点规划失败/碰撞，可点"⏭ 跳过"
PHASE_E_J1 = [-30, -25, -20, 20, 25, 30]   # ★ j1 正负对称 6 档
PHASE_E_J2 = [5, 10, 15]
PHASE_E_J3 = [20, 30, 40]                  # ★ j3 改为正值

# ★ Phase F：j2 高位加密，覆盖躺平后半段 j2∈[55, 75]
# 躺平路径：j2 从 ~15° 升到 ~80°，j1 在 B 点附近，j3 后半段约 -50~-70°
PHASE_F_J1 = [-20, 0, 20]
PHASE_F_J2 = [55, 60, 65, 70, 75]
PHASE_F_J3 = [0, 20, 40]



POS_TOL = 3.0
PLAN_VEL = 0.15
PLAN_ACC = 0.15

DATA_FILE = os.path.expanduser('~/ros2_ws/offline_table_data_v2.json')
IMU_CAL_FILE = os.path.expanduser('~/ros2_ws/imu_cal_v2.json')


# ============================================================
# ROS 节点
# ============================================================
class Collector:
    def __init__(self):
        self.node = Node('offline_collector_v2')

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

        self._stop_requested = False
        self._current_goal_handle = None

        self.node.create_subscription(
            JointState, '/joint_states', self._joint_cb, qos,
            callback_group=self.sub_group)
        self.node.create_subscription(
            Imu, '/imu/data', self._imu_cb, 10,
            callback_group=self.sub_group)

        self.plan_client = self.node.create_client(
            GetMotionPlan, '/plan_kinematic_path',
            callback_group=self.svc_group)
        self.exec_client = ActionClient(
            self.node, ExecuteTrajectory, '/execute_trajectory')

        if not self.plan_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('/plan_kinematic_path 不可用')
        if not self.exec_client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('/execute_trajectory 不可用')

        self._my_executor = MultiThreadedExecutor(num_threads=4)
        self._my_executor.add_node(self.node)
        self._running = True
        threading.Thread(target=self._spin_loop, daemon=True).start()

        t0 = time.time()
        while self.get_q_enc_5() is None and time.time() - t0 < 5.0:
            QApplication.processEvents()
            time.sleep(0.05)
        if self.get_q_enc_5() is None:
            raise RuntimeError('/joint_states 未就绪')

    def _spin_loop(self):
        while self._running and rclpy.ok():
            try:
                self._my_executor.spin_once(timeout_sec=0.02)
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

    def request_stop(self):
        self._stop_requested = True
        if self._current_goal_handle is not None:
            try:
                self._current_goal_handle.cancel_goal_async()
                print('[急停] cancel 请求已发送')
            except Exception as e:
                print(f'[急停] cancel 失败: {e}')

    def reset_stop(self):
        self._stop_requested = False

    def is_stop_requested(self):
        return self._stop_requested

    def settle(self, dur):
        t0 = time.time()
        while time.time() - t0 < dur:
            if self._stop_requested:
                return
            QApplication.processEvents()
            time.sleep(0.02)

    def get_imu_avg(self, dur=1.0):
        vals = []
        t0 = time.time()
        while time.time() - t0 < dur:
            if self._stop_requested:
                break
            QApplication.processEvents()
            time.sleep(0.01)
            if self.imu_filtered is not None:
                vals.append(self.imu_filtered)
        if not vals:
            return None, None
        return float(np.mean(vals)), float(np.std(vals))

    def wait_until_stable(self, log_cb=None, max_wait=STABLE_MAX_WAIT):
        self.settle(1.0)
        if self._stop_requested:
            return False, None, None, 0.0
        t_start = time.time()
        stable_count = 0
        last_std = float('inf')
        while time.time() - t_start < max_wait:
            if self._stop_requested:
                return False, None, None, last_std
            imu_win, j_win = [], []
            t0 = time.time()
            while time.time() - t0 < STABLE_WINDOW:
                if self._stop_requested:
                    return False, None, None, last_std
                QApplication.processEvents()
                time.sleep(0.01)
                if self.imu_filtered is not None:
                    imu_win.append(self.imu_filtered)
                j = self.get_q_enc_5()
                if j is not None:
                    j_win.append(j)
            if len(imu_win) < 5 or len(j_win) < 5:
                continue
            imu_std = float(np.std(imu_win))
            j_std_deg = np.degrees(np.std(np.array(j_win), axis=0))
            max_j_std = float(np.max(j_std_deg))
            last_std = imu_std
            elapsed = time.time() - t_start
            if imu_std < IMU_STD_THRES and max_j_std < JOINT_STD_THRES:
                stable_count += 1
                if log_cb:
                    log_cb(f'  稳定 {stable_count}/{STABLE_NEED}  '
                           f'imu_std={imu_std:.4f}°  t={elapsed:.1f}s')
                if stable_count >= STABLE_NEED:
                    imu_avg, imu_std_f = self.get_imu_avg(STABLE_FINAL_AVG)
                    if imu_avg is None:
                        return False, None, None, elapsed
                    return True, imu_avg, imu_std_f, elapsed
            else:
                stable_count = 0
                if log_cb:
                    log_cb(f'  不稳定 imu_std={imu_std:.4f}°  '
                           f't={elapsed:.1f}s')
        return False, None, None, last_std

    def _wait_future(self, fut, timeout=15.0):
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            QApplication.processEvents()
            time.sleep(0.01)
        return fut.done()

    def plan_and_execute(self, q_target_5, vel=PLAN_VEL, acc=PLAN_ACC,
                          timeout=60.0):
        if self._stop_requested:
            return False, '已急停'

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
        for name, pos in zip(JOINT_ALL, list(q_target_5) + [0.0]):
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

        self._current_goal_handle = gh

        try:
            res_fut = gh.get_result_async()
            if not self._wait_future(res_fut, timeout):
                return False, '执行超时'
            rw = res_fut.result()
            if rw is None:
                return False, '无结果'
            ec = rw.result.error_code.val
            if ec == 1:
                return True, ''
            elif ec == -3:
                return False, '已取消(急停)'
            else:
                return False, f'执行失败(code={ec})'
        finally:
            self._current_goal_handle = None

    def shutdown(self):
        self._running = False
        time.sleep(0.1)
        try:
            self._my_executor.shutdown()
            self.node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass


# ============================================================
# 采集网格
# ============================================================
def build_phase_a():
    pts = []
    for j2 in PHASE_A_J2:
        for j3 in PHASE_A_J3:
            pts.append({
                'phase': 'A',
                'label': f'A_j2={j2:+.0f}_j3={j3:+.0f}',
                'target': [0.0, float(j2), float(j3), 0.0, 0.0],
                'load': 1.0,
            })
    return pts


def build_phase_b():
    pts = []
    for j1 in PHASE_B_J1:
        for j2 in PHASE_B_J2:
            pts.append({
                'phase': 'B',
                'label': f'B_j1={j1:+.0f}_j2={j2:+.0f}',
                'target': [float(j1), float(j2), float(PHASE_B_J3),
                            0.0, 0.0],
                'load': 1.0,
            })
    return pts


def build_phase_c():
    pts = []
    for j2 in PHASE_C_J2:
        pts.append({
            'phase': 'C',
            'label': f'C_load_j2={j2:+.0f}',
            'target': [0.0, float(j2), 0.0, 0.0, 0.0],
            'load': 1.5,
        })
    return pts


def build_phase_d():
    """Phase D：局部加密，覆盖 (j1=25, j2=37) 等插值区域"""
    pts = []
    for j1 in PHASE_D_J1:
        for j2 in PHASE_D_J2:
            for j3 in PHASE_D_J3:
                pts.append({
                    'phase': 'D',
                    'label': f'D_j1={j1:+.0f}_j2={j2:+.0f}_j3={j3:+.0f}',
                    'target': [float(j1), float(j2), float(j3), 0.0, 0.0],
                    'load': 1.0,
                })
    return pts
def build_phase_e():
    """Phase E：交叉区域补采（j1-j2-j3 同时非零）"""
    pts = []
    for j1 in PHASE_E_J1:
        for j2 in PHASE_E_J2:
            for j3 in PHASE_E_J3:
                pts.append({
                    'phase': 'E',
                    'label': f'E_j1={j1:+.0f}_j2={j2:+.0f}_j3={j3:+.0f}',
                    'target': [float(j1), float(j2), float(j3), 0.0, 0.0],
                    'load': 1.0,
                })
    return pts
def build_phase_f():
    """Phase F：j2 高位加密（55–75°），覆盖躺平后半段"""
    pts = []
    for j1 in PHASE_F_J1:
        for j2 in PHASE_F_J2:
            for j3 in PHASE_F_J3:
                pts.append({
                    'phase': 'F',
                    'label': f'F_j1={j1:+.0f}_j2={j2:+.0f}_j3={j3:+.0f}',
                    'target': [float(j1), float(j2), float(j3), 0.0, 0.0],
                    'load': 1.0,
                })
    return pts
# ============================================================
# 主窗口
# ============================================================
class MainWindow(QMainWindow):
    def __init__(self, collector):
        super().__init__()
        self.collector = collector
        self._imu_calibrated = False
        self._imu_sample = None

        self._phase_a = build_phase_a()
        self._phase_b = build_phase_b()
        self._phase_c = build_phase_c()
        self._phase_d = build_phase_d()
        self._phase_e = build_phase_e()
        self._phase_f = build_phase_f()       # ★ 新增

        self._enable_phase_c = False
        self._enable_phase_d = False
        self._enable_phase_e = False
        self._enable_phase_f = False          # ★ 新增
        self._points = []
        self._rebuild_points()

        self._current_idx = 0
        self._records = []
        self._data = []
        self._busy = False
        self._auto_running = False

        self._load_existing()
        self._build_ui()
        self._refresh_display()
        self._start_status_timer()
    def _load_existing(self):
        if os.path.exists(DATA_FILE):
            try:
                d = json.load(open(DATA_FILE))
                if isinstance(d, dict) and 'records' in d:
                    self._data = d['records']
                    print(f'已加载 {len(self._data)} 条历史采集')
            except Exception:
                pass

    def _rebuild_points(self):
        """按当前 phase 启用状态，重建采样点列表"""
        pts = list(self._phase_a) + list(self._phase_b)
        if self._enable_phase_c:
            pts += list(self._phase_c)
        if self._enable_phase_d:
            pts += list(self._phase_d)
        if self._enable_phase_e:
            pts += list(self._phase_e)
        if self._enable_phase_f:                 # ★ 新增
            pts += list(self._phase_f)
        self._points = pts
    def _phase_start_index(self, phase):
        """返回指定 phase 在 _points 中的起始索引（未启用返回 -1）"""
        if phase == 'A':
            return 0 if self._phase_a else -1
        idx = len(self._phase_a)
        if phase == 'B':
            return idx if self._phase_b else -1
        idx += len(self._phase_b)
        if phase == 'C':
            return idx if self._enable_phase_c else -1
        if self._enable_phase_c:
            idx += len(self._phase_c)
        if phase == 'D':
            return idx if self._enable_phase_d else -1
        if self._enable_phase_d:
            idx += len(self._phase_d)
        if phase == 'E':
            return idx if self._enable_phase_e else -1
        if self._enable_phase_e:
            idx += len(self._phase_e)
        if phase == 'F':                         # ★ 新增
            return idx if self._enable_phase_f else -1
        return -1

    def _build_ui(self):
        self.setWindowTitle(
            '离线表采集 v3（新增 Phase D 局部加密）')
        self.resize(1100, 850)

        central = QWidget()
        main_layout = QVBoxLayout(central)

        # ---- IMU 标定 ----
        grp_imu = QGroupBox('IMU 零位标定')
        l_imu = QVBoxLayout()

        self.imu_status = QLabel('🔴 未标定 — 点"采样"后填物理 j2 角度')
        self.imu_status.setStyleSheet(
            'font-size:11pt; color:#c00; font-weight:bold;')
        self.imu_status.setWordWrap(True)
        l_imu.addWidget(self.imu_status)

        self.imu_readout = QLabel(
            'j1=---  j2=---  j3=---  imu=---  std=---')
        self.imu_readout.setStyleSheet(
            'font-family:monospace; font-size:10pt; color:#555;')
        l_imu.addWidget(self.imu_readout)

        row_phys = QHBoxLayout()
        row_phys.addWidget(QLabel('物理 j2 角度:'))
        self.phys_j2_edit = QLineEdit('0.000')
        self.phys_j2_edit.setMaximumWidth(100)
        self.phys_j2_edit.setStyleSheet(
            'font-family:monospace; font-size:12pt;')
        self.phys_j2_edit.setToolTip(
            '大臂竖直 → 0\n'
            '大臂向下 3° → 3\n'
            '大臂仰 2° → -2')
        row_phys.addWidget(self.phys_j2_edit)
        row_phys.addWidget(QLabel('°'))

        self.btn_imu_sample = QPushButton('📡 采样')
        self.btn_imu_sample.clicked.connect(self._on_imu_sample)
        row_phys.addWidget(self.btn_imu_sample)
        self.btn_imu_confirm = QPushButton('✅ 确认标定')
        self.btn_imu_confirm.clicked.connect(self._on_imu_confirm)
        self.btn_imu_confirm.setEnabled(False)
        row_phys.addWidget(self.btn_imu_confirm)
        row_phys.addStretch()
        l_imu.addLayout(row_phys)

        grp_imu.setLayout(l_imu)
        main_layout.addWidget(grp_imu)

        # ---- 状态 ----
        grp_stat = QGroupBox('采集状态')
        l_stat = QVBoxLayout()

        self.phase_label = QLabel('当前阶段: 等待 IMU 标定')
        self.phase_label.setStyleSheet('font-size:12pt; font-weight:bold;')
        l_stat.addWidget(self.phase_label)

        self.progress_label = QLabel('进度: 0/0')
        l_stat.addWidget(self.progress_label)

        grid_target = QGridLayout()
        grid_target.addWidget(QLabel('目标 (j1,j2,j3,j4,j5):'), 0, 0)
        self.target_label = QLabel('---')
        self.target_label.setStyleSheet(
            'font-family:monospace; font-size:12pt; color:#06c;')
        grid_target.addWidget(self.target_label, 0, 1)

        grid_target.addWidget(QLabel('当前 (j1,j2,j3,j4,j5):'), 1, 0)
        self.current_label = QLabel('---')
        self.current_label.setStyleSheet(
            'font-family:monospace; font-size:12pt;')
        grid_target.addWidget(self.current_label, 1, 1)

        grid_target.addWidget(QLabel('偏差:'), 2, 0)
        self.diff_label = QLabel('---')
        self.diff_label.setStyleSheet(
            'font-family:monospace; font-size:12pt;')
        grid_target.addWidget(self.diff_label, 2, 1)

        l_stat.addLayout(grid_target)

        row_btn = QHBoxLayout()
        self.btn_auto = QPushButton('🔄 自动规划')
        self.btn_auto.clicked.connect(self._on_auto_plan)
        row_btn.addWidget(self.btn_auto)

        self.btn_record = QPushButton('✅ 记录')
        self.btn_record.clicked.connect(self._on_record)
        self.btn_record.setStyleSheet(
            'background:#cfc; font-weight:bold;')
        row_btn.addWidget(self.btn_record)

        self.btn_skip = QPushButton('⏭ 跳过')
        self.btn_skip.clicked.connect(self._on_skip)
        row_btn.addWidget(self.btn_skip)

        self.btn_auto_run_all = QPushButton('🚀 一键全自动')
        self.btn_auto_run_all.setStyleSheet(
            'background:#9cf; font-weight:bold; font-size:12pt;')
        self.btn_auto_run_all.clicked.connect(self._on_auto_run_all)
        row_btn.addWidget(self.btn_auto_run_all)

        l_stat.addLayout(row_btn)

        row_btn2 = QHBoxLayout()

        self.btn_estop = QPushButton('🛑 急停')
        self.btn_estop.setStyleSheet(
            'background:#e33; color:white; font-weight:bold;'
            'font-size:14pt; padding:8px;')
        self.btn_estop.setMinimumHeight(45)
        self.btn_estop.clicked.connect(self._on_emergency_stop)
        row_btn2.addWidget(self.btn_estop)

        self.chk_phase_c = QPushButton('启用 Phase C（带载）')
        self.chk_phase_c.setCheckable(True)
        self.chk_phase_c.clicked.connect(self._on_toggle_phase_c)
        row_btn2.addWidget(self.chk_phase_c)

        self.chk_phase_d = QPushButton('启用 Phase D（局部加密）')
        self.chk_phase_d.setCheckable(True)
        self.chk_phase_d.setStyleSheet(
            'background:#ffd; font-weight:bold;')
        self.chk_phase_d.clicked.connect(self._on_toggle_phase_d)
        row_btn2.addWidget(self.chk_phase_d)

        self.btn_jump_d = QPushButton('⏩ 跳到 D 起点')
        self.btn_jump_d.setStyleSheet('font-size:9pt;')
        self.btn_jump_d.setEnabled(False)
        self.btn_jump_d.clicked.connect(self._on_jump_to_d)
        row_btn2.addWidget(self.btn_jump_d)

        self.btn_stop = QPushButton('⏹ 结束采集')
        self.btn_stop.clicked.connect(self._on_stop)
        row_btn2.addWidget(self.btn_stop)
        row_btn2.addStretch()

        l_stat.addLayout(row_btn2)

        # ★ 新增第 3 行：Phase E / F 的启用与跳转
        row_btn3 = QHBoxLayout()

        self.chk_phase_e = QPushButton('启用 Phase E（交叉补采）')
        self.chk_phase_e.setCheckable(True)
        self.chk_phase_e.setStyleSheet(
            'background:#dfd; font-weight:bold;')
        self.chk_phase_e.clicked.connect(self._on_toggle_phase_e)
        row_btn3.addWidget(self.chk_phase_e)

        self.btn_jump_e = QPushButton('⏩ 跳到 E 起点')
        self.btn_jump_e.setStyleSheet('font-size:9pt;')
        self.btn_jump_e.setEnabled(False)
        self.btn_jump_e.clicked.connect(self._on_jump_to_e)
        row_btn3.addWidget(self.btn_jump_e)

        self.chk_phase_f = QPushButton('启用 Phase F（j2 高位 55–75°）')
        self.chk_phase_f.setCheckable(True)
        self.chk_phase_f.setStyleSheet(
            'background:#eef; font-weight:bold;')
        self.chk_phase_f.clicked.connect(self._on_toggle_phase_f)
        row_btn3.addWidget(self.chk_phase_f)

        self.btn_jump_f = QPushButton('⏩ 跳到 F 起点')
        self.btn_jump_f.setStyleSheet('font-size:9pt;')
        self.btn_jump_f.setEnabled(False)
        self.btn_jump_f.clicked.connect(self._on_jump_to_f)
        row_btn3.addWidget(self.btn_jump_f)

        row_btn3.addStretch()
        l_stat.addLayout(row_btn3)
        grp_stat.setLayout(l_stat)
        main_layout.addWidget(grp_stat)

        # ---- 日志 ----
        grp_log = QGroupBox('采集日志')
        l_log = QVBoxLayout()
        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setStyleSheet(
            'font-family:monospace; font-size:10pt;'
            'background:#111; color:#ddd;')
        l_log.addWidget(self.log_view)
        grp_log.setLayout(l_log)
        main_layout.addWidget(grp_log, stretch=1)

        self.setCentralWidget(central)
        self.statusBar().showMessage('🔴 请先完成 IMU 标定')

    def _start_status_timer(self):
        self.status_timer = QTimer()
        self.status_timer.timeout.connect(self._refresh_display)
        self.status_timer.start(200)

    def _log(self, msg):
        ts = time.strftime('%H:%M:%S')
        self.log_view.append(f'[{ts}] {msg}')
        print(f'[{ts}] {msg}')

    def _set_busy(self, busy):
        self._busy = busy
        for btn in [self.btn_auto, self.btn_record,
                     self.btn_skip, self.btn_imu_sample,
                     self.btn_auto_run_all, self.chk_phase_c,
                     self.chk_phase_d, self.btn_jump_d,
                     self.chk_phase_e, self.btn_jump_e,
                     self.chk_phase_f, self.btn_jump_f]:
            btn.setEnabled(not busy)
        if not busy and self._imu_calibrated:
            self.btn_auto.setEnabled(True)
            self.btn_record.setEnabled(True)
            self.btn_skip.setEnabled(True)
            self.btn_auto_run_all.setEnabled(True)
            self.btn_jump_d.setEnabled(self._enable_phase_d)
            self.btn_jump_e.setEnabled(self._enable_phase_e)
            self.btn_jump_f.setEnabled(self._enable_phase_f)
    def _current_point(self):
        if self._current_idx >= len(self._points):
            return None
        return self._points[self._current_idx]

    def _refresh_display(self):
        q = self.collector.get_q_enc_5()
        if q is None:
            return
        deg = [math.degrees(x) for x in q]
        self.current_label.setText(
            f'({deg[0]:+7.2f}, {deg[1]:+7.2f}, {deg[2]:+7.2f}, '
            f'{deg[3]:+7.2f}, {deg[4]:+7.2f})')

        pt = self._current_point()
        if pt is None:
            self.target_label.setText('---')
            self.diff_label.setText('---')
            self.phase_label.setText('所有点已完成')
            self.progress_label.setText(
                f'进度: {len(self._records)}/{len(self._points)}  '
                f'（已记录）')
            return

        tgt = pt['target']
        self.target_label.setText(
            f'({tgt[0]:+7.2f}, {tgt[1]:+7.2f}, {tgt[2]:+7.2f}, '
            f'{tgt[3]:+7.2f}, {tgt[4]:+7.2f})')

        d = [deg[i] - tgt[i] for i in range(5)]
        self.diff_label.setText(
            f'Δ=({d[0]:+5.2f}, {d[1]:+5.2f}, {d[2]:+5.2f}, '
            f'{d[3]:+5.2f}, {d[4]:+5.2f})')

        phase = pt['phase']
        if phase == 'A':
            phase_desc = 'Phase A（j1=0, 扫 j2×j3）'
        elif phase == 'B':
            phase_desc = 'Phase B（j3=0, 扫 j1×j2）'
        elif phase == 'C':
            phase_desc = 'Phase C（带载）'
        elif phase == 'D':
            phase_desc = 'Phase D（局部加密）'
        elif phase == 'E':
            phase_desc = 'Phase E（交叉补采）'
        elif phase == 'F':                       # ★ 新增
            phase_desc = 'Phase F（j2 高位 55–75°）'
        else:
            phase_desc = phase
        self.phase_label.setText(
            f'当前阶段: {phase_desc}  [{pt["label"]}]')
        self.progress_label.setText(
            f'进度: {self._current_idx + 1}/{len(self._points)}  '
            f'（已记录 {len(self._records)} 条，历史 {len(self._data)} 条）')

    # ---------------- IMU 标定 ----------------
    def _on_imu_sample(self):
        self._log('采样 IMU ...')
        self._set_busy(True)
        try:
            self.collector.settle(1.5)
            imu_avg, imu_std = self.collector.get_imu_avg(1.5)
            q = self.collector.get_q_enc_5()
        finally:
            self._set_busy(False)

        if imu_avg is None or q is None:
            QMessageBox.warning(self, '采样失败', 'IMU/joint_states 无数据')
            return

        j1 = math.degrees(q[0])
        j2 = math.degrees(q[1])
        j3 = math.degrees(q[2])
        self._imu_sample = {
            'imu_avg': imu_avg, 'imu_std': imu_std,
            'j1': j1, 'j2_enc': j2, 'j3': j3,
        }
        self.imu_readout.setText(
            f'j1={j1:+7.2f}°  j2={j2:+7.2f}°  j3={j3:+7.2f}°  '
            f'imu={imu_avg:+8.4f}°  std={imu_std:.4f}°')
        self.phys_j2_edit.setText(f'{j2:.3f}')
        self.btn_imu_confirm.setEnabled(True)
        self.imu_status.setText(
            f'🟡 已采样  j2_enc={j2:+.3f}°  imu={imu_avg:+.4f}°  '
            f'→ 修改物理 j2 角度后点确认')
        self.imu_status.setStyleSheet(
            'font-size:11pt; color:#b80; font-weight:bold;')
        self._log(f'采样完成：j2_enc={j2:+.3f}°  '
                  f'imu={imu_avg:+.4f}°  std={imu_std:.4f}°')

    def _on_imu_confirm(self):
        if self._imu_sample is None:
            return
        try:
            zero_phys = float(self.phys_j2_edit.text().strip())
        except ValueError:
            QMessageBox.warning(self, '输入错误', '物理 j2 角度需为数字')
            return
        if not (-90.0 <= zero_phys <= 90.0):
            QMessageBox.warning(self, '超范围', '角度超出 ±90°')
            return

        sample = self._imu_sample
        delta = zero_phys - sample['j2_enc']

        self.collector.imu_zero = sample['imu_avg']
        self.collector.zero_phys = zero_phys
        self._imu_calibrated = True

        self.imu_status.setText(
            f'🟢 已标定  zero_phys={zero_phys:+.3f}°  '
            f'imu_zero={sample["imu_avg"]:+.4f}°  Δ={delta:+.3f}°')
        self.imu_status.setStyleSheet(
            'font-size:11pt; color:#080; font-weight:bold;')
        self.statusBar().showMessage('🟢 IMU 已标定，可开始采集')

        cal = {
            'imu_zero': sample['imu_avg'],
            'zero_phys': zero_phys,
            'j2_enc_at_cal': sample['j2_enc'],
            'j1_enc_at_cal': sample['j1'],
            'j3_enc_at_cal': sample['j3'],
            'delta_phys_vs_enc': delta,
            'imu_std': sample['imu_std'],
            'imu_sign': IMU_SIGN,
            'timestamp': time.time(),
        }
        json.dump(cal, open(IMU_CAL_FILE, 'w'),
                  indent=2, ensure_ascii=False)
        self._log(f'IMU 标定保存到 {IMU_CAL_FILE}')
        self._set_busy(False)
        self._refresh_display()

    # ---------------- 手动规划 ----------------
    def _on_auto_plan(self):
        pt = self._current_point()
        if pt is None or not self._imu_calibrated:
            return
        tgt = pt['target']
        self._log(f'规划到目标 {pt["label"]} ...')
        self._set_busy(True)

        try:
            ok, msg = self.collector.plan_and_execute(
                [math.radians(x) for x in tgt])
            if ok:
                self._log('  ✅ 到位')
                self.statusBar().showMessage('✅ 到位，请检查后记录')
            else:
                self._log(f'  ❌ {msg}')
                if '已取消' not in msg:
                    QMessageBox.warning(self, '运动失败', msg)
        finally:
            self._set_busy(False)
        self._refresh_display()

    # ---------------- 核心记录逻辑 ----------------
    def _record_one_point(self):
        pt = self._current_point()
        if pt is None:
            return False, 'no_point'

        tgt = pt['target']
        self._log(f'采集 {pt["label"]} ...')

        ok, imu_avg, imu_std, elapsed = (
            self.collector.wait_until_stable(
                log_cb=lambda m: self._log('  ' + m)))

        if not ok:
            if self.collector.is_stop_requested():
                return False, 'aborted'
            self._log(f'  ❌ IMU {STABLE_MAX_WAIT:.0f}s 内未稳定 '
                      f'(std={imu_std:.4f}°)')
            return False, 'timeout'

        if self.collector.is_stop_requested():
            return False, 'aborted'

        q = self.collector.get_q_enc_5()
        if q is None:
            return False, 'no_joint'
        deg = [math.degrees(x) for x in q]

        pos_err = [abs(deg[i] - tgt[i]) for i in range(3)]
        pos_warn = max(pos_err) > POS_TOL
        if pos_warn:
            self._log(f'  ⚠️ 位置偏差(WARN): '
                      f'Δj1={deg[0]-tgt[0]:+.2f}°  '
                      f'Δj2={deg[1]-tgt[1]:+.2f}°  '
                      f'Δj3={deg[2]-tgt[2]:+.2f}°')

        j2_phys = (self.collector.zero_phys
                    + IMU_SIGN * (imu_avg
                                   - self.collector.imu_zero))
        delta_j2 = j2_phys - deg[1]

        rec = {
            'phase': pt['phase'],
            'label': pt['label'],
            'target': pt['target'],
            'load': pt.get('load', 1.0),
            'j1_enc': deg[0],
            'j2_enc': deg[1],
            'j3_enc': deg[2],
            'j4_enc': deg[3],
            'j5_enc': deg[4],
            'imu_avg': imu_avg,
            'imu_std': imu_std,
            'imu_zero': self.collector.imu_zero,
            'zero_phys': self.collector.zero_phys,
            'j2_phys': j2_phys,
            'delta_j2': delta_j2,
            'stable_time_s': elapsed,
            'pos_warn': pos_warn,
            'timestamp': time.time(),
        }
        self._records.append(rec)
        self._add_or_update_record(rec)   # ★ 去重写入全量数据

        warn_tag = ' [位置WARN]' if pos_warn else ''
        self._log(f'  ✅ 记录完成  '
                  f'j2_enc={deg[1]:+.2f}°  '
                  f'j2_phys={j2_phys:+.2f}°  '
                  f'Δj2={delta_j2:+.3f}°  '
                  f'稳定耗时={elapsed:.1f}s{warn_tag}')

        self._save_data()
        self._current_idx += 1
        self.statusBar().showMessage(
            f'已记录 {len(self._records)} 条，'
            f'进度 {self._current_idx}/{len(self._points)}')
        return True, 'ok'

    def _add_or_update_record(self, rec):
        """按 label 去重：同 label 覆盖，不重复追加"""
        for i, r in enumerate(self._data):
            if r.get('label') == rec['label']:
                self._data[i] = rec
                self._log(f'  （覆盖历史同 label: {rec["label"]}）')
                return
        self._data.append(rec)
    def _label_exists_in_data(self, label):
        """检查 label 是否已在历史数据里"""
        for r in self._data:
            if r.get('label') == label:
                return True
        return False
    # ---------------- 手动记录 ----------------
    def _on_record(self):
        pt = self._current_point()
        if pt is None or not self._imu_calibrated:
            return

        tgt = pt['target']
        q = self.collector.get_q_enc_5()
        if q is None:
            return
        deg = [math.degrees(x) for x in q]
        d = [abs(deg[i] - tgt[i]) for i in range(3)]
        if max(d) > POS_TOL:
            r = QMessageBox.question(
                self, '位置检查未通过',
                f'当前与目标偏差较大：\n'
                f'  Δj1={deg[0]-tgt[0]:+.2f}°  '
                f'Δj2={deg[1]-tgt[1]:+.2f}°  '
                f'Δj3={deg[2]-tgt[2]:+.2f}°\n'
                f'  容差 ±{POS_TOL}°\n\n'
                f'是否继续等 IMU 稳定后记录？',
                QMessageBox.Yes | QMessageBox.No)
            if r != QMessageBox.Yes:
                return

        self._set_busy(True)
        try:
            success, reason = self._record_one_point()

            if not success and reason == 'timeout':
                r = QMessageBox.question(
                    self, 'IMU 稳定超时',
                    f'IMU {STABLE_MAX_WAIT:.0f}s 内未稳定\n\n'
                    f'可能原因：\n'
                    f'  · 机械臂余振未衰减\n'
                    f'  · IMU 数据异常\n'
                    f'  · 当前姿态需要更大阻尼\n\n'
                    f'再等 {STABLE_MAX_WAIT:.0f}s？',
                    QMessageBox.Yes | QMessageBox.No)
                if r == QMessageBox.Yes:
                    success, reason = self._record_one_point()

            if not success:
                self._log(f'  ❌ 记录放弃: {reason}')
                if reason == 'timeout':
                    QMessageBox.warning(
                        self, 'IMU 稳定超时',
                        f'连续两次 {STABLE_MAX_WAIT:.0f}s 超时\n\n'
                        f'建议检查：\n'
                        f'  · 机械臂是否有明显振动\n'
                        f'  · IMU 节点是否正常\n'
                        f'  · 相邻关节是否卡顿\n\n'
                        f'或点击"⏭ 跳过"此点')
        finally:
            self._set_busy(False)
        self._refresh_display()

    def _on_skip(self):
        pt = self._current_point()
        if pt is None:
            return
        self._log(f'跳过 {pt["label"]}')
        self._current_idx += 1
        self._refresh_display()

    # ---------------- 全自动 ----------------
    def _on_auto_run_all(self):
        print('[按钮] 🚀 一键全自动 被点击')
        self._log(f'[按钮] 🚀 一键全自动 被点击')
        self._log(f'[状态] auto_running={self._auto_running}  '
                  f'imu_calibrated={self._imu_calibrated}  '
                  f'current_idx={self._current_idx}  '
                  f'total={len(self._points)}')

        if self._auto_running:
            QMessageBox.warning(self, '提示', '自动流程已在运行')
            return
        if not self._imu_calibrated:
            QMessageBox.warning(self, '未标定', '请先完成 IMU 标定')
            return

        n_total = len(self._points)
        n_remain = n_total - self._current_idx
        if n_remain <= 0:
            QMessageBox.information(self, '提示', '所有点已采集完成')
            return

        self.collector.reset_stop()
        self._auto_running = True
        self._set_busy(True)
        self.btn_estop.setEnabled(True)

        self.btn_auto_run_all.setText('⏳ 执行中...')
        self.statusBar().showMessage(
            f'🚀 全自动执行中（{n_remain} 个点）')

        # ★ 预扫描：统计将被跳过的点数
        n_skip = sum(
            1 for pt in self._points[self._current_idx:]
            if self._label_exists_in_data(pt['label']))
        n_will_run = n_remain - n_skip

        self._log('')
        self._log('=' * 55)
        self._log(f'🚀 开始全自动执行')
        self._log(f'   从第 {self._current_idx + 1}/{n_total} 点开始')
        self._log(f'   剩余 {n_remain} 个点')
        self._log(f'   已有数据将跳过 {n_skip} 个')
        self._log(f'   ★ 实际将执行 {n_will_run} 个点')
        self._log(f'   IMU 稳定超时 = {STABLE_MAX_WAIT:.0f}s 就停机')
        self._log(f'   随时可按 🛑 急停 中断')
        self._log('=' * 55)

        if n_will_run == 0:
            self._log('⚠️ 剩余点全已采集过，无需执行')
            self._auto_running = False
            self.btn_auto_run_all.setText('🚀 一键全自动')
            self._set_busy(False)
            QMessageBox.information(
                self, '无新点',
                '剩余所有点都已有历史数据。\n\n'
                '如果确实要重新采集，可以先：\n'
                '  · 在数据文件里手动删除相关 label\n'
                '  · 或者改 Phase 常量产生新 label')
            return

        try:
            while self._current_idx < n_total:
                if self.collector.is_stop_requested():
                    self._log('🛑 急停：自动流程中断')
                    break

                pt = self._current_point()
                if pt is None:
                    break

                # ★ 跳过已采集的 label
                if self._label_exists_in_data(pt['label']):
                    self._log(
                        f'[跳过] {pt["label"]}（已有历史数据）')
                    self._current_idx += 1
                    continue

                idx_str = f'[{self._current_idx + 1}/{n_total}]'
                self._log('')
                self._log(f'{idx_str} {pt["label"]}')

                tgt = pt['target']
                self._log('  → 规划中...')
                ok, msg = self.collector.plan_and_execute(
                    [math.radians(x) for x in tgt])
                if not ok:
                    if '已取消' in msg:
                        self._log('  急停触发，中断流程')
                        break
                    self._log(f'  ❌ 运动失败: {msg}，跳过此点')
                    self._current_idx += 1
                    continue

                self._log('  ✅ 运动到位')

                if self.collector.is_stop_requested():
                    self._log('🛑 急停：中断流程')
                    break

                success, reason = self._record_one_point()

                if success:
                    self._refresh_display()
                    continue

                if reason == 'aborted':
                    self._log('🛑 急停：中断流程')
                    break

                elif reason == 'timeout':
                    self._log('')
                    self._log('=' * 55)
                    self._log(f'❌ 停机：IMU {STABLE_MAX_WAIT:.0f}s 内未稳定')
                    self._log(f'   点位: {pt["label"]}')
                    self._log(f'   已完成: {self._current_idx}/{n_total}')
                    self._log(f'   此点未记录，流程中断')
                    self._log('=' * 55)
                    QMessageBox.critical(
                        self, '❌ IMU 稳定超时 — 自动停机',
                        f'第 {self._current_idx + 1} 点 '
                        f'[{pt["label"]}]\n\n'
                        f'IMU 超过 {STABLE_MAX_WAIT:.0f}s 未稳定，'
                        f'自动流程已停机\n\n'
                        f'请检查：\n'
                        f'  · 机械臂是否有明显振动或卡顿\n'
                        f'  · IMU 节点 /imu/data 是否正常\n'
                        f'  · 当前姿态是否特别不稳\n\n'
                        f'排查后可点"🚀 一键全自动"从当前点继续')
                    break

                else:
                    self._log(f'  ❌ 记录失败({reason})，跳过此点')
                    self._current_idx += 1
                    continue

            if self.collector.is_stop_requested():
                self._log('')
                self._log('=' * 55)
                self._log(f'🛑 自动流程被急停中断')
                self._log(f'   已完成: {self._current_idx}/{n_total}')
                self._log('=' * 55)
            elif self._current_idx >= n_total:
                self._log('')
                self._log('=' * 55)
                self._log(f'🎉 全自动完成！本次 {len(self._records)} 条记录，'
                          f'历史累计 {len(self._data)} 条')
                self._log('=' * 55)
                QMessageBox.information(
                    self, '完成',
                    f'全自动采集完成\n'
                    f'本次记录 {len(self._records)} 条\n'
                    f'历史累计 {len(self._data)} 条\n\n'
                    f'可以点"⏹ 结束采集"关闭后跑拟合')

        except Exception as e:
            import traceback
            err = traceback.format_exc()
            self._log(f'❌ 自动流程异常: {e}')
            self._log(err)
            QMessageBox.critical(self, '自动流程异常', str(e))
        finally:
            self._auto_running = False
            self.btn_auto_run_all.setText('🚀 一键全自动')
            self._set_busy(False)
            self._refresh_display()
            self.statusBar().showMessage(
                f'已记录 {len(self._records)} 条')

    # ---------------- 急停 ----------------
    def _on_emergency_stop(self):
        self._log('🛑 用户触发急停')
        self.collector.request_stop()
        self.statusBar().showMessage('🛑 急停中... 等待机器人减速停止')

    # ---------------- Phase 切换 ----------------
    def _on_toggle_phase_c(self):
        self._enable_phase_c = self.chk_phase_c.isChecked()
        if self._enable_phase_c:
            self.chk_phase_c.setText('Phase C 已启用（带载）')
            self.chk_phase_c.setStyleSheet(
                'background:#fce; font-weight:bold;')
        else:
            self.chk_phase_c.setText('启用 Phase C（带载）')
            self.chk_phase_c.setStyleSheet('')
        self._rebuild_points()
        self._log(f'Phase C {"启用" if self._enable_phase_c else "禁用"}，'
                  f'总点数 {len(self._points)}')
        self._refresh_display()

    def _on_toggle_phase_d(self):
        self._enable_phase_d = self.chk_phase_d.isChecked()
        if self._enable_phase_d:
            self.chk_phase_d.setText('Phase D 已启用（局部加密）')
            self.chk_phase_d.setStyleSheet(
                'background:#fce; font-weight:bold;')
        else:
            self.chk_phase_d.setText('启用 Phase D（局部加密）')
            self.chk_phase_d.setStyleSheet(
                'background:#ffd; font-weight:bold;')
        self._rebuild_points()
        self.btn_jump_d.setEnabled(
            self._enable_phase_d and not self._busy)
        n_d = len(self._phase_d) if self._enable_phase_d else 0
        self._log(f'Phase D {"启用" if self._enable_phase_d else "禁用"}，'
                  f'总点数 {len(self._points)}'
                  f'{f"，其中 D 有 {n_d} 点" if n_d else ""}')
        if self._enable_phase_d:
            self._log(f'  D 网格：j1={PHASE_D_J1}  '
                      f'j2={PHASE_D_J2}  j3={PHASE_D_J3}')
        self._refresh_display()

    def _on_jump_to_d(self):
        if not self._enable_phase_d:
            return
        idx = self._phase_start_index('D')
        if idx < 0:
            QMessageBox.warning(self, '提示', 'Phase D 未启用')
            return
        if self._current_idx == idx:
            self._log(f'已在 Phase D 起点 [{idx + 1}]')
            return
        r = QMessageBox.question(
            self, '跳到 Phase D 起点',
            f'当前索引: {self._current_idx + 1}\n'
            f'跳到索引: {idx + 1}\n\n'
            f'将跳过未采集的中间点（已记录的数据不会丢失）。\n'
            f'继续？',
            QMessageBox.Yes | QMessageBox.No)
        if r != QMessageBox.Yes:
            return
        self._current_idx = idx
        self._log(f'⏩ 跳到 Phase D 起点 [{idx + 1}]，'
                  f'D 共 {len(self._phase_d)} 点')
        self._refresh_display()
    def _on_toggle_phase_e(self):
        self._enable_phase_e = self.chk_phase_e.isChecked()
        if self._enable_phase_e:
            self.chk_phase_e.setText('Phase E 已启用（交叉补采）')
            self.chk_phase_e.setStyleSheet(
                'background:#bfb; font-weight:bold;')
        else:
            self.chk_phase_e.setText('启用 Phase E（交叉补采）')
            self.chk_phase_e.setStyleSheet(
                'background:#dfd; font-weight:bold;')
        self._rebuild_points()
        self.btn_jump_e.setEnabled(
            self._enable_phase_e and not self._busy)
        n_e = len(self._phase_e) if self._enable_phase_e else 0
        self._log(f'Phase E {"启用" if self._enable_phase_e else "禁用"}，'
                  f'总点数 {len(self._points)}'
                  f'{f"，其中 E 有 {n_e} 点" if n_e else ""}')
        if self._enable_phase_e:
            self._log(f'  E 网格：j1={PHASE_E_J1}  '
                      f'j2={PHASE_E_J2}  j3={PHASE_E_J3}')
            self._log(f'  ⚠️ j2=0/5 与 j3=-40 组合可能接近碰撞，')
            self._log(f'     若某点规划失败或碰撞请点"⏭ 跳过"')
        self._refresh_display()

    def _on_jump_to_e(self):
        if not self._enable_phase_e:
            return
        idx = self._phase_start_index('E')
        if idx < 0:
            QMessageBox.warning(self, '提示', 'Phase E 未启用')
            return
        if self._current_idx == idx:
            self._log(f'已在 Phase E 起点 [{idx + 1}]')
            return
        r = QMessageBox.question(
            self, '跳到 Phase E 起点',
            f'当前索引: {self._current_idx + 1}\n'
            f'跳到索引: {idx + 1}\n\n'
            f'将跳过未采集的中间点（已记录的数据不会丢失）。\n'
            f'继续？',
            QMessageBox.Yes | QMessageBox.No)
        if r != QMessageBox.Yes:
            return
        self._current_idx = idx
        self._log(f'⏩ 跳到 Phase E 起点 [{idx + 1}]，'
                  f'E 共 {len(self._phase_e)} 点')
        self._refresh_display()
    def _on_toggle_phase_f(self):
        self._enable_phase_f = self.chk_phase_f.isChecked()
        if self._enable_phase_f:
            self.chk_phase_f.setText('Phase F 已启用（j2 高位）')
            self.chk_phase_f.setStyleSheet(
                'background:#cce; font-weight:bold;')
        else:
            self.chk_phase_f.setText('启用 Phase F（j2 高位 55–75°）')
            self.chk_phase_f.setStyleSheet(
                'background:#eef; font-weight:bold;')
        self._rebuild_points()
        self.btn_jump_f.setEnabled(
            self._enable_phase_f and not self._busy)
        n_f = len(self._phase_f) if self._enable_phase_f else 0
        self._log(f'Phase F {"启用" if self._enable_phase_f else "禁用"}，'
                  f'总点数 {len(self._points)}'
                  f'{f"，其中 F 有 {n_f} 点" if n_f else ""}')
        if self._enable_phase_f:
            self._log(f'  F 网格：j1={PHASE_F_J1}  '
                      f'j2={PHASE_F_J2}  j3={PHASE_F_J3}')
            self._log(f'  ⚠️ j2≥75° 时弹簧变形大，IMU 俯仰角接近极限，')
            self._log(f'     若某点 IMU 稳定超时请点"⏭ 跳过"')
        self._refresh_display()

    def _on_jump_to_f(self):
        if not self._enable_phase_f:
            return
        idx = self._phase_start_index('F')
        if idx < 0:
            QMessageBox.warning(self, '提示', 'Phase F 未启用')
            return
        if self._current_idx == idx:
            self._log(f'已在 Phase F 起点 [{idx + 1}]')
            return
        r = QMessageBox.question(
            self, '跳到 Phase F 起点',
            f'当前索引: {self._current_idx + 1}\n'
            f'跳到索引: {idx + 1}\n\n'
            f'将跳过未采集的中间点（已记录的数据不会丢失）。\n'
            f'继续？',
            QMessageBox.Yes | QMessageBox.No)
        if r != QMessageBox.Yes:
            return
        self._current_idx = idx
        self._log(f'⏩ 跳到 Phase F 起点 [{idx + 1}]，'
                  f'F 共 {len(self._phase_f)} 点')
        self._refresh_display()
    # ---------------- 结束 ----------------
    def _on_stop(self):
        self._log(f'用户结束采集，本次 {len(self._records)} 条记录，'
                  f'累计 {len(self._data)} 条')
        self._save_data()
        QMessageBox.information(
            self, '采集结束',
            f'本次记录 {len(self._records)} 条\n'
            f'累计保存 {len(self._data)} 条\n'
            f'数据已保存到：\n{DATA_FILE}\n\n'
            f'下一步运行：\n'
            f'  python3 ~/ros2_ws/fit_offline_v2.py')
        self.close()

    def _save_data(self):
        out = {
            'version': 'v3',           # ★ 版本升级
            'timestamp': time.time(),
            'n_records': len(self._data),
            'records': self._data,
        }
        json.dump(out, open(DATA_FILE, 'w'), indent=2,
                  ensure_ascii=False)

    def closeEvent(self, e):
        try:
            self.collector.shutdown()
        except Exception:
            pass
        e.accept()


# ============================================================
# 入口
# ============================================================
def main():
    print('[启动] 初始化 ROS ...')

    try:
        rclpy.init()
        print(f'  rclpy.ok() = {rclpy.ok()}')
        print(f'  ROS_DOMAIN_ID = '
              f'{os.environ.get("ROS_DOMAIN_ID", "<unset>")}')
        print(f'  STABLE_MAX_WAIT = {STABLE_MAX_WAIT:.0f}s')
        print(f'  Phase D 网格: j1={PHASE_D_J1}  '
              f'j2={PHASE_D_J2}  j3={PHASE_D_J3}')
        print(f'  Phase D 点数: '
              f'{len(PHASE_D_J1) * len(PHASE_D_J2) * len(PHASE_D_J3)}')
        print(f'  Phase E 网格: j1={PHASE_E_J1}  '
              f'j2={PHASE_E_J2}  j3={PHASE_E_J3}')
        print(f'  Phase E 点数: '
              f'{len(PHASE_E_J1) * len(PHASE_E_J2) * len(PHASE_E_J3)}')
        print(f'  Phase F 网格: j1={PHASE_F_J1}  '
              f'j2={PHASE_F_J2}  j3={PHASE_F_J3}')
        print(f'  Phase F 点数: '
              f'{len(PHASE_F_J1) * len(PHASE_F_J2) * len(PHASE_F_J3)}')
        collector = Collector()
        print('  ✅ Collector 初始化成功')
    except Exception as e:
        import traceback
        err_full = f'{type(e).__name__}: {e}\n\n{traceback.format_exc()}'
        print(f'\n❌ ROS 初始化失败：\n{err_full}')
        try:
            rclpy.shutdown()
        except Exception:
            pass
        QMessageBox.critical(
            None, 'ROS 初始化失败', err_full[:1500])
        return 1

    win = MainWindow(collector)
    win.show()

    QMessageBox.information(
        None, '使用说明',
        'v3.2 Phase E（交叉补采）\n\n'
        f'✅ Phase E 网格：\n'
        f'   j1 = {PHASE_E_J1}\n'
        f'   j2 = {PHASE_E_J2}\n'
        f'   j3 = {PHASE_E_J3}\n'
        f'   共 {len(PHASE_E_J1) * len(PHASE_E_J2) * len(PHASE_E_J3)} 点\n'
        f'   覆盖 j1-j2-j3 三轴交叉区\n\n'
        '补采集流程：\n'
        '1. IMU 零位标定\n'
        '2. 点"启用 Phase E（交叉补采）"\n'
        '3. 点"⏩ 跳到 E 起点"（跳过 A/B/C/D）\n'
        '4. 点"🚀 一键全自动"（约 20~30 分钟）\n'
        '5. 完成后运行 fit_offline_v3.py 重新拟合\n\n'
        '注意：\n'
        '  某点规划失败/碰撞 → 点"⏭ 跳过"继续\n'
        '  数据去重：同 label 会覆盖，重跑安全')

    return _qt_app.exec_()


if __name__ == '__main__':
    sys.exit(main())
