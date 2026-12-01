"""订阅、服务、action、executor、急停、spin。不依赖 Qt。

GUI 通过 ``bridge.set_pump(QApplication.processEvents)`` 注入事件处理；
无 GUI 时（脚本、单测）不调用 ``set_pump``，所有阻塞等待也照常工作。
"""
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from sensor_msgs.msg import Imu, JointState
from moveit_msgs.msg import DisplayTrajectory, RobotState
from moveit_msgs.srv import (
    GetCartesianPath,
    GetMotionPlan,
    GetPositionFK,
    GetPositionIK,
)
from moveit_msgs.action import ExecuteTrajectory


class CoreMixin:
    # ------------------------------------------------------------------ init
    def __init__(self):
        cfg = self.cfg

        # app.py 可能已经 init 过；直接再 init 会抛 RuntimeError
        if not rclpy.ok():
            rclpy.init()

        self.node = Node('seq_runner')

        self.sub_group = MutuallyExclusiveCallbackGroup()
        self.svc_group = MutuallyExclusiveCallbackGroup()

        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)

        # ---------------- 数据缓存 ----------------
        self.latest_joints = None
        self.imu_filtered = None
        self.last_imu = 0.0
        self.imu_zero = None
        self.zero_phys = None
        self.j2_offset_deg = 0.0   # [KNOWN ISSUE] 与 offline._global_offset_deg 重复

        # ---------------- 订阅 ----------------
        self.node.create_subscription(
            JointState, '/joint_states', self._joint_cb, qos,
            callback_group=self.sub_group)
        self.node.create_subscription(
            Imu, '/imu/data', self._imu_cb, 10,
            callback_group=self.sub_group)

        # ---------------- 服务 / action ----------------
        self.fk_client = self.node.create_client(
            GetPositionFK, '/compute_fk', callback_group=self.svc_group)
        self.ik_client = self.node.create_client(
            GetPositionIK, '/compute_ik', callback_group=self.svc_group)
        self.plan_client = self.node.create_client(
            GetMotionPlan, '/plan_kinematic_path', callback_group=self.svc_group)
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

        # ---------------- 执行器 ----------------
        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(self.node)
        self._running = True
        self._spin_thread = threading.Thread(target=self._spin, daemon=True)
        self._spin_thread.start()

        # ---------------- 运行时状态 ----------------
        self._stop_requested = False
        self._active_exec_goal = None
        self.preview_mode = False

        # 躺平 yaw 搜索范围（用户现场调整：只扫 -30° ~ 0°）
        self.lay_down_yaw_min = -30.0
        self.lay_down_yaw_max = 0.0
        self.lay_down_yaw_coarse_step = 5.0
        self.lay_down_yaw_fallback_full = True

        self._preview_trajs = []
        self._preview_start_state = None

        # ---------------- pump 钩子 ----------------
        # GUI 调 set_pump(QApplication.processEvents)；脚本里保持 None
        self._pump = None

        # 等 /joint_states 第一帧
        t0 = time.time()
        while self.latest_joints is None and time.time() - t0 < 5.0:
            self._do_pump()
            time.sleep(0.05)
        if self.latest_joints is None:
            raise RuntimeError('/joint_states 未就绪')

    # ------------------------------------------------------------- pump 相关
    def set_pump(self, fn):
        """GUI 注入 QApplication.processEvents 之类的回调。"""
        self._pump = fn

    def _do_pump(self):
        """安全地触发一次 GUI 事件循环（无 GUI 时为空操作）。"""
        if self._pump is not None:
            self._pump()

    # -------------------------------------------------------------- 后台线程
    def _spin(self):
        while self._running and rclpy.ok():
            try:
                self.executor.spin_once(timeout_sec=0.02)
            except Exception:
                break

    # --------------------------------------------------------------- 回调
    def _joint_cb(self, msg):
        self.latest_joints = msg

    def _imu_cb(self, msg):
        q = msg.orientation
        sp = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
        pd = math.degrees(math.asin(sp))
        if self.imu_filtered is None:
            self.imu_filtered = pd
        else:
            a = self.cfg.imu_filter_alpha
            self.imu_filtered = (1 - a) * self.imu_filtered + a * pd
        self.last_imu = time.time()

    # -------------------------------------------------------------- 取值
    def get_q_enc_5(self):
        if self.latest_joints is None:
            return None
        names = list(self.latest_joints.name)
        pos = list(self.latest_joints.position)
        out = []
        for n in self.cfg.joint_names:
            if n not in names:
                return None
            out.append(pos[names.index(n)])
        return np.array(out)

    # --------------------------------------------------------- 阻塞等待
    def _wait(self, fut, timeout=15.0):
        """等待 future 完成；主线程时驱动 GUI pump，避免界面冻结。"""
        is_main = threading.current_thread() is threading.main_thread()
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            if is_main:
                self._do_pump()
            time.sleep(0.01)
        return fut.done()

    def settle(self, dur):
        t0 = time.time()
        while time.time() - t0 < dur:
            self._do_pump()
            time.sleep(0.02)

    def get_imu_pitch_avg(self, dur=0.5):
        vals = []
        t0 = time.time()
        while time.time() - t0 < dur:
            self._do_pump()
            time.sleep(0.01)
            if self.imu_filtered is not None:
                vals.append(self.imu_filtered)
        if not vals:
            return None, None
        return float(np.mean(vals)), float(np.std(vals))

    # -------------------------------------------------------------- 急停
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

    # -------------------------------------------------------------- 关闭
    def shutdown(self):
        self._running = False
        # 等 spin 线程退出（rclpy.shutdown 后它不能再碰 context）
        try:
            self._spin_thread.join(timeout=1.0)
        except Exception:
            pass
        try:
            self.executor.shutdown(timeout_sec=1.0)
        except Exception:
            pass
        try:
            self.node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
