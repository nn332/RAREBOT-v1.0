"""主窗口：组装 GUI + 转发事件给 bridge / runner / analyzer。

目标：< 350 行。所有重复的业务逻辑已搬出到
sequence_runner / calibration / offline.reachability / vision.pnp。
"""
import math
import os
import threading
import time

import cv2
import numpy as np
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import (
    QApplication,
    QHBoxLayout,
    QInputDialog,
    QMainWindow,
    QMessageBox,
    QScrollArea,
    QVBoxLayout,
    QWidget,
)

from ..math_utils import make_T_base_cam
from ..offline.reachability import ReachabilityAnalyzer
from ..vision import pnp as vision_pnp
from .calibration import (
    apply_imu_calibration,
    require_phys_j2,
    sample_imu,
)
from .camera_widget import CameraWidget
from .panels import (
    HandEyePanel,
    ImuPanel,
    LogPanel,
    PointSelectPanel,
    SequencePanel,
)
from .sequence_runner import SequenceRunner


class MainWindow(QMainWindow):
    def __init__(self, bridge):
        super().__init__()
        self.bridge = bridge
        self.cfg = bridge.cfg

        # ★ 关键：把 GUI 事件泵交给 bridge（之后所有 _do_pump / _wait 才能驱动界面）
        bridge.set_pump(QApplication.processEvents)

        # 场景数据
        self.corners_mm = None
        self.T_cam_obj = None
        self.point_a_px = None
        self.point_b_px = None
        self.A_base_m = None
        self.B_base_m = None

        # 可达性
        self.reach = ReachabilityAnalyzer(bridge, self.cfg)
        self._reach_computing = False
        self._pending_reach_result = None
        self._pending_reach_error = None
        self._reach_poll_timer = None

        # IMU
        self._imu_sample = None

        # 序列
        self.runner = SequenceRunner(bridge, self.cfg)

        self._build_ui()
        self._connect_signals()
        self._start_camera()

        # 启动后强制确认大臂物理角度
        QTimer.singleShot(300, self._require_phys_j2)

    # ---------------------------------------------------------------- UI
    def _build_ui(self):
        self.setWindowTitle(
            '平面点选 → A/B → 动作序列（离线表 + 急停 + 单步/全自动）')
        self.resize(1300, 950)

        central = QWidget()
        h = QHBoxLayout(central)
        h.setContentsMargins(4, 4, 4, 4)
        h.setSpacing(4)

        # 左：相机 + 点选按钮
        left = QVBoxLayout()
        self.cam_widget = CameraWidget()
        left.addWidget(self.cam_widget, stretch=1)
        self.point_panel = PointSelectPanel()
        left.addWidget(self.point_panel)
        h.addLayout(left, stretch=5)

        # 右：滚动面板
        right_scroll = QScrollArea()
        right_scroll.setWidgetResizable(True)
        right_scroll.setStyleSheet('QScrollArea{border:none;}')
        right_inner = QWidget()
        right = QVBoxLayout(right_inner)

        self.hand_eye_panel = HandEyePanel(self.cfg.hand_eye)
        right.addWidget(self.hand_eye_panel)
        self.imu_panel = ImuPanel()
        right.addWidget(self.imu_panel)
        self.seq_panel = SequencePanel()
        right.addWidget(self.seq_panel)
        self.log_panel = LogPanel()
        right.addWidget(self.log_panel)
        right.addStretch()

        right_scroll.setWidget(right_inner)
        h.addWidget(right_scroll, stretch=4)

        self.setCentralWidget(central)
        self.statusBar().showMessage('请点 4 角点、A、B')

    def _connect_signals(self):
        # 相机
        self.cam_widget.points_changed.connect(self._on_points_changed)
        self.cam_widget.point_a_changed.connect(self._on_a_changed)
        self.cam_widget.point_b_changed.connect(self._on_b_changed)

        # 点选
        self.point_panel.pick_4_clicked.connect(self._on_pick_4)
        self.point_panel.pick_a_clicked.connect(self._on_pick_a)
        self.point_panel.pick_b_clicked.connect(self._on_pick_b)
        self.point_panel.clear_clicked.connect(self._on_clear)
        self.point_panel.reach_clicked.connect(self._on_generate_reach)

        # IMU
        self.imu_panel.sample_clicked.connect(self._on_imu_sample)
        self.imu_panel.confirm_clicked.connect(self._on_imu_confirm)

        # 序列按钮
        self.seq_panel.start_clicked.connect(self._on_start_seq)
        self.seq_panel.resume_clicked.connect(self._on_resume)
        self.seq_panel.save_clicked.connect(self._on_save_sequence)
        self.seq_panel.preview_clicked.connect(self._on_preview_saved)
        self.seq_panel.demo_clicked.connect(self._on_demo_saved)
        self.seq_panel.estop_clicked.connect(self._on_estop)

        # SequenceRunner 信号
        self.runner.log.connect(self._log)
        self.runner.step_changed.connect(self._on_step_changed)
        self.runner.paused.connect(
            lambda: self.seq_panel.set_resume_enabled(True))
        self.runner.save_ready.connect(self.seq_panel.set_save_enabled)
        self.runner.finished.connect(self._on_seq_finished)

    # ---------------------------------------------------------------- 相机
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

    # ---------------------------------------------------------------- 点选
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
        self._log('已清空')

    # ------------------------------------------------------------ 点选回调
    def _on_points_changed(self, pts):
        if len(pts) < 4:
            self.T_cam_obj = None
            return
        self._recompute_plane()

    def _on_a_changed(self, pt):
        if pt is None:
            self.A_base_m = None
            self._refresh_pts_display()
            return
        self.point_a_px = pt
        A = self._pixel_to_base(pt[0], pt[1])
        if A is None:
            self._log('❌ A 点反算失败')
            return
        self.A_base_m = A
        self._refresh_pts_display()

    def _on_b_changed(self, pt):
        if pt is None:
            self.B_base_m = None
            self._refresh_pts_display()
            return
        self.point_b_px = pt
        B = self._pixel_to_base(pt[0], pt[1])
        if B is None:
            self._log('❌ B 点反算失败')
            return
        self.B_base_m = B
        self._refresh_pts_display()

        # 评估 B 点可达性
        self._log('🔍 评估 B 点可达性 ...')
        QApplication.processEvents()
        try:
            j5_min, main_ok = self.reach.eval_point(B)
            self._log(f'  主躺平最远 j5={j5_min:.1f}°  '
                      f'{"✅ ≤ -90° 可达" if main_ok else "❌ 达不到 -90°"}')
            if main_ok:
                self.cam_widget.set_b_color((0, 200, 0))
                icon = QMessageBox.Information
            else:
                self.cam_widget.set_b_color((0, 0, 200))
                icon = QMessageBox.Warning
            msg = (f'B 点位置：\n'
                   f'  ({B[0]*1000:+.1f}, {B[1]*1000:+.1f}, '
                   f'{B[2]*1000:+.1f}) mm\n'
                   f'  水平 r = '
                   f'{math.sqrt(B[0]**2 + B[1]**2)*1000:.1f}mm\n\n'
                   f'【主躺平】\n  j5 最远可达：{j5_min:.1f}°\n'
                   + ('  ✅ ≤ -90° 可达（主躺平成功）\n' if main_ok
                      else '  ❌ 达不到 -90°（主躺平会失败）\n'))
            QMessageBox(icon, 'B 点可达性评估', msg, QMessageBox.Ok).exec_()
        except Exception as e:
            self._log(f'  ⚠️ 可达性评估失败: {e}')

    def _recompute_plane(self):
        pts = self.cam_widget.points
        if len(pts) < 4:
            self.T_cam_obj = None
            return
        try:
            T_base_cam = make_T_base_cam(self.cfg.hand_eye)
            T_cam_obj, corners_mm, errs_mean, errs_max = \
                vision_pnp.recompute_plane(
                    pts, self.cfg.K, self.cfg.DIST,
                    self.cfg.obj_w_mm, self.cfg.obj_l_mm,
                    T_base_cam)
            if T_cam_obj is None:
                return
            self.T_cam_obj = T_cam_obj
            self.corners_mm = corners_mm
            self._refresh_pts_display(errs_mean, errs_max)
        except Exception as e:
            self._log(f'❌ PnP 失败: {e}')

    def _refresh_pts_display(self, errs_mean=None, errs_max=None):
        lines = []
        if errs_mean is not None:
            lines.append(f'PnP: {errs_mean:.2f}px / {errs_max:.2f}px')
        if self.corners_mm is not None:
            for i in range(4):
                c = self.corners_mm[i]
                lines.append(
                    f'P{i+1}:({c[0]:+.1f},{c[1]:+.1f},{c[2]:+.1f})')
        if self.A_base_m is not None:
            A = self.A_base_m * 1000
            lines.append(f'A :({A[0]:+.1f},{A[1]:+.1f},{A[2]:+.1f})')
        if self.B_base_m is not None:
            B = self.B_base_m * 1000
            lines.append(f'B :({B[0]:+.1f},{B[1]:+.1f},{B[2]:+.1f})')
        text = '\n'.join(lines) if lines else '点 4 角点 → A → B'
        self.point_panel.set_display(text)

    def _pixel_to_base(self, u, v):
        if self.T_cam_obj is None:
            return None
        T_base_cam = make_T_base_cam(self.cfg.hand_eye)
        return vision_pnp.pixel_to_base(
            u, v, self.T_cam_obj, self.cfg.K, T_base_cam)

    # ---------------------------------------------------------------- 可达性
    def _on_generate_reach(self):
        if len(self.cam_widget.points) < 4:
            QMessageBox.warning(self, '提示', '请先点 4 个角点')
            return
        if self._reach_computing:
            QMessageBox.warning(self, '提示', '正在计算中，请稍候...')
            return
        self._reach_computing = True
        self._log('🔲 生成可达区域（后台计算，约 15~30 秒）')
        QApplication.processEvents()

        T_cam_obj = self.T_cam_obj
        frame_shape = (self.cam_widget.frame.shape
                       if self.cam_widget.frame is not None else (480, 640, 3))
        pts_copy = list(self.cam_widget.points)

        def _bg():
            try:
                profile = self.reach.profile()
                mask, boundary = self.reach.boundary_px(
                    profile, pts_copy, T_cam_obj, frame_shape, step=10)
                self._pending_reach_result = (mask, boundary, profile)
            except Exception as e:
                import traceback
                self._pending_reach_error = f'{e}\n{traceback.format_exc()}'

        self._pending_reach_result = None
        self._pending_reach_error = None
        threading.Thread(target=_bg, daemon=True).start()

        self._reach_poll_timer = QTimer()
        self._reach_poll_timer.timeout.connect(self._check_reach_result)
        self._reach_poll_timer.start(200)

    def _check_reach_result(self):
        if self._pending_reach_error is not None:
            self._reach_poll_timer.stop()
            self._reach_computing = False
            self._log(f'❌ 可达性计算失败: {self._pending_reach_error}')
            return
        if self._pending_reach_result is None:
            return
        self._reach_poll_timer.stop()
        self._reach_computing = False
        mask, boundary, profile = self._pending_reach_result
        self.cam_widget.set_reach_overlay(mask_bgr=mask,
                                          boundary_px=boundary)
        n_boundary = len(boundary) if boundary else 0
        self._log(f'✅ 可达边界已生成（{n_boundary} 个边界像素）')
        for z, r_min, r_max in profile:
            if r_min is None:
                self._log(f'   z={z:.3f}m: 不可达')
            else:
                self._log(f'   z={z:.3f}m: r∈[{r_min:.2f}, {r_max:.2f}]m')
        self._log('   青色粗线=主躺平可达区域边界')

    # ---------------------------------------------------------------- IMU
    def _on_imu_sample(self):
        self.statusBar().showMessage('📡 采样中...')
        QApplication.processEvents()
        sample = sample_imu(self.bridge, dur=1.5)
        if sample is None:
            QMessageBox.warning(self, '采样失败', '无 IMU 或 joint_states')
            self.statusBar().showMessage('')
            return
        self._imu_sample = sample
        self.imu_panel.set_sampled(sample['imu_avg'],
                                    sample['imu_std'], sample['j2'])
        self.statusBar().showMessage('')

    def _on_imu_confirm(self):
        if self._imu_sample is None:
            return
        try:
            zero_phys = float(self.imu_panel.get_phys_j2_text())
        except ValueError:
            QMessageBox.warning(self, '输入错误', '需数字')
            return
        if apply_imu_calibration(self.bridge, self._imu_sample, zero_phys):
            self.imu_panel.set_confirmed(
                self._imu_sample['imu_avg'], zero_phys)
            self._log(
                f'IMU 标定 imu_zero={self._imu_sample["imu_avg"]:+.3f}°  '
                f'zero_phys={zero_phys:+.3f}°')

    # ------------------------------------------------------ 物理 j2 校准
    def _require_phys_j2(self):
        ok = require_phys_j2(self, self.bridge)
        self.seq_panel.set_start_enabled(ok)
        self.seq_panel.set_demo_enabled(ok)

    # ---------------------------------------------------------------- 序列
    def _on_start_seq(self):
        if self.runner._running:
            QMessageBox.warning(self, '提示', '序列运行中')
            return
        if self.A_base_m is None or self.B_base_m is None:
            QMessageBox.warning(self, '提示', '请先选 A 和 B')
            return
        seq = self.runner.build(self.A_base_m, self.B_base_m)
        if seq is None:
            QMessageBox.warning(self, '提示', '构建序列失败')
            return

        self.seq_panel.set_start_enabled(False)
        self.seq_panel.set_save_enabled(False)
        self.seq_panel.set_resume_enabled(False)
        self.seq_panel.set_sequence(seq, 0)

        single = self.seq_panel.is_single()
        preview = self.seq_panel.is_preview()
        self._log(f'🔧 启动参数：单步={single}  预览={preview}')   # ★ 新增
        self.runner.start(seq, single, preview)

    def _on_step_changed(self, idx, _total):
        self.seq_panel.set_sequence(self.runner._seq, idx)

    def _on_resume(self):
        self.seq_panel.set_resume_enabled(False)
        self.runner.resume()

    def _on_estop(self):
        self._log('🛑 用户触发急停')
        self.runner.request_stop()
        self.seq_panel.set_resume_enabled(False)
        self.statusBar().showMessage('🛑 急停中...')

    def _on_seq_finished(self, success):
        self.seq_panel.set_start_enabled(True)
        self.seq_panel.set_resume_enabled(False)
        self.statusBar().showMessage(
            '✅ 序列完成' if success else '❌ 序列中止')

    def _on_save_sequence(self):
        if not self.bridge._preview_trajs:
            QMessageBox.warning(self, '提示',
                                '没有轨迹可保存，请先跑一次预览')
            return
        save_dir = self.cfg.save_dir
        os.makedirs(save_dir, exist_ok=True)
        fname = f'seq_{time.strftime("%Y%m%d_%H%M%S")}.json'
        path = os.path.join(save_dir, fname)
        ok, msg = self.bridge.save_merged_trajectory(path)
        if ok:
            self._log(f'💾 {msg}')
            QMessageBox.information(
                self, '保存成功',
                f'{msg}\n\n下一次可点"🎬 演示已保存"回放')
        else:
            QMessageBox.warning(self, '保存失败', msg)

    def _on_preview_saved(self):
        path = self._choose_saved_file('选择要预览的序列')
        if not path:
            return
        self._log(f'\n👁 预览：{os.path.basename(path)}')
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
        path = self._choose_saved_file('选择要演示的序列')
        if not path:
            return
        reply = QMessageBox.question(
            self, '确认执行',
            f'文件：\n{os.path.basename(path)}\n\n'
            f'⚠️ 机器人将实际运动，是否继续？',
            QMessageBox.Yes | QMessageBox.No)
        if reply != QMessageBox.Yes:
            return
        self._log(f'\n🎬 开始演示：{os.path.basename(path)}')
        self.bridge.reset_stop()
        self.seq_panel.set_demo_enabled(False)
        QApplication.processEvents()
        try:
            ok, msg = self.bridge.execute_saved_trajectory(
                path, go_to_start_first=True)
            if ok:
                self._log('✅ 演示完成')
            else:
                self._log(f'❌ 演示失败: {msg}')
        finally:
            self.seq_panel.set_demo_enabled(True)

    def _choose_saved_file(self, title):
        save_dir = self.cfg.save_dir
        os.makedirs(save_dir, exist_ok=True)
        files = sorted(
            [f for f in os.listdir(save_dir) if f.endswith('.json')],
            reverse=True)
        if not files:
            QMessageBox.warning(self, '无文件',
                                f'目录为空：{save_dir}\n\n'
                                f'先跑一次预览并保存')
            return None
        item, ok = QInputDialog.getItem(
            self, title,
            f'目录：{save_dir}\n（最近 20 个，倒序）',
            files[:20], 0, False)
        if not ok or not item:
            return None
        return os.path.join(save_dir, item)

    # ---------------------------------------------------------------- 日志
    def _log(self, msg):
        ts = time.strftime('%H:%M:%S')
        self.log_panel.append(f'[{ts}] {msg}')
        print(f'[{ts}] {msg}')

    # ---------------------------------------------------------------- 关闭
    def closeEvent(self, e):
        self.runner.request_stop()
        time.sleep(0.2)
        try:
            self.bridge.shutdown()
        except Exception:
            pass
        if hasattr(self, 'cap'):
            self.cap.release()
        e.accept()
