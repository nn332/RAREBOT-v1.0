"""动作序列编排：build / start / resume / stop / _run / _exec_step。

纯逻辑，不碰 Qt 控件；通过 pyqtSignal 通知 MainWindow。
仍依赖 QApplication 事件循环（经 bridge._do_pump 间接调用），
与 main_window.__init__ 里 bridge.set_pump 配合。
"""
import math
import time

import numpy as np
from PyQt5.QtCore import QObject, pyqtSignal


class SequenceRunner(QObject):
    log = pyqtSignal(str)                # 文本日志
    step_changed = pyqtSignal(int, int)  # (当前 idx, 总数)
    paused = pyqtSignal()                # 进入单步暂停
    finished = pyqtSignal(bool)          # 序列结束（True=成功跑完）
    save_ready = pyqtSignal(bool)        # 是否有轨迹可保存

    def __init__(self, bridge, cfg):
        super().__init__()
        self.bridge = bridge
        self.cfg = cfg
        self._seq = []
        self._idx = 0
        self._running = False
        self._single = True
        self._paused = False

    # ---------------------------------------------------------------- build
    def build(self, A_base_m, B_base_m):
        if A_base_m is None or B_base_m is None:
            return None
        q_start = self.bridge.get_q_enc_5()
        if q_start is None:
            return None
        pose = self.bridge._fk_tip_pose(q_start)
        if pose is None:
            return None
        q_quat = (pose.orientation.x, pose.orientation.y,
                  pose.orientation.z, pose.orientation.w)

        A = A_base_m
        B = B_base_m
        A_down = A + np.array([0.0, 0.0, -self.cfg.drop_depth_m])

        return [
            {'desc': '1. 移动到 A', 'type': 'pose', 'pos': A, 'quat': q_quat},
            {'desc': '2. 垂直向下 1m', 'type': 'pose', 'pos': A_down, 'quat': q_quat},
            {'desc': '3. 姿态倾斜 10°', 'type': 'tilt',
             'angle': self.cfg.tilt_angle_deg},
            {'desc': '4. 姿态恢复', 'type': 'tilt',
             'angle': -self.cfg.tilt_angle_deg},
            {'desc': '5. 竖直提升 1m', 'type': 'pose', 'pos': A, 'quat': q_quat},
            {'desc': '6. 移动到 B', 'type': 'pose', 'pos': B, 'quat': q_quat},
            {'desc': '7. 躺平', 'type': 'lay_down',
             'j5_target': -210.0,
             'angle': self.cfg.lay_down_angle_deg,
             'yaw': self.cfg.lay_down_yaw_deg,
             'waypoints': self.cfg.lay_down_num_waypoints},
            {'desc': '8. 躺平反向回退', 'type': 'lay_down_reverse'},
            {'desc': '9. 回归零位', 'type': 'zero'},
        ]

    # ---------------------------------------------------------------- start
    def start(self, seq, single_step, preview):
        if self._running:
            self.log.emit('⚠️ 序列运行中')
            return
        self._seq = list(seq)
        self._idx = 0
        self._single = bool(single_step)
        self._running = True
        self._paused = False
        self.bridge.reset_stop()
        self.bridge.preview_mode = bool(preview)
        if self.bridge.preview_mode:
            self._single = False
        # 清空累积
        self.bridge._preview_trajs = []
        self.bridge._preview_start_state = None

        self.log.emit('=' * 50)
        self.log.emit(
            f'▶ 开始序列（{"单步" if self._single else "全自动"}'
            f'{" · 预览" if self.bridge.preview_mode else ""}）')
        self.log.emit('=' * 50)
        self._run()

    def resume(self):
        if self._paused:
            self._paused = False
            self.log.emit('▶ 继续')

    def request_stop(self):
        self.bridge.request_stop()
        self._paused = False

    # ---------------------------------------------------------------- run
    def _run(self):
        success = False
        try:
            q_cur = self.bridge.get_q_enc_5()
            self.log.emit(
                f'🔍 运行参数：_single={self._single}  '
                f'preview_mode={self.bridge.preview_mode}  '
                f'steps={len(self._seq)}')
            while self._idx < len(self._seq):
                self.bridge._do_pump()
                if self.bridge.is_stop():
                    self.log.emit('🛑 急停中断')
                    break

                step = self._seq[self._idx]
                self.step_changed.emit(self._idx, len(self._seq))
                self.log.emit(
                    f'\n▶ [{self._idx+1}/{len(self._seq)}] {step["desc"]}')
                self.bridge._do_pump()

                ok, q_next = self._exec_step(step, q_cur)
                if not ok:
                    self.log.emit('❌ 动作失败，停止')
                    break
                if q_next is not None:
                    q_cur = q_next
                self._idx += 1
                self.step_changed.emit(self._idx, len(self._seq))
                self.bridge._do_pump()

                if self.bridge.is_stop():
                    self.log.emit('🛑 急停中断')
                    break

                if self._single and self._idx < len(self._seq):
                    self._paused = True
                    self.paused.emit()
                    self.log.emit('⏸ 单步暂停，点"下一步"继续')
                    while self._paused and not self.bridge.is_stop():
                        self.bridge._do_pump()
                        time.sleep(0.05)

            if self._idx >= len(self._seq):
                self.log.emit('\n🎉 序列完成')
                success = True
                if self.bridge._preview_trajs:
                    merged = self.bridge.merge_preview_trajs()
                    if merged:
                        dur = 0.0
                        if merged.points:
                            tfs = merged.points[-1].time_from_start
                            dur = tfs.sec + tfs.nanosec * 1e-9
                        self.log.emit(
                            f'📊 已合并 {len(self.bridge._preview_trajs)} 段 → '
                            f'{len(merged.points)} 点，总时长 {dur:.2f}s')
                        self.log.emit('💡 点"💾 保存序列"保存到文件，'
                                      '或"🎬 演示已保存"直接回放')
                        self.save_ready.emit(True)
        except Exception as e:
            import traceback
            self.log.emit(f'❌ 序列异常: {e}\n{traceback.format_exc()}')
        finally:
            self._running = False
            self._paused = False
            self.finished.emit(success)

    # ------------------------------------------------------------ exec step
    def _exec_step(self, step, q_cur):
        t = step['type']
        if t == 'pose':
            return self.bridge.send_goal_pose_offline(
                step['pos'], step['quat'], start_q5=q_cur,
                desc=step['desc'])

        elif t == 'tilt':
            if not self.bridge.preview_mode:
                q_latest = self.bridge.get_q_enc_5()
                if q_latest is not None:
                    dev_tilt = max(
                        abs(math.degrees(q_latest[i] - q_cur[i]))
                        for i in range(5))
                    if dev_tilt > 0.2:
                        self.log.emit(
                            f'  ℹ️ {step["desc"]}: q_cur 过时 '
                            f'{dev_tilt:.2f}°，用实时值')
                        q_cur = list(q_latest)
            return self.bridge.cartesian_rotate_step(
                q_cur, step['angle'], yaw_deg=0.0,
                j4_tol=self.cfg.cart_j4_tol, label=step['desc'])

        elif t == 'lay_down':
            if not self.bridge.preview_mode:
                q_latest = self.bridge.get_q_enc_5()
                if q_latest is not None:
                    dev = max(
                        abs(math.degrees(q_latest[i] - q_cur[i]))
                        for i in range(5))
                    if dev > 0.3:
                        self.log.emit(
                            f'  ℹ️ {step["desc"]}: q_cur 过时 '
                            f'{dev:.2f}°，用实时值')
                        q_cur = list(q_latest)

            ok_main, q_after = self.bridge.lay_down_tip_fixed(
                q_cur,
                j5_target_deg=step.get('j5_target', -210.0),
                j4_target=0.0,
                label=step['desc'] + '-主躺平',
                vel=self.cfg.offline_step_vel)

            if ok_main and q_after is not None:
                j5_planned_deg = math.degrees(q_after[4])
                self.log.emit(
                    f'  📊 主躺平规划终点 j5={j5_planned_deg:.2f}°')
                if j5_planned_deg <= -90.0:
                    self.log.emit(
                        f'  ✅ 主躺平成功（j5={j5_planned_deg:.1f}° ≤ -90°）')
                else:
                    self.log.emit(
                        f'  ⚠️ 主躺平只到 j5={j5_planned_deg:.1f}°'
                        f'（需 ≤ -90° 才算成功）')
            else:
                q_now_lay = self.bridge.get_q_enc_5()
                if q_now_lay is not None:
                    j5_planned_deg = math.degrees(q_now_lay[4])
                    self.log.emit(
                        f'  ⚠️ 主躺平未成功，当前实际 j5={j5_planned_deg:.1f}°')
                else:
                    j5_planned_deg = math.degrees(q_cur[4])
                    self.log.emit(
                        f'  ⚠️ 主躺平未成功，无法读实际，'
                        f'用 q_cur j5={j5_planned_deg:.1f}°')

            return ok_main, q_after

        elif t == 'lay_down_reverse':
            return self.bridge.lay_down_reverse(
                q_cur, label=step['desc'],
                vel=self.cfg.offline_step_vel)

        elif t == 'near_zero':
            return self.bridge.go_to_near_zero(start_q5=q_cur)

        elif t == 'zero':
            return self.bridge.go_to_zero(start_q5=q_cur)

        return False, None
