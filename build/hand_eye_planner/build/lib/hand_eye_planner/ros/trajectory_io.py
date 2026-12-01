"""轨迹合并 / JSON 保存加载 / 回放执行。

只依赖 bridge 的公开方法，不碰 GUI。
  - merge_preview_trajs      使用 self._preview_trajs
  - save_merged_trajectory   由调用方传 path
  - load_trajectory_json     由调用方传 path
  - execute_saved_trajectory 可选 go_to_start_first
"""
import json
import time

import numpy as np

from builtin_interfaces.msg import Duration
from moveit_msgs.msg import RobotState, RobotTrajectory
from moveit_msgs.msg import DisplayTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class TrajectoryIOMixin:
    def merge_preview_trajs(self):
        """把 _preview_trajs 里 N 段 RobotTrajectory 合并成单个 JointTrajectory"""
        if not self._preview_trajs:
            return None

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
                jp.velocities = (list(pt.velocities) if pt.velocities
                                 else [0.0] * len(pt.positions))
                jp.accelerations = (list(pt.accelerations) if pt.accelerations
                                    else [0.0] * len(pt.positions))
                jp.effort = list(pt.effort) if pt.effort else []
                jp.time_from_start = Duration(sec=sec, nanosec=nsec)
                merged.points.append(jp)

            if jt.points:
                last_tfs = jt.points[-1].time_from_start
                time_offset_ns += last_tfs.sec * 1_000_000_000 + last_tfs.nanosec
                time_offset_ns += 10_000_000   # 段间 10ms 间隔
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
                'vel': ([round(v, 6) for v in pt.velocities]
                        if pt.velocities else []),
                'acc': ([round(a, 6) for a in pt.accelerations]
                        if pt.accelerations else []),
            })
        data = {
            'version': '1.0',
            'created': time.strftime('%Y-%m-%d %H:%M:%S'),
            'frame_id': merged.header.frame_id or self.cfg.base_frame,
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

        jt = JointTrajectory()
        jt.header.frame_id = data.get('frame_id', self.cfg.base_frame)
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
            jp.velocities = list(p.get('vel') or [0.0] * len(p['pos']))
            jp.accelerations = list(p.get('acc') or [0.0] * len(p['pos']))
            jp.time_from_start = Duration(sec=sec, nanosec=nsec)
            jt.points.append(jp)

        rt = RobotTrajectory()
        rt.joint_trajectory = jt
        return rt, data

    def execute_saved_trajectory(self, path, preview_only=False,
                                  go_to_start_first=False):
        """加载 + 预览/执行 已保存轨迹
        preview_only=True:      只发布到 RViz，不实际执行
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

        # 先对比机器人与轨迹起点
        q_start6 = list(rt.joint_trajectory.points[0].positions)
        q_start5 = q_start6[:5]
        q_now = self.get_q_enc_5()
        if q_now is not None:
            diff = np.abs(np.array(q_start6)
                          - np.array(list(q_now) + [0.0]))
            max_diff_deg = float(np.degrees(np.max(diff)))
            print(f'  📏 当前位置与轨迹起点最大偏差 {max_diff_deg:.1f}°')
            if max_diff_deg > 30.0:
                print(f'  ⚠️ 偏差较大，直接执行可能触发速度限制/碰撞保护')

        # ===== 预览模式：只发布到 RViz =====
        if preview_only:
            display = DisplayTrajectory()
            display.model_id = ''
            rs = RobotState()
            rs.joint_state.name = list(self.cfg.JOINT_ALL)
            rs.joint_state.position = q_start6
            display.trajectory_start = rs
            display.trajectory.append(rt)
            for _ in range(3):
                self.display_pub.publish(display)
                self._do_pump()
                time.sleep(0.1)
            print(f'  📺 已发布到 /display_planned_path（预览模式，机器人不动）')
            return True, 'preview'

        # ===== 先走到起点（可选） =====
        if go_to_start_first:
            print(f'  🔧 先走到轨迹起点 ...')
            ok, _ = self._send_goal_joint(q_start5,
                                           start_q5=q_now,
                                           desc='回放前归位')
            if not ok:
                return False, '走到起点失败'
            self.settle(0.5)

        # ===== 实际执行 =====
        self.preview_mode = False
        ok, msg = self.execute_traj_blocking(rt, timeout=600.0)
        return ok, msg
