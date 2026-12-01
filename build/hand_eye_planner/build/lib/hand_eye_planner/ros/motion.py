"""规划 / 执行 / 笛卡尔旋转 / 重定时 / 预览发布。"""
import math
import time
import random
import numpy as np

from moveit_msgs.msg import (
    Constraints, JointConstraint, RobotState,
    MotionPlanRequest, WorkspaceParameters,
    DisplayTrajectory, RobotTrajectory,
)
from moveit_msgs.srv import GetMotionPlan, GetCartesianPath
from moveit_msgs.action import ExecuteTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose

from ..math_utils import slerp_quat, quat_from_axis_angle, quat_mul


class MotionMixin:
    # ============ 规划 ============
    def plan_traj(self, q_target_5, vel=0.10, acc=0.10,
                  start_q5=None, timeout=15.0):
        cfg = self.cfg
        req = GetMotionPlan.Request()
        mpr = MotionPlanRequest()
        mpr.group_name = cfg.group_name
        mpr.num_planning_attempts = 10
        mpr.allowed_planning_time = 10.0
        mpr.max_velocity_scaling_factor = vel
        mpr.max_acceleration_scaling_factor = acc
        ws = WorkspaceParameters()
        ws.min_corner.x = -3.0; ws.min_corner.y = -3.0; ws.min_corner.z = -3.0
        ws.max_corner.x = 3.0;  ws.max_corner.y = 3.0;  ws.max_corner.z = 3.0
        mpr.workspace_parameters = ws
        if start_q5 is not None:
            mpr.start_state.joint_state.name = cfg.JOINT_ALL
            mpr.start_state.joint_state.position = list(start_q5) + [0.0]
        jcs = []
        for name, p in zip(cfg.JOINT_ALL, list(q_target_5) + [0.0]):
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
        if self.preview_mode:
            traj_dur = 0.0
            n_pts_preview = 0
            if traj is not None and traj.joint_trajectory.points:
                n_pts_preview = len(traj.joint_trajectory.points)
                last = traj.joint_trajectory.points[-1].time_from_start
                traj_dur = last.sec + last.nanosec * 1e-9
            preview_wait = max(0.5, traj_dur)
            print(f'  📺 预览：轨迹 {n_pts_preview} 点，'
                  f'最后点 t={traj_dur:.3f}s，将等待 {preview_wait:.3f}s（1:1）')
            self._publish_display_traj(traj)
            t0 = time.time()
            while time.time() - t0 < preview_wait:
                self._do_pump()
                time.sleep(0.02)
            print(f'  📺 预览完成（实际等待 {time.time()-t0:.3f}s）')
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

    # ============ 预览发布 ============
    def _publish_display_traj(self, traj):
        if traj is None:
            return
        self._preview_trajs.append(traj)
        try:
            traj.joint_trajectory.header.stamp = self.node.get_clock().now().to_msg()
        except Exception:
            pass

        display = DisplayTrajectory()
        display.model_id = ''
        rs = RobotState()
        rs.joint_state.name = list(self.cfg.JOINT_ALL)
        if traj.joint_trajectory.points:
            rs.joint_state.position = list(traj.joint_trajectory.points[0].positions)
        else:
            q = self.get_q_enc_5()
            rs.joint_state.position = (list(q) + [0.0]) if q is not None else [0.0]*6
        display.trajectory_start = rs
        display.trajectory.append(traj)

        self.display_pub.publish(display)
        self._do_pump()
        time.sleep(0.1)

        n_pts = len(traj.joint_trajectory.points)
        if n_pts > 0:
            last = traj.joint_trajectory.points[-1].time_from_start
            dur = last.sec + last.nanosec * 1e-9
            print(f'  📺 发布到 RViz：{n_pts} 点，时长 {dur:.2f}s'
                  f'（累积 {len(self._preview_trajs)} 段）')
        else:
            print('  📺 发布到 RViz：空轨迹')

    def _publish_display_trajs(self, traj_list, start_q5):
        if not traj_list:
            return
        self._preview_trajs.extend(traj_list)
        first_traj = traj_list[0]

        rs = RobotState()
        rs.joint_state.name = list(self.cfg.JOINT_ALL)
        if first_traj.joint_trajectory.points:
            rs.joint_state.position = list(first_traj.joint_trajectory.points[0].positions)
        else:
            rs.joint_state.position = (
                list(start_q5) + [0.0]) if start_q5 is not None else [0.0]*6

        display = DisplayTrajectory()
        display.model_id = ''
        display.trajectory_start = rs
        for t in traj_list:
            display.trajectory.append(t)

        for _ in range(3):
            self.display_pub.publish(display)
            self._do_pump()
            time.sleep(0.05)
        print(f'  📺 发布 {len(traj_list)} 段（累积 {len(self._preview_trajs)} 段）')

    # ============ 离线表一步到位 ============
    def send_goal_pose_offline(self, p_target_m, quat, start_q5, desc='move'):
        p_target_m = np.asarray(p_target_m, dtype=float)

        if not self.preview_mode:
            q_now = self.get_q_enc_5()
            if q_now is not None:
                dev = max(abs(math.degrees(q_now[i] - start_q5[i])) for i in range(5))
                if dev > 3.0:
                    print(f'  ⚠️ {desc}: start_q5 和实际偏差 {dev:.1f}°，用实际值')
                    start_q5 = list(q_now)

        q_predict = list(start_q5)
        delta_bend = None
        q_ik_final = None

        for _ in range(self.cfg.offline_predict_iters):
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

        traj = self.plan_traj(q_ik_final, vel=self.cfg.offline_step_vel,
                              acc=0.10, start_q5=list(start_q5))
        if traj is None:
            print(f'  ❌ {desc}: 规划失败')
            return False, None

        ok, msg = self.execute_traj_blocking(traj, timeout=120.0)
        if not ok:
            print(f'  ❌ {desc}: 执行失败 {msg}')
            return False, None

        if self.preview_mode:
            pts = traj.joint_trajectory.points
            q_end = list(pts[-1].positions[:5]) if pts else list(q_ik_final)
            print(f'  ✅ {desc}: [预览] 已发布，返回规划末点')
            return True, q_end

        self.settle(1.0)
        q_after = self.get_q_enc_5()
        p_actual = self.tip_offline(q_after) if q_after is not None else None
        if p_actual is not None:
            e = (p_actual - p_target_m) * 1000.0
            print(f'  ✅ {desc}: |e|={np.linalg.norm(e):.1f}mm  '
                  f'e=({e[0]:+.1f},{e[1]:+.1f},{e[2]:+.1f})')
        return True, q_after

    # ============ 关节目标 ============
    def _send_goal_joint(self, target_q5, start_q5=None, desc='joint',
                         vel=None):
        if vel is None:
            vel = self.cfg.offline_step_vel
        if not self.preview_mode:
            q_now = self.get_q_enc_5()
            if q_now is not None:
                if start_q5 is None:
                    start_q5 = list(q_now)
                else:
                    dev = max(abs(math.degrees(q_now[i] - start_q5[i]))
                              for i in range(5))
                    if dev > 3.0:
                        print(f'  ⚠️ {desc}: start_q5 和实际偏差 {dev:.1f}°，用实际值')
                        start_q5 = list(q_now)
        elif start_q5 is None:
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
                                  vel=None, max_iters=3, tol_deg=0.03):
        if vel is None:
            vel = self.cfg.offline_step_vel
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
            print(f'  {desc} 第 {i+1} 次：最大误差 {max_err:.3f}°')

            if max_err < tol_deg:
                return True, list(q_actual)
            q_cur = list(q_actual)

        print(f'  ⚠️ {desc}：{max_iters} 次后仍 > {tol_deg}°')
        return False, list(q_actual)

    def go_to_near_zero(self, start_q5=None):
        return self._send_goal_joint([0.15]*5, start_q5, '近零')

    def go_to_zero(self, start_q5=None):
        return self._send_goal_joint_precise([0.0]*5, start_q5, '归零',
                                              max_iters=3, tol_deg=0.03)

    # ============ 笛卡尔旋转 ============
    def cartesian_rotate_step(self, start_q5, angle_deg, yaw_deg=0.0,
                               use_yaw_offset=True, max_step=0.005,
                               j4_tol=None, label='cart'):
        if j4_tol is None:
            j4_tol = self.cfg.cart_j4_tol
        if start_q5 is None or self._stop_requested:
            return False, None

        if not self.preview_mode:
            q_now = self.get_q_enc_5()
            if q_now is not None:
                dev = max(abs(math.degrees(q_now[i] - start_q5[i])) for i in range(5))
                if dev > 3.0:
                    print(f'  ⚠️ {label}: start_q5 和实际偏差 {dev:.1f}°，用实际值')
                    start_q5 = list(q_now)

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

        q_rot = quat_from_axis_angle(rot_axis, angle)
        q_end = quat_mul(q_rot, q_start)

        wp = Pose()
        wp.position.x = float(tip_pos[0])
        wp.position.y = float(tip_pos[1])
        wp.position.z = float(tip_pos[2])
        wp.orientation.x = float(q_end[0])
        wp.orientation.y = float(q_end[1])
        wp.orientation.z = float(q_end[2])
        wp.orientation.w = float(q_end[3])

        req = GetCartesianPath.Request()
        req.header.frame_id = self.cfg.base_frame
        req.start_state.joint_state.name = self.cfg.JOINT_ALL
        req.start_state.joint_state.position = list(start_q5) + [0.0]
        req.group_name = self.cfg.group_name
        req.link_name = self.cfg.ee_link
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

    def _follow_cartesian_with_branch_lock(self, q_start5, wp_start_pose, wp_end_pose,
                                            n_steps, j5_direction, j4_tol=0.4,
                                            pos_tol_mm=1.5, label='cart',
                                            j5_limit_deg=None):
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

            q_ik = self.solve_ik_soft_j4(p_target, quat_t,
                                          j4_hint=j4_prev, j4_tol=j4_tol,
                                          seed=q_prev)
            if q_ik is None:
                q_ik = self._solve_ik_prefer_small_j23(
                    p_target, quat_t, seed=q_prev, n_random=3, timeout=0.5)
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
                print(f'  ❌ {label} {i}/{n_steps}: j5 反弹')
                return False, None
            if j5_direction > 0 and dj5 < -0.05:
                print(f'  ❌ {label} {i}/{n_steps}: j5 反弹')
                return False, None

            if j5_limit_deg is not None:
                j5_deg = math.degrees(q_ik[4])
                if (j5_direction < 0 and j5_deg < j5_limit_deg) or \
                   (j5_direction > 0 and j5_deg > j5_limit_deg):
                    print(f'  ⚠️ {label} {i}/{n_steps}: j5={j5_deg:.1f}° 越限，回退一步')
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
              f'{math.degrees(q_list[-1][4]):.1f}°')
        return True, q_list

    # ============ 轨迹构造 ============
    def _build_joint_traj_from_qlist(self, q_list, duration, sample_dt=0.01):
        if not q_list or len(q_list) < 2:
            return None
        q_list = [list(q) + [0.0] if len(q) < 6 else list(q) for q in q_list]
        n = max(10, int(duration / sample_dt) + 1)
        t = np.linspace(0.0, duration, n)
        u = t / duration
        phi = u*u*u*(u*(u*6.0 - 15.0) + 10.0)

        jt = JointTrajectory()
        jt.header.frame_id = self.cfg.base_frame
        jt.joint_names = list(self.cfg.JOINT_ALL)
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
        wp = Pose()
        wp.position.x = float(pos[0])
        wp.position.y = float(pos[1])
        wp.position.z = float(pos[2])
        wp.orientation.x = float(quat[0])
        wp.orientation.y = float(quat[1])
        wp.orientation.z = float(quat[2])
        wp.orientation.w = float(quat[3])
        return wp

    def _cross_singularity_joint_traj(self, q_start, q_end, duration,
                                       label='跨奇异', sample_dt=0.01):
        qs = list(q_start) + [0.0] if len(q_start) < 6 else list(q_start)
        qe = list(q_end) + [0.0] if len(q_end) < 6 else list(q_end)
        n_joints = len(qs)

        n = max(10, int(duration / sample_dt) + 1)
        t = np.linspace(0, duration, n)
        u = t / duration
        phi = u*u*u*(u*(u*6.0 - 15.0) + 10.0)

        jt = JointTrajectory()
        jt.header.frame_id = self.cfg.base_frame
        jt.joint_names = list(self.cfg.JOINT_ALL)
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

    # ============ 重定时 ============
    def _tilt_progress_to_time(self, u):
        if u <= 1.0/3.0:
            return (u / (1.0/3.0)) * 0.5
        elif u <= 2.0/3.0:
            return 0.5 + ((u - 1.0/3.0) / (1.0/3.0)) * 0.3
        else:
            return 0.8 + ((u - 2.0/3.0) / (1.0/3.0)) * 0.2

    def _time_to_tilt_progress(self, tnorm):
        if tnorm <= 0.5:
            return (tnorm / 0.5) * (1.0/3.0)
        elif tnorm <= 0.8:
            return 1.0/3.0 + ((tnorm - 0.5) / 0.3) * (1.0/3.0)
        else:
            return 2.0/3.0 + ((tnorm - 0.8) / 0.2) * (1.0/3.0)

    def _retime_uniform_arclength(self, merged_rt, total_duration, sample_dt=0.01):
        pts = list(merged_rt.joint_trajectory.points)
        if len(pts) < 4:
            return merged_rt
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
        diffs = np.diff(positions, axis=0)
        dists = np.linalg.norm(diffs, axis=1)
        s = np.concatenate([[0.0], np.cumsum(dists)])
        S = s[-1]
        if S < 1e-6:
            return merged_rt
        keep = [0]
        for i in range(1, n):
            if s[i] - s[keep[-1]] > 1e-9:
                keep.append(i)
            else:
                keep[-1] = i
        s = s[keep]
        positions = positions[keep]
        S = s[-1]
        T = total_duration
        n_samples = int(round(T / sample_dt)) + 1
        t_new = np.linspace(0.0, T, n_samples)
        s_new = S * t_new / T
        pos_new = np.zeros((n_samples, positions.shape[1]))
        for j in range(positions.shape[1]):
            pos_new[:, j] = np.interp(s_new, s, positions[:, j])
        vel = np.gradient(pos_new, sample_dt, axis=0)
        acc = np.gradient(vel, sample_dt, axis=0)

        jt = JointTrajectory()
        jt.header = merged_rt.joint_trajectory.header
        jt.joint_names = list(merged_rt.joint_trajectory.joint_names)
        for i in range(n_samples):
            jp = JointTrajectoryPoint()
            jp.positions = list(pos_new[i])
            jp.velocities = list(vel[i])
            jp.accelerations = list(acc[i])
            sec = int(t_new[i])
            nsec = int((t_new[i] - sec) * 1e9)
            jp.time_from_start = Duration(sec=sec, nanosec=nsec)
            jt.points.append(jp)
        new_rt = RobotTrajectory()
        new_rt.joint_trajectory = jt

        v_norm = np.linalg.norm(vel, axis=1)
        print(f'  🌀 匀速弧长重定时：{n_samples} 点，'
              f'|v| 范围 [{v_norm.min():.4f}, {v_norm.max():.4f}] rad/s')
        return new_rt

    def _retime_smooth(self, rt, total_duration, sample_dt=0.01, label=''):
        pts = rt.joint_trajectory.points
        if len(pts) < 2:
            return rt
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
        diffs = np.diff(positions, axis=0)
        ds = np.linalg.norm(diffs, axis=1)
        s = np.concatenate([[0.0], np.cumsum(ds)])
        S = float(s[-1])
        if S < 1e-9:
            return rt
        keep = [0]
        for i in range(1, len(s)):
            if s[i] - s[keep[-1]] > 1e-9:
                keep.append(i)
            else:
                keep[-1] = i
        s = s[keep]
        positions = positions[keep]
        S = s[-1]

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

        pos_new = np.zeros((n, positions.shape[1]))
        for j in range(positions.shape[1]):
            pos_new[:, j] = np.interp(s_new, s, positions[:, j])
        vel = np.gradient(pos_new, sample_dt, axis=0)
        acc = np.gradient(vel, sample_dt, axis=0)
        v_norm = np.linalg.norm(vel, axis=1)
        peak_ratio = v_norm.max() / max(v_norm.mean(), 1e-9)
        print(f'  🌀 [{label}] smootherstep 重定时：{n} 点，'
              f'|v|峰={v_norm.max():.4f} 均={v_norm.mean():.4f}  '
              f'峰均比={peak_ratio:.2f}')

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
        # ★ 原代码末尾多贴了一段重复的"提取位置"死代码，已删除。
        return new_rt
