"""躺平相关：小臂诊断、yaw 搜索、主躺平 + 反向回退。

方法体与原 ROSBridge 保持一致，只做以下替换：
  TOOL_T / BASE_FRAME / JOINT_ALL / OFFLINE_STEP_VEL → self.cfg.XXX
  _quat_from_axis_angle / _quat_mul                  → math_utils 里同名（去掉下划线）
  QApplication.processEvents()                       → self._do_pump()
  _trapz_t_norm（math_utils 里的私有名）              → 原样 import
  原 _precompute_reach_profile 里 self.bridge.xxx 的笔误 → self.xxx
"""
import math
import time

import numpy as np

from builtin_interfaces.msg import Duration
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ..math_utils import (
    quat_to_R,
    quat_from_axis_angle,
    quat_mul,
    _trapz_t_norm,          # math_utils 里保持原名，按原逻辑复用
)


class LayDownMixin:
    # ============ 小臂几何诊断 ============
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

        d = tip - p3
        horiz = float(np.linalg.norm(d[:2]))
        vert = float(abs(d[2]))
        total = math.sqrt(horiz * horiz + vert * vert)
        if total < 1e-6:
            return None
        ratio = vert / total

        p_sh = self.fk_link('link1', q5)
        if p_sh is None:
            p_sh = self.fk_link('link2', q5)
        upper_elev = 0.0
        if p_sh is not None:
            du = p3 - p_sh
            hz = float(np.linalg.norm(du[:2]))
            if hz > 1e-6:
                upper_elev = math.degrees(math.atan2(du[2], hz))

        fv = p4 - p3
        fn = float(np.linalg.norm(fv))
        forearm_angle = None
        if fn > 1e-6:
            cos_a = float(np.clip(fv[2] / fn, -1.0, 1.0))
            forearm_angle = math.degrees(math.acos(cos_a))

        tv = tip - p6
        tn = float(np.linalg.norm(tv))
        tool_angle = None
        if tn > 1e-6:
            cos_a = float(np.clip(tv[2] / tn, -1.0, 1.0))
            tool_angle = math.degrees(math.acos(cos_a))

        return (horiz * 1000.0, vert * 1000.0, ratio, upper_elev,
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
        p_link6 = np.array(wp_pos) - R_tip @ self.cfg.TOOL_T
        print(f'  🔬 小臂长 L_forearm = {L_forearm*1000:.1f}mm  '
              f'（若≈800mm 说明 link3 是肘部）')
        print(f'  🔬 link6 目标 = ({p_link6[0]*1000:+.1f}, '
              f'{p_link6[1]*1000:+.1f}, {p_link6[2]*1000:+.1f})mm')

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

    # ============ yaw 枚举 ============
    def _find_best_lay_down_yaw(self, start_q5, angle_total, yaw_default_deg,
                                 rot_axis, q_start_quat, wp_pos,
                                 n_random=1):
        """yaw 枚举：窄范围粗扫 → 最优附近细化 → 全失败回退全范围
        评分以 j2 最小为主，j3 tie-breaker，j4 过大惩罚
        返回 (best_yaw_deg, q_end_best)
        """
        q_rot = quat_from_axis_angle(rot_axis, angle_total)
        q_tilted = quat_mul(q_rot, q_start_quat)
        j4_start = start_q5[3]

        best_yaw = yaw_default_deg
        best_q = None
        best_score = 1e9
        best_j2 = best_j3 = None
        t_start = time.time()

        # 诊断：小臂竖直构型是否可达（用躺平后的姿态）
        self.diagnose_forearm_vertical(wp_pos, q_tilted, start_q5)

        def eval_yaw(yc):
            """求某个 yaw 的 IK，返回 (q_ik, j2_deg, j3_deg, score, d_j4) 或 None"""
            if self._stop_requested:
                return None
            yaw_rad = math.radians(yc)
            q_yaw = quat_from_axis_angle([0.0, 0.0, 1.0], yaw_rad)
            q_end = quat_mul(q_yaw, q_tilted)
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

                fi = self._forearm_info(q_ik)
                extra = ''
                if fi is not None:
                    h, v, ratio, elev, fa, ta = fi
                    fa_s = f'{fa:.0f}°' if fa is not None else '---'
                    ta_s = f'{ta:.0f}°' if ta is not None else '---'
                    extra = (f'  实际向量Z角={fa_s}  工具Z角={ta_s}  '
                             f'大臂仰角={elev:+.1f}°')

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

        # ===== 阶段 2：在最优附近细化（2.5° → 1°） =====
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

    # ============ 主躺平 ============
    def lay_down_tip_fixed(self, start_q5, j5_target_deg=-210.0,
                            j4_target=0.0, label='躺平', vel=None):
        """主躺平：tip 严格固定（物理位置），J1 锁死，J4→0，J5 向 j5_target_deg 推进
        - 规划时用离线表（use_offline=True），考虑柔性补偿
        - 目标位置用 tip_offline（物理位置），不用 tip_urdf（URDF 位置）
        - j5 位置用 smootherstep，时间均匀分布
        """
        if vel is None:
            vel = self.cfg.offline_step_vel
        if start_q5 is None:
            return False, None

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
        print(f'  🔒 {label}: J1 锁死 = {j1_actual_deg:+.2f}°  '
              f'J4 → {math.degrees(j4_target):+.2f}°')
        print(f'  🎯 {label}: J5 {j5s:+.1f}° → {j5_target_deg:+.1f}°')

        # ===== 步 1：仅 J4 → 目标 =====
        d_j4 = math.degrees(j4_target - start_q5[3])
        if abs(d_j4) > 0.05:
            print(f'  🔧 {label}-步1: 仅 J4 {j4s:+.2f}° → '
                  f'{math.degrees(j4_target):+.2f}°  (Δ={d_j4:+.2f}°)')

            if self.preview_mode:
                q_start6 = list(start_q5) + ([0.0] if len(start_q5) < 6 else [])
                q_start6 = (q_start6 + [0.0] * 6)[:6]
            else:
                q_now_step1 = self.get_q_enc_5()
                if q_now_step1 is not None:
                    q_start6 = list(q_now_step1[:5]) + [0.0]
                    q_start6 = (q_start6 + [0.0] * 6)[:6]
                    dev1 = max(abs(math.degrees(q_now_step1[i] - start_q5[i]))
                               for i in range(5))
                    if dev1 > 1.0:
                        print(f'  ⚠️ {label}-步1: 起点偏差 {dev1:.2f}°，用实际值')
                else:
                    q_start6 = list(start_q5) + ([0.0] if len(start_q5) < 6 else [])
                    q_start6 = (q_start6 + [0.0] * 6)[:6]

            q_end6 = list(q_start6)
            q_end6[3] = j4_target

            jt1 = JointTrajectory()
            jt1.header.frame_id = self.cfg.base_frame
            jt1.joint_names = list(self.cfg.JOINT_ALL)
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

        # seed 跟踪（从上一次解出发，±8° 范围搜，20 倍加速）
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

        # 二分法扫描（9 次 IK 代替 180 次）
        _scan_t0 = time.perf_counter()
        j2_t, j3_t, err_t, ok_target = _check_reachable(j5_target_deg)
        if ok_target:
            j5_last_reachable = j5_target_deg
            print(f'    ✅ 目标 j5={j5_target_deg:.1f}° 直接可达')
        else:
            j2_s = f'{j2_t:.1f}' if j2_t is not None else 'None'
            j3_s = f'{j3_t:.1f}' if j3_t is not None else 'None'
            print(f'    ⚠️ 目标 j5={j5_target_deg:.1f}° 不可达（err={err_t:.1f}mm '
                  f'j2={j2_s}° j3={j3_s}°），二分搜索边界')
            j5_lo = j5s2            # 起点可达
            j5_hi = j5_target_deg   # 目标不可达
            for _iter in range(9):
                j5_mid = (j5_lo + j5_hi) / 2.0
                _, _, _, ok_mid = _check_reachable(j5_mid)
                if ok_mid:
                    j5_lo = j5_mid
                else:
                    j5_hi = j5_mid
            j5_last_reachable = j5_lo
            print(f'    ✅ 二分结果：可达 {j5_lo:.2f}° / 不可达 {j5_hi:.2f}°')

        _scan_t1 = time.perf_counter()
        print(f'  ⏱️ 扫描耗时 {(_scan_t1-_scan_t0):.1f}s')

        j5_target_actual = j5_last_reachable
        print(f'  🎯 {label}: j5 最远可达 {j5_target_actual:+.2f}° '
              f'（目标 {j5_target_deg:+.1f}°，差 {j5_target_actual - j5_target_deg:+.1f}°）')
        if abs(j5_target_actual - j5_target_deg) > 2.0:
            print(f'  ⚠️ {label}: 受 j2/j3 限位影响，'
                  f'j5 最多只能到 {j5_target_actual:.2f}°')

        if abs(j5_target_actual - j5s2) < 1.0:
            print(f'  ❌ {label}: j5 几乎无法推进（{j5s2:.1f}° → {j5_target_actual:.1f}°）')
            return False, None

        j5_success_threshold_deg = self.cfg.lay_down_j5_success_threshold_deg
        if j5_target_actual > j5_success_threshold_deg:
            print(f'  🛑 {label}: j5 最远 {j5_target_actual:.1f}° > 成功阈值 '
                  f'{j5_success_threshold_deg:.1f}°，不执行主躺平轨迹')
            q_not_moved = list(start_q5) + ([0.0] if len(start_q5) < 6 else [])
            return False, list(q_not_moved[:5])

        # ===== 步 2：生成轨迹（j5 位置 smootherstep + use_offline=True）=====
        n_steps = 140
        traj_qs = []
        _gen_t0 = time.perf_counter()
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
                _elapsed = time.perf_counter() - _gen_t0
                _ms_per_pt = _elapsed / k * 1000
                print(f'    [点 {k:2d}/{n_steps}] j5={j5_k:+7.2f}° → '
                      f'j2={j2_k:+6.2f}° j3={j3_k:+6.2f}°  误差={err:.2f}mm  '
                      f'[累计 {_elapsed:.1f}s, {_ms_per_pt:.0f}ms/点]')

        if len(traj_qs) < 3:
            print(f'  ❌ {label}: 有效点太少（{len(traj_qs)}）')
            return False, None
        _gen_t1 = time.perf_counter()
        print(f'  ⏱️ 生成阶段总耗时 {(_gen_t1-_gen_t0):.1f}s')

        if hasattr(self, '_ik_stats'):
            _s = self._ik_stats
            _total = _s.get('fast', 0) + _s.get('full', 0)
            if _total > 0:
                print(f'  ⏱️ IK 命中：快速 {_s.get("fast",0)}/{_total} '
                      f'({_s.get("fast",0)*100/_total:.0f}%)  '
                      f'全范围 {_s.get("full",0)}/{_total}')

        # 诊断：离线表视角 vs 物理目标位置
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
        jt.header.frame_id = self.cfg.base_frame
        jt.joint_names = list(self.cfg.JOINT_ALL)
        total_duration = self.cfg.lay_down_total_duration_sec
        n_pts = len(traj_qs)

        j5_range = j5_target_actual - j5s2
        if abs(j5_range) < 1e-6:
            j5_range = 1.0

        # t=0 帧：预览用规划值，执行用实时值
        if self.preview_mode:
            start_q6 = list(start2[:5]) + [0.0]
            start_q6 = (start_q6 + [0.0] * 6)[:6]
        else:
            q_now_step2 = self.get_q_enc_5()
            if q_now_step2 is not None:
                start_q6 = list(q_now_step2[:5]) + [0.0]
                start_q6 = (start_q6 + [0.0] * 6)[:6]
                dev_step2 = max(
                    abs(math.degrees(q_now_step2[i] - start2[i]))
                    for i in range(5))
                if dev_step2 > 1.0:
                    print(f'  ⚠️ {label}: 步2起点偏差 {dev_step2:.2f}°'
                          f'（规划值 vs 实际值），用实际值作 t=0')
            else:
                start_q6 = list(start2[:5]) + [0.0]
                start_q6 = (start_q6 + [0.0] * 6)[:6]

        jp_start = JointTrajectoryPoint()
        jp_start.positions = list(start_q6)
        jp_start.time_from_start = Duration(sec=0, nanosec=0)
        jt.points.append(jp_start)

        # 过渡帧（偏差 > 0.5° 时加）
        T_SETTLE = 0.3
        if not self.preview_mode:
            q_plan_start = list(start2[:5]) + [0.0]
            q_plan_start = (q_plan_start + [0.0] * 6)[:6]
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
                        t_pt = (pt.time_from_start.sec
                                + pt.time_from_start.nanosec * 1e-9)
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
                    dv = (math.degrees(q1[j_idx] - jt.points[0].positions[j_idx])
                          / max(1e-6, t1_s - t0_s))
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
                diffs = [abs(math.degrees(q_check[i] - planned_end[i]))
                         for i in range(5)]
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

        print(f'  ✅ {label}: 躺平完成（规划终点 '
              f'j5={math.degrees(q_final_planned[4]):.2f}°）')
        return True, list(q_final_planned)

    # ============ 反向回退 ============
    def lay_down_reverse(self, start_q5, label='躺平反向回退', vel=None):
        """躺平反向回退：从躺平终点回到 B 点姿态
        梯形速度曲线（起止速度 0，中间匀速，默认 30 秒）
        t=0 帧用执行时的实时值 + 0.3s 过渡帧
        """
        if vel is None:
            vel = self.cfg.offline_step_vel
        if start_q5 is None:
            return False, None
        if (not hasattr(self, '_last_lay_down_traj')
                or self._last_lay_down_traj is None):
            print(f'  ❌ {label}: 无躺平轨迹可回退（请先跑一次躺平）')
            return False, None

        traj_info = self._last_lay_down_traj
        traj_qs_fwd = traj_info['traj_qs']
        start_q_orig = traj_info['start_q']
        total_duration = self.cfg.lay_down_reverse_total_duration_sec

        traj_qs_rev = list(reversed(traj_qs_fwd))

        print(f'  🔄 {label}: 执行反向回退')
        print(f'  🔄 {label}: 从 j5={math.degrees(traj_qs_rev[0][4]):+.1f}° '
              f'→ j5={math.degrees(traj_qs_rev[-1][4]):+.1f}°')
        print(f'  🔄 {label}: 共 {len(traj_qs_rev)} 点，'
              f'时长 {total_duration:.1f}s（梯形）')

        jt = JointTrajectory()
        jt.header.frame_id = self.cfg.base_frame
        jt.joint_names = list(self.cfg.JOINT_ALL)
        n_pts = len(traj_qs_rev)

        # t=0 帧：预览用规划值，执行用实时值
        if self.preview_mode:
            start_q6_rev = list(traj_qs_rev[0])
        else:
            q_now_rev = self.get_q_enc_5()
            if q_now_rev is not None:
                start_q6_rev = list(q_now_rev[:5]) + [0.0]
                start_q6_rev = (start_q6_rev + [0.0] * 6)[:6]
                dev_rev = max(abs(math.degrees(q_now_rev[i] - start_q5[i]))
                              for i in range(5))
                if dev_rev > 1.0:
                    print(f'  ⚠️ {label}: 起点偏差 {dev_rev:.2f}°'
                          f'（传入值 vs 实际值），用实际值')
            else:
                start_q6_rev = list(start_q5[:5]) + [0.0]
                start_q6_rev = (start_q6_rev + [0.0] * 6)[:6]

        jp_start = JointTrajectoryPoint()
        jp_start.positions = list(start_q6_rev)
        jp_start.time_from_start = Duration(sec=0, nanosec=0)
        jt.points.append(jp_start)

        # 过渡帧：只在执行模式加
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
            # i=0 已作为过渡帧（t=T_SETTLE）加过，跳过避免时间戳重复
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

        if self.preview_mode:
            print(f'  📺 {label}: 预览模式（未实际执行）')
            return True, list(traj_qs_rev[-1][:5])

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
