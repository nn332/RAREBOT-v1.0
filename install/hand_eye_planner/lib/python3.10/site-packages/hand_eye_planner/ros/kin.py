"""FK / IK 全部方法。方法体与原 ROSBridge 逻辑一致，常量改为 cfg 访问。"""
import math
import random
import numpy as np

from moveit_msgs.srv import GetPositionFK, GetPositionIK
from moveit_msgs.msg import JointConstraint

from ..math_utils import quat_to_R


class KinematicsMixin:
    # ---------------- FK ----------------
    def fk_link6(self, q_5):
        cfg = self.cfg
        req = GetPositionFK.Request()
        req.header.frame_id = cfg.base_frame
        req.fk_link_names = ['link6']
        req.robot_state.joint_state.name = cfg.JOINT_ALL
        req.robot_state.joint_state.position = list(q_5) + [0.0]
        fut = self.fk_client.call_async(req)
        if not self._wait(fut, 3.0):
            return None
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        pose = r.pose_stamped[0].pose
        R = quat_to_R((pose.orientation.x, pose.orientation.y,
                       pose.orientation.z, pose.orientation.w))
        return R, np.array([pose.position.x, pose.position.y, pose.position.z])

    def fk_link(self, link_name, q_5):
        cfg = self.cfg
        req = GetPositionFK.Request()
        req.header.frame_id = cfg.base_frame
        req.fk_link_names = [link_name]
        req.robot_state.joint_state.name = cfg.JOINT_ALL
        req.robot_state.joint_state.position = list(q_5) + [0.0]
        fut = self.fk_client.call_async(req)
        if not self._wait(fut, 3.0):
            return None
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        p = r.pose_stamped[0].pose.position
        return np.array([p.x, p.y, p.z])

    def fk_link_rot(self, link_name, q_5):
        cfg = self.cfg
        req = GetPositionFK.Request()
        req.header.frame_id = cfg.base_frame
        req.fk_link_names = [link_name]
        req.robot_state.joint_state.name = cfg.JOINT_ALL
        req.robot_state.joint_state.position = list(q_5) + [0.0]
        fut = self.fk_client.call_async(req)
        if not self._wait(fut, 3.0):
            return None
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        p = r.pose_stamped[0].pose
        return quat_to_R((p.orientation.x, p.orientation.y,
                          p.orientation.z, p.orientation.w))

    def tip_urdf(self, q_5):
        res = self.fk_link6(q_5)
        if res is None:
            return None
        R6, p6 = res
        return R6 @ self.cfg.TOOL_T + p6

    def tip_offline(self, q_5):
        if not self.offline.has_model():
            return None
        j1 = math.degrees(q_5[0])
        j2 = math.degrees(q_5[1])
        j3 = math.degrees(q_5[2])
        j2p = self.offline.j2_phys(j1, j2, j3)
        # [KNOWN ISSUE] offline.j2_phys 内部已加 _global_offset_deg，
        # 这里再加 j2_offset_deg（启动时被设成同一个值）= 双重偏移。
        # 保持原行为。若要修复，让 OfflineModel.double_offset = False，
        # 并把 _require_phys_j2 里的 self.bridge.j2_offset_deg 设为 0 即可。
        if self.j2_offset_deg:
            j2p += self.j2_offset_deg
        q = list(q_5)
        q[1] = math.radians(j2p)
        res = self.fk_link6(q)
        if res is None:
            return None
        R6, p6 = res
        return R6 @ self.cfg.TOOL_T + p6

    def tip_urdf_6(self, q_6):
        cfg = self.cfg
        req = GetPositionFK.Request()
        req.header.frame_id = cfg.base_frame
        req.fk_link_names = [cfg.ee_link]
        req.robot_state.joint_state.name = cfg.JOINT_ALL
        req.robot_state.joint_state.position = list(q_6)
        fut = self.fk_client.call_async(req)
        if not self._wait(fut, 3.0):
            return None
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        p = r.pose_stamped[0].pose.position
        return np.array([p.x, p.y, p.z])

    def _fk_tip_pose(self, q_5):
        cfg = self.cfg
        req = GetPositionFK.Request()
        req.header.frame_id = cfg.base_frame
        req.fk_link_names = [cfg.ee_link]
        req.robot_state.joint_state.name = cfg.JOINT_ALL
        req.robot_state.joint_state.position = list(q_5) + [0.0]
        fut = self.fk_client.call_async(req)
        if not self._wait(fut, 3.0):
            return None
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        return r.pose_stamped[0].pose

    def _fk_tip_pose_6(self, q_6):
        cfg = self.cfg
        req = GetPositionFK.Request()
        req.header.frame_id = cfg.base_frame
        req.fk_link_names = [cfg.ee_link]
        req.robot_state.joint_state.name = cfg.JOINT_ALL
        req.robot_state.joint_state.position = list(q_6)
        fut = self.fk_client.call_async(req)
        if not self._wait(fut, 3.0):
            return None
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        return r.pose_stamped[0].pose

    def get_j2_phys_imu(self, imu_dur=1.0):
        if self.imu_zero is None:
            return None
        imu_avg, _ = self.get_imu_pitch_avg(imu_dur)
        if imu_avg is None:
            return None
        return self.zero_phys + self.cfg.imu_sign * (imu_avg - self.imu_zero)

    # ---------------- IK ----------------
    def solve_ik(self, pos, quat, seed=None):
        cfg = self.cfg
        req = GetPositionIK.Request()
        req.ik_request.group_name = cfg.group_name
        req.ik_request.ik_link_name = cfg.ee_link
        if seed is not None:
            req.ik_request.robot_state.joint_state.name = cfg.JOINT_ALL
            req.ik_request.robot_state.joint_state.position = list(seed) + [0.0]
        req.ik_request.pose_stamped.header.frame_id = cfg.base_frame
        _fill_pose(req.ik_request.pose_stamped.pose, pos, quat)
        req.ik_request.timeout.sec = 5
        req.ik_request.avoid_collisions = False
        fut = self.ik_client.call_async(req)
        if not self._wait(fut, 10.0):
            return None
        return _extract_5(fut.result(), cfg.joint_names)

    def solve_ik_soft_j4(self, pos, quat, j4_hint, j4_tol=0.35, seed=None):
        cfg = self.cfg
        req = GetPositionIK.Request()
        req.ik_request.group_name = cfg.group_name
        req.ik_request.ik_link_name = cfg.ee_link
        if seed is not None:
            req.ik_request.robot_state.joint_state.name = cfg.JOINT_ALL
            req.ik_request.robot_state.joint_state.position = list(seed) + [0.0]
        jc4 = JointConstraint()
        jc4.joint_name = 'j4'
        jc4.position = float(j4_hint)
        jc4.tolerance_above = float(j4_tol)
        jc4.tolerance_below = float(j4_tol)
        jc4.weight = 1.0
        req.ik_request.constraints.joint_constraints.append(jc4)
        req.ik_request.pose_stamped.header.frame_id = cfg.base_frame
        _fill_pose(req.ik_request.pose_stamped.pose, pos, quat)
        req.ik_request.timeout.sec = 5
        req.ik_request.avoid_collisions = False
        fut = self.ik_client.call_async(req)
        if not self._wait(fut, 15.0):
            return None
        return _extract_5(fut.result(), cfg.joint_names)

    def solve_ik_6dof(self, pos, quat, seed=None, j6_hint=None, j6_tol=0.3):
        cfg = self.cfg
        req = GetPositionIK.Request()
        req.ik_request.group_name = cfg.group_name
        req.ik_request.ik_link_name = cfg.ee_link
        req.ik_request.robot_state.joint_state.name = cfg.JOINT_ALL
        if seed is not None:
            s6 = list(seed) + [0.0] if len(seed) < 6 else list(seed)
            req.ik_request.robot_state.joint_state.position = s6
        else:
            req.ik_request.robot_state.joint_state.position = [0.0] * len(cfg.JOINT_ALL)
        if j6_hint is not None:
            jc6 = JointConstraint()
            jc6.joint_name = cfg.JOINT_ALL[-1]
            jc6.position = float(j6_hint)
            jc6.tolerance_above = float(j6_tol)
            jc6.tolerance_below = float(j6_tol)
            jc6.weight = 1.0
            req.ik_request.constraints.joint_constraints.append(jc6)
        req.ik_request.pose_stamped.header.frame_id = cfg.base_frame
        _fill_pose(req.ik_request.pose_stamped.pose, pos, quat)
        req.ik_request.timeout.sec = 5
        req.ik_request.avoid_collisions = False
        fut = self.ik_client.call_async(req)
        if not self._wait(fut, 10.0):
            return None
        return _extract_6(fut.result(), cfg.JOINT_ALL)

    def solve_ik_j6_fixed(self, pos, quat, j6_value, seed=None):
        cfg = self.cfg
        req = GetPositionIK.Request()
        req.ik_request.group_name = cfg.group_name
        req.ik_request.ik_link_name = cfg.ee_link
        req.ik_request.robot_state.joint_state.name = cfg.JOINT_ALL
        s6 = (list(seed) + [0.0]) if (seed is not None and len(seed) < 6) \
             else (list(seed) if seed is not None else [0.0] * len(cfg.JOINT_ALL))
        s6[-1] = float(j6_value)
        req.ik_request.robot_state.joint_state.position = s6
        jc6 = JointConstraint()
        jc6.joint_name = cfg.JOINT_ALL[-1]
        jc6.position = float(j6_value)
        jc6.tolerance_above = 1e-3
        jc6.tolerance_below = 1e-3
        jc6.weight = 1.0
        req.ik_request.constraints.joint_constraints.append(jc6)
        req.ik_request.pose_stamped.header.frame_id = cfg.base_frame
        _fill_pose(req.ik_request.pose_stamped.pose, pos, quat)
        req.ik_request.timeout.sec = 5
        req.ik_request.avoid_collisions = False
        fut = self.ik_client.call_async(req)
        if not self._wait(fut, 10.0):
            return None
        out = _extract_6(fut.result(), cfg.JOINT_ALL)
        if out is None:
            return None
        out[-1] = float(j6_value)
        return out

    def _solve_ik_multi_seed(self, pos, quat, start_q5):
        random.seed(42)
        seeds = [list(start_q5)]
        for _ in range(9):
            s = [start_q5[i] + random.uniform(-0.5, 0.5) for i in range(5)]
            s[1] = max(0.0, min(1.5708, s[1]))
            s[4] = max(-3.1416, min(0.5236, s[4]))
            seeds.append(s)
        candidates = []
        for sd in seeds:
            q = self.solve_ik(pos, quat, seed=sd)
            if q is None:
                continue
            if q[1] < 0.0 or q[1] > 1.5708:
                continue
            if q[4] < -3.1416 or q[4] > 0.5236:
                continue
            candidates.append(q)
        if not candidates:
            return None
        return min(candidates, key=lambda q: sum(abs(q[i] - start_q5[i])
                                                  for i in range(5)))

    def _solve_ik_prefer_small_j23(self, pos, quat, seed,
                                    n_random=5, timeout=1.0):
        """多 seed 求解 IK，选择 j2 最小的解（躺平用）。
        评分：|j2| + 0.05*|j3|
        n_random: 额外随机 seed 数
        timeout: 单次 IK 超时（秒）
        """
        cfg = self.cfg
        random.seed(42)
        seeds = [list(seed)]
        for _ in range(n_random):
            s = [seed[i] + random.uniform(-0.6, 0.6) for i in range(5)]
            s[1] = max(0.0, min(1.5708, s[1]))
            s[4] = max(-3.1416, min(0.5236, s[4]))
            seeds.append(s)

        best = None
        best_score = 1e9
        for sd in seeds:
            if self._stop_requested:
                break
            req = GetPositionIK.Request()
            req.ik_request.group_name = cfg.group_name
            req.ik_request.ik_link_name = cfg.ee_link
            req.ik_request.robot_state.joint_state.name = cfg.JOINT_ALL
            req.ik_request.robot_state.joint_state.position = list(sd) + [0.0]
            req.ik_request.pose_stamped.header.frame_id = cfg.base_frame
            _fill_pose(req.ik_request.pose_stamped.pose, pos, quat)
            sec = int(timeout)
            nsec = int((timeout - sec) * 1e9)
            req.ik_request.timeout.sec = sec
            req.ik_request.timeout.nanosec = nsec
            req.ik_request.avoid_collisions = False
            fut = self.ik_client.call_async(req)
            if not self._wait(fut, timeout + 0.5):
                continue
            r = fut.result()
            if r is None or r.error_code.val != 1:
                continue
            if len(r.solution.joint_state.position) < 5:
                continue
            names = list(r.solution.joint_state.name)
            pos6 = list(r.solution.joint_state.position)
            out = []
            ok = True
            for n in cfg.joint_names:
                if n not in names:
                    ok = False
                    break
                out.append(pos6[names.index(n)])
            if not ok:
                continue
            if out[1] < 0.0 or out[1] > 1.5708:
                continue
            if out[4] < -3.1416 or out[4] > 0.5236:
                continue
            score = abs(out[1]) + 0.05 * abs(out[2])
            if score < best_score:
                best_score = score
                best = out
        return best

    def _solve_ik_with_locks(self, pos, quat, lock_dict, seed,
                             tol_rad=0.005, timeout=3.0):
        cfg = self.cfg
        req = GetPositionIK.Request()
        req.ik_request.group_name = cfg.group_name
        req.ik_request.ik_link_name = cfg.ee_link
        req.ik_request.robot_state.joint_state.name = cfg.JOINT_ALL
        req.ik_request.robot_state.joint_state.position = list(seed) + [0.0]

        for name, val in lock_dict.items():
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(val)
            jc.tolerance_above = float(tol_rad)
            jc.tolerance_below = float(tol_rad)
            jc.weight = 1.0
            req.ik_request.constraints.joint_constraints.append(jc)

        req.ik_request.pose_stamped.header.frame_id = cfg.base_frame
        _fill_pose(req.ik_request.pose_stamped.pose, pos, quat)
        sec = int(timeout)
        req.ik_request.timeout.sec = sec
        req.ik_request.timeout.nanosec = int((timeout - sec) * 1e9)
        req.ik_request.avoid_collisions = False

        fut = self.ik_client.call_async(req)
        if not self._wait(fut, timeout + 2.0):
            return None
        r = fut.result()
        if r is None or r.error_code.val != 1:
            return None
        names = list(r.solution.joint_state.name)
        pos6 = list(r.solution.joint_state.position)
        out = []
        for n in cfg.joint_names:
            if n not in names:
                return None
            out.append(pos6[names.index(n)])
        for i, name in enumerate(cfg.joint_names):
            if name in lock_dict:
                if abs(out[i] - lock_dict[name]) > tol_rad * 2:
                    return None
        return out

    def _get_tip_corrected(self, q_5, tip_pos_target, use_offline=True):
        if not use_offline or not self.offline.has_model():
            return np.array(tip_pos_target, dtype=float)
        p_enc = self.tip_urdf(q_5)
        p_off = self.tip_offline(q_5)
        if p_enc is None or p_off is None:
            return np.array(tip_pos_target, dtype=float)
        return np.array(tip_pos_target, dtype=float) - (p_off - p_enc)


# ---------------- 模块级辅助 ----------------
def _fill_pose(pose, pos, quat):
    pose.position.x = float(pos[0])
    pose.position.y = float(pos[1])
    pose.position.z = float(pos[2])
    pose.orientation.x = float(quat[0])
    pose.orientation.y = float(quat[1])
    pose.orientation.z = float(quat[2])
    pose.orientation.w = float(quat[3])


def _extract_5(r, joint_names):
    if r is None or r.error_code.val != 1:
        return None
    if len(r.solution.joint_state.position) < 5:
        return None
    names = list(r.solution.joint_state.name)
    pos6 = list(r.solution.joint_state.position)
    out = []
    for n in joint_names:
        if n not in names:
            return None
        out.append(pos6[names.index(n)])
    return out


def _extract_6(r, joint_all):
    if r is None or r.error_code.val != 1:
        return None
    if len(r.solution.joint_state.position) < len(joint_all):
        return None
    names = list(r.solution.joint_state.name)
    pos6 = list(r.solution.joint_state.position)
    out = []
    for n in joint_all:
        if n not in names:
            return None
        out.append(pos6[names.index(n)])
    return out
