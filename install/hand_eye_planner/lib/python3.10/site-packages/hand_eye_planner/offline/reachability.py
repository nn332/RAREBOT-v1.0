"""可达区域分析（纯算法，不依赖 GUI）。

统一了原 MainWindow 里 6 个方法：
  _precompute_reach_profile        → profile()
  _generate_reach_boundary         → boundary_px()
  _evaluate_B_reachability         → eval_point()
  _precompute_reach_bbox           → bbox()
  _generate_reach_mask_from_bbox   ┐
  _generate_reach_mask_from_table  │
  _generate_reach_mask_from_boundaries ┘ → 全部删除（从未被按钮调用）

原 bridge 里同名 _precompute_reach_profile 有 self.bridge.xxx 笔误，也已删除。
"""
import math
import time

import numpy as np
import cv2


class ReachabilityAnalyzer:
    def __init__(self, bridge, cfg):
        self.bridge = bridge
        self.cfg = cfg
        # 外参不变，构造时一次性算 T_base_cam
        from ..math_utils import make_T_base_cam
        self.T_base_cam = make_T_base_cam(cfg.hand_eye)

    # ---------------------------------------------------------------- profile
    def profile(self, z_levels=None, r_scan=None,
                main_j5_deg=-90.0, tol_mm=5.0):
        """主躺平可达区域的 z-r 分层曲线。

        返回：[(z, r_min|None, r_max|None), ...]
        """
        if z_levels is None:
            z_levels = [-0.75 + k * 0.075 for k in range(0, 11)]
        if r_scan is None:
            r_scan = [0.5 + k * 0.1 for k in range(0, 18)]

        _t0 = time.time()
        print(f'  🔍 预计算可达区域分层曲线 ...')

        def is_reachable(r, z):
            j2_t, j3_t, err = self.bridge.planar_ik_j5_fixed(
                r, z, main_j5_deg)
            return (j2_t is not None and err < tol_mm
                    and 0 <= j2_t <= 90
                    and -89 <= j3_t <= 89)

        profile = []
        for z in z_levels:
            reachable = [r for r in r_scan if is_reachable(r, z)]
            if not reachable:
                profile.append((z, None, None))
                print(f'    z={z:.3f}m: 不可达  耗时 {time.time()-_t0:.1f}s')
                continue

            # r_min 二分
            r_min_coarse = min(reachable)
            r_lo = max(0.4, r_min_coarse - 0.1)
            r_hi = r_min_coarse
            for _ in range(3):
                r_mid = (r_lo + r_hi) / 2.0
                if is_reachable(r_mid, z):
                    r_hi = r_mid
                else:
                    r_lo = r_mid
            r_min = r_hi

            # r_max 二分
            r_max_coarse = max(reachable)
            r_lo = r_max_coarse
            r_hi = min(2.3, r_max_coarse + 0.1)
            for _ in range(3):
                r_mid = (r_lo + r_hi) / 2.0
                if is_reachable(r_mid, z):
                    r_lo = r_mid
                else:
                    r_hi = r_mid
            r_max = r_lo

            profile.append((z, r_min, r_max))
            print(f'    z={z:.3f}m: r∈[{r_min:.2f}, {r_max:.2f}]  '
                  f'耗时 {time.time()-_t0:.1f}s')

        print(f'  ✅ 分层曲线完成  {len(profile)} 层  '
              f'总耗时 {time.time()-_t0:.1f}s')
        return profile

    # ------------------------------------------------------------- boundary
    def boundary_px(self, profile, points_px, T_cam_obj, frame_shape,
                    step=10):
        """在 4 角点框内逐格采样 → 提取可达区域边界像素 + 蒙版。

        参数
        ----
        profile     : profile() 的返回值
        points_px   : list[(u, v)]，4 角点像素
        T_cam_obj   : solvePnP 返回的 4x4
        frame_shape : (h, w) 或 frame.shape
        step        : 采样步长（像素）

        返回
        ----
        (mask_bgr, boundary_cells)
            mask_bgr       : (h, w, 3) uint8，青色折线画可达边界
            boundary_cells : list[(u, v)]，凸包后的边界像素
        """
        if T_cam_obj is None or len(points_px) < 4 or not profile:
            h, w = frame_shape[:2]
            return np.zeros((h, w, 3), dtype=np.uint8), None

        h, w = frame_shape[:2]
        poly = np.array(points_px, dtype=np.int32).reshape((-1, 1, 2))

        xs = [p[0] for p in points_px]
        ys = [p[1] for p in points_px]
        x_min = int(max(0, min(xs)))
        x_max = int(min(w, max(xs)))
        y_min = int(max(0, min(ys)))
        y_max = int(min(h, max(ys)))

        n_rows = (y_max - y_min) // step + 1
        n_cols = (x_max - x_min) // step + 1
        reachable = np.zeros((n_rows, n_cols), dtype=np.int8)
        # 0 = 不在多边形内；-1 = 多边形内但不可达；1 = 可达

        _t0 = time.time()
        n_inside = 0
        n_reach = 0

        for i_row in range(n_rows):
            v = y_min + i_row * step
            for i_col in range(n_cols):
                u = x_min + i_col * step
                if cv2.pointPolygonTest(poly, (float(u), float(v)), False) < 0:
                    reachable[i_row, i_col] = 0
                    continue
                n_inside += 1

                B = self._pixel_to_base(u, v, T_cam_obj)
                if B is None:
                    reachable[i_row, i_col] = -1
                    continue
                r = math.sqrt(B[0] ** 2 + B[1] ** 2)
                z = B[2]

                nearest = min(profile, key=lambda p: abs(p[0] - z))
                _, r_min, r_max = nearest
                if (r_min is not None and r_max is not None
                        and r_min <= r <= r_max):
                    reachable[i_row, i_col] = 1
                    n_reach += 1
                else:
                    reachable[i_row, i_col] = -1

        print(f'  ✅ 框内采样完成  框内 {n_inside} 点  可达 {n_reach}  '
              f'耗时 {time.time()-_t0:.3f}s')

        # 提取边界（可达格且邻格不全是可达）
        boundary_cells = []
        for i_row in range(n_rows):
            for i_col in range(n_cols):
                if reachable[i_row, i_col] != 1:
                    continue
                is_boundary = False
                for di, dj in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
                    ni, nj = i_row + di, i_col + dj
                    if 0 <= ni < n_rows and 0 <= nj < n_cols:
                        if reachable[ni, nj] != 1:
                            is_boundary = True
                            break
                    else:
                        is_boundary = True
                        break
                if is_boundary:
                    u = x_min + i_col * step
                    v = y_min + i_row * step
                    boundary_cells.append((u, v))

        print(f'  ✅ 提取边界像素 {len(boundary_cells)} 个')

        if len(boundary_cells) >= 3:
            pts_arr = np.array(boundary_cells, dtype=np.int32)
            hull = cv2.convexHull(pts_arr)
            boundary_cells = [(int(p[0][0]), int(p[0][1])) for p in hull]

        mask_bgr = np.zeros((h, w, 3), dtype=np.uint8)
        if len(boundary_cells) >= 2:
            pts_arr = np.array(boundary_cells,
                               dtype=np.int32).reshape((-1, 1, 2))
            cv2.polylines(mask_bgr, [pts_arr], isClosed=True,
                          color=(0, 255, 255), thickness=3)

        return mask_bgr, boundary_cells

    # --------------------------------------------------------------- eval
    def eval_point(self, B_world, q_current=None,
                   full_target_deg=-210.0, main_ok_deg=-90.0,
                   tol_mm=3.0):
        """评估某个 base 世界坐标点主躺平可达性。

        返回
        ----
        (j5_min_reachable_deg, main_ok_bool)
        """
        if q_current is None:
            q_current = self.bridge.get_q_enc_5()

        x_B, y_B, z_B = B_world
        r_B = math.sqrt(x_B ** 2 + y_B ** 2)

        print(f'  🔍 [B 点评估] r={r_B*1000:.1f}mm  z={z_B*1000:.1f}mm')
        print(f'  🔍 [B 点评估] 方位角 j1_target = '
              f'{math.degrees(math.atan2(y_B, x_B)):+.1f}°')

        j1_deg_here = math.degrees(q_current[0]) if q_current is not None else 0.0
        seed_j2_here = math.degrees(q_current[1]) if q_current is not None else 30.0
        seed_j3_here = math.degrees(q_current[2]) if q_current is not None else 0.0

        def _check(j5_deg):
            j2_t, j3_t, err_t = self.bridge.planar_ik_j5_fixed(
                r_B, z_B, j5_deg,
                j1_deg=j1_deg_here, use_offline=True,
                seed_j2=seed_j2_here, seed_j3=seed_j3_here,
                seed_range=8.0)
            if j2_t is None:
                return (None, None, err_t, False)
            ok = (err_t < tol_mm
                  and 0.0 <= j2_t <= 90.0
                  and -89.0 <= j3_t <= 89.0)
            return (j2_t, j3_t, err_t, ok)

        _, _, _, ok_target = _check(full_target_deg)
        if ok_target:
            j5_min_reachable = full_target_deg
        else:
            j5_lo = -30.0
            j5_hi = full_target_deg
            for _ in range(9):
                j5_mid = (j5_lo + j5_hi) / 2.0
                _, _, _, ok_mid = _check(j5_mid)
                if ok_mid:
                    j5_lo = j5_mid
                else:
                    j5_hi = j5_mid
            j5_min_reachable = j5_lo

        main_ok = (j5_min_reachable <= main_ok_deg)
        return j5_min_reachable, main_ok

    # ---------------------------------------------------------------- bbox
    def bbox(self, main_j5_deg=-90.0, tol_mm=5.0):
        """预计算主躺平可达区域的 (r, z) 包围盒（4 次二分，约 15 秒）。

        返回 (r_min, r_max, z_min, z_max)
        """
        _t0 = time.time()
        print(f'  🔍 预计算可达包围盒 ...')

        def is_reachable(r, z):
            j2_t, j3_t, err = self.bridge.planar_ik_j5_fixed(
                r, z, main_j5_deg)
            return (j2_t is not None and err < tol_mm
                    and 0 <= j2_t <= 90
                    and -89 <= j3_t <= 89)

        r_mid = 1.2
        z_mid = -0.5

        # r_min
        r_lo, r_hi = 0.3, r_mid
        for _ in range(4):
            r_test = (r_lo + r_hi) / 2.0
            if is_reachable(r_test, z_mid):
                r_hi = r_test
            else:
                r_lo = r_test
        r_min = r_hi
        print(f'    r_min = {r_min:.2f}m  耗时 {time.time()-_t0:.1f}s')

        # r_max
        r_lo, r_hi = r_mid, 2.2
        for _ in range(4):
            r_test = (r_lo + r_hi) / 2.0
            if is_reachable(r_test, z_mid):
                r_lo = r_test
            else:
                r_hi = r_test
        r_max = r_lo
        print(f'    r_max = {r_max:.2f}m  耗时 {time.time()-_t0:.1f}s')

        # z_min
        z_lo, z_hi = -1.0, z_mid
        for _ in range(4):
            z_test = (z_lo + z_hi) / 2.0
            if is_reachable(r_mid, z_test):
                z_lo = z_test
            else:
                z_hi = z_test
        z_min = z_lo
        print(f'    z_min = {z_min:.2f}m  耗时 {time.time()-_t0:.1f}s')

        # z_max
        z_lo, z_hi = z_mid, 0.1
        for _ in range(4):
            z_test = (z_lo + z_hi) / 2.0
            if is_reachable(r_mid, z_test):
                z_hi = z_test
            else:
                z_lo = z_test
        z_max = z_hi
        print(f'    z_max = {z_max:.2f}m  耗时 {time.time()-_t0:.1f}s')

        print(f'  ✅ 包围盒  r∈[{r_min:.2f}, {r_max:.2f}]m  '
              f'z∈[{z_min:.2f}, {z_max:.2f}]m  '
              f'总耗时 {time.time()-_t0:.1f}s')
        return (r_min, r_max, z_min, z_max)

    # -------------------------------------------------------- 私有辅助
    def _pixel_to_base(self, u, v, T_cam_obj):
        """本地反投影（避免 import vision/pnp 造成循环）。"""
        K = self.cfg.K
        K_inv = np.linalg.inv(K)
        p_norm = K_inv @ np.array([u, v, 1.0])
        d_cam = p_norm / np.linalg.norm(p_norm)

        R_co = T_cam_obj[:3, :3]
        t_co = T_cam_obj[:3, 3]
        n_cam = R_co[:, 2]

        denom = float(n_cam @ d_cam)
        if abs(denom) < 1e-6:
            return None
        t = float(n_cam @ t_co) / denom
        if t <= 0:
            return None

        p_cam = t * d_cam
        p_base = self.T_base_cam @ np.append(p_cam, 1.0)
        return p_base[:3]
