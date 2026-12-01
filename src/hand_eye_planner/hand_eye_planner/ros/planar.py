"""平面 FK / IK。方法体与原 ROSBridge 完全一致。"""
import math


class PlanarMixin:
    def planar_fk(self, j2_deg, j3_deg, j5_deg, j1_deg=0.0, use_offline=False):
        if use_offline and self.offline.has_model():
            j2_phys_deg = self.offline.j2_phys(j1_deg, j2_deg, j3_deg)
        else:
            j2_phys_deg = j2_deg
        j2 = math.radians(j2_phys_deg)
        j3 = math.radians(j3_deg)
        j5 = math.radians(j5_deg)
        a_u = math.pi / 2 - j2
        a_f = math.radians(11.06) - j2 - j3
        a_t = math.radians(-89.30) - j2 - j3 - j5
        x = (0.35 + 0.85 * math.cos(a_u)
             + 0.8233 * math.cos(a_f) + 0.9557 * math.cos(a_t))
        z = (0.85 * math.sin(a_u)
             + 0.8233 * math.sin(a_f) + 0.9557 * math.sin(a_t))
        return x, z

    def planar_ik_j5_fixed(self, x_t, z_t, j5_target_deg,
                            j2_min=0.0, j2_max=90.0,
                            j3_min=-89.0, j3_max=89.0,
                            j1_deg=0.0, use_offline=False,
                            seed_j2=None, seed_j3=None,
                            seed_range=5.0):
        """两阶段搜索：粗搜 + 精搜
           seed_j2, seed_j3: 如果提供，先在该 seed ±seed_range 内搜
        """
        # ★ 命中统计
        if not hasattr(self, '_ik_stats'):
            self._ik_stats = {'fast': 0, 'full': 0}

        best_j2 = None
        best_j3 = None
        best_err2 = 1e9

        # ===== 快速路径：seed 附近搜索 =====
        if seed_j2 is not None and seed_j3 is not None:
            j2_lo = max(j2_min, seed_j2 - seed_range)
            j2_hi = min(j2_max, seed_j2 + seed_range)
            j3_lo = max(j3_min, seed_j3 - seed_range)
            j3_hi = min(j3_max, seed_j3 + seed_range)

            # 粗搜：步长 1°（±5° = 121 次，速度快）
            j2 = j2_lo
            while j2 <= j2_hi + 1e-9:
                j3 = j3_lo
                while j3 <= j3_hi + 1e-9:
                    x, z = self.planar_fk(j2, j3, j5_target_deg,
                                          j1_deg=j1_deg, use_offline=use_offline)
                    err2 = (x - x_t)**2 + (z - z_t)**2
                    if err2 < best_err2:
                        best_err2 = err2
                        best_j2 = j2
                        best_j3 = j3
                    j3 += 1.0
                j2 += 1.0

            # ★ 不管粗搜误差多大，都精搜 ±1° 内 0.05°
            if best_j2 is not None:
                j2_lo2 = max(j2_min, best_j2 - 1.0)
                j2_hi2 = min(j2_max, best_j2 + 1.0)
                j3_lo2 = max(j3_min, best_j3 - 1.0)
                j3_hi2 = min(j3_max, best_j3 + 1.0)
                j2 = j2_lo2
                while j2 <= j2_hi2 + 1e-9:
                    j3 = j3_lo2
                    while j3 <= j3_hi2 + 1e-9:
                        x, z = self.planar_fk(j2, j3, j5_target_deg,
                                              j1_deg=j1_deg, use_offline=use_offline)
                        err2 = (x - x_t)**2 + (z - z_t)**2
                        if err2 < best_err2:
                            best_err2 = err2
                            best_j2 = j2
                            best_j3 = j3
                        j3 += 0.05
                    j2 += 0.05

                # ★ 精搜后误差 < 1mm 才命中（走全范围前先看精搜结果）
                if best_err2 < 1e-6:
                    self._ik_stats['fast'] += 1
                    return (best_j2, best_j3, math.sqrt(best_err2)*1000)

        # ===== 全范围保底搜索 =====
        best_j2 = None
        best_j3 = None
        best_err2 = 1e9

        # 阶段 1：粗搜 1°
        j2 = j2_min
        while j2 <= j2_max + 1e-9:
            j3 = j3_min
            while j3 <= j3_max + 1e-9:
                x, z = self.planar_fk(j2, j3, j5_target_deg,
                                       j1_deg=j1_deg, use_offline=use_offline)
                err2 = (x - x_t)**2 + (z - z_t)**2
                if err2 < best_err2:
                    best_err2 = err2
                    best_j2 = j2
                    best_j3 = j3
                j3 += 1.0
            j2 += 1.0

        if best_j2 is None:
            self._ik_stats['full'] += 1
            return (None, None, 1e9)

        # 阶段 2：精搜 ±1° 内 0.05°
        j2_lo = max(j2_min, best_j2 - 1.0)
        j2_hi = min(j2_max, best_j2 + 1.0)
        j3_lo = max(j3_min, best_j3 - 1.0)
        j3_hi = min(j3_max, best_j3 + 1.0)
        j2 = j2_lo
        while j2 <= j2_hi + 1e-9:
            j3 = j3_lo
            while j3 <= j3_hi + 1e-9:
                x, z = self.planar_fk(j2, j3, j5_target_deg,
                                       j1_deg=j1_deg, use_offline=use_offline)
                err2 = (x - x_t)**2 + (z - z_t)**2
                if err2 < best_err2:
                    best_err2 = err2
                    best_j2 = j2
                    best_j3 = j3
                j3 += 0.05
            j2 += 0.05

        self._ik_stats['full'] += 1
        return (best_j2, best_j3, math.sqrt(best_err2)*1000)
