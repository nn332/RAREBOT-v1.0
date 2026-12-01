
#!/usr/bin/env python3
"""手眼标定求解（实时 IMU 版）
- 加载采集数据（handeye_rt_imu_data.json）
- 用旧矩阵做锚检测角点顺序翻转并修正
- 多方法 × 多方向求解
- 用 T_link6_board 一致性挑最优
"""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'xcb')

import math
import json
import time
import numpy as np
import cv2


K = np.array([
    [736.071693, 0.0,        621.892771],
    [0.0,        739.307270, 369.468977],
    [0.0,        0.0,        1.0       ],
], dtype=np.float64)
DIST = np.array([0.13402329, -0.26260393, -0.00192636,
                 -0.00291790, 0.11255204], dtype=np.float64)

DATA_FILE = os.path.expanduser('~/ros2_ws/handeye_rt_imu_data.json')
OUT_FILE = os.path.expanduser('~/ros2_ws/T_base_cam_rt.json')

# 旧矩阵（作为 flip 检测锚点 + 物理预期参考）
T_OLD = np.array([
    [ 0.055164, -0.503480,  0.862244,  0.14089091],
    [-0.997495,  0.010504,  0.069951,  0.20200000],
    [-0.044275, -0.863943, -0.501639, -0.17000000],
    [ 0.0,       0.0,       0.0,       1.0       ],
])

EXPECT_POS_MM = np.array([140.0, 202.0, -170.0])
EXPECT_PITCH_DEG = 32.3


def inv_T(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def from_Rt(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t).reshape(3)
    return T


def rot_angle(R1, R2):
    tr = np.trace(R1.T @ R2)
    return math.degrees(math.acos(np.clip((tr - 1) / 2, -1, 1)))


def camera_pitch(R):
    z = R[:, 2]
    return math.degrees(math.atan2(-z[2], math.sqrt(z[0]**2 + z[1]**2)))


def solve_pnp(objp, corners):
    try:
        ok, rvec, tvec = cv2.solvePnP(
            objp, corners, K, DIST, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            return None
        rvec, tvec = cv2.solvePnPRefineLM(
            objp, corners, K, DIST, rvec, tvec)
    except Exception:
        return None
    R, _ = cv2.Rodrigues(rvec)
    t = tvec.flatten() / 1000.0
    return R, t


def link6_board_spread(frames, T_X):
    """用 T_X = T_base_cam 反推 T_link6_board，返回一致性统计"""
    if not frames:
        return None
    T_l6b_list = []
    for f in frames:
        T_bl6 = from_Rt(f['R_bl6'], f['p_bl6'])
        T_l6b = inv_T(T_bl6) @ T_X @ f['T_cb']
        T_l6b_list.append(T_l6b)
    t0 = T_l6b_list[0][:3, 3]
    R0 = T_l6b_list[0][:3, :3]
    dp = [float(np.linalg.norm(T[:3, 3] - t0) * 1000) for T in T_l6b_list]
    dr = [rot_angle(R0, T[:3, :3]) for T in T_l6b_list]
    return max(dp), max(dr), float(np.mean(dp)), float(np.mean(dr))


def main():
    print(f"\n{'=' * 72}")
    print(f"  手眼标定求解（实时 IMU 版）")
    print(f"{'=' * 72}")

    if not os.path.exists(DATA_FILE):
        print(f"❌ 找不到 {DATA_FILE}")
        return
    data = json.load(open(DATA_FILE))
    print(f"  加载 {len(data)} 帧")

    # ============================================
    # 1. 解析每帧
    # ============================================
    objp = np.zeros((77, 3), np.float32)
    objp[:, :2] = np.mgrid[0:7, 0:11].T.reshape(-1, 2) * 30.0

    frames = []
    for i, d in enumerate(data):
        corners = np.array(d['corners_px'], np.float32).reshape(-1, 1, 2)
        bp = tuple(int(v) for v in d['board_pattern'])
        if bp != (7, 11):
            continue
        res = solve_pnp(objp, corners)
        if res is None:
            print(f"  #{i+1} PnP 失败")
            continue
        R_cb, t_cb = res

        R_rt = np.array(d['R_base_link6_rt'])
        p_rt = np.array(d['p_base_link6_rt_m']).reshape(3)

        frames.append({
            'idx': i + 1,
            'T_bl6': from_Rt(R_rt, p_rt),
            'T_cb': from_Rt(R_cb, t_cb),
            'R_bl6': R_rt,
            'p_bl6': p_rt,
            'R_cb': R_cb,
            't_cb': t_cb,
            'raw_corners': corners,
            'joints': d['joints_enc_deg'],
        })

    print(f"  PnP 成功 {len(frames)} 帧")
    if len(frames) < 8:
        print(f"❌ 有效帧 {len(frames)} < 8")
        return

    # ============================================
    # 2. 角点顺序翻转检测（用旧矩阵做锚）
    # ============================================
    print(f"\n{'=' * 72}\n  1. 角点顺序翻转检测\n{'=' * 72}")

    # 先用 raw 顺序建立参考
    T_l6b_raw = []
    for f in frames:
        T_l6b = inv_T(f['T_bl6']) @ T_OLD @ f['T_cb']
        T_l6b_raw.append(T_l6b)
    t_med = np.median([T[:3, 3] for T in T_l6b_raw], axis=0)

    n_flip = 0
    for f in frames:
        corners = f['raw_corners']
        # raw 顺序
        res_raw = solve_pnp(objp, corners)
        # flip 顺序
        res_flip = solve_pnp(objp, corners[::-1])
        if res_raw is None or res_flip is None:
            continue

        T_cb_raw = from_Rt(res_raw[0], res_raw[1])
        T_cb_flip = from_Rt(res_flip[0], res_flip[1])

        T_l6b_raw_c = inv_T(f['T_bl6']) @ T_OLD @ T_cb_raw
        T_l6b_flip_c = inv_T(f['T_bl6']) @ T_OLD @ T_cb_flip

        dp_raw = float(np.linalg.norm(T_l6b_raw_c[:3, 3] - t_med) * 1000)
        dp_flip = float(np.linalg.norm(T_l6b_flip_c[:3, 3] - t_med) * 1000)

        if dp_flip + 5.0 < dp_raw:
            f['T_cb'] = T_cb_flip
            f['R_cb'] = res_flip[0]
            f['t_cb'] = res_flip[1]
            n_flip += 1
            print(f"  #{f['idx']} flip (raw_dp={dp_raw:.1f}mm, "
                  f"flip_dp={dp_flip:.1f}mm)")

    print(f"  翻转修正 {n_flip} 帧")

    # ============================================
    # 3. 旧矩阵一致性检查
    # ============================================
    print(f"\n{'=' * 72}\n  2. 用旧矩阵反推 T_link6_board 一致性\n{'=' * 72}")
    dp, dr, dpm, drm = link6_board_spread(frames, T_OLD)
    print(f"  pos max={dp:7.2f}mm  mean={dpm:6.2f}mm")
    print(f"  rot max={dr:5.2f}°  mean={drm:4.2f}°")
    if dp < 5 and dr < 1:
        print(f"  ✅ 数据一致性好，旧矩阵与该数据吻合")
    elif dp < 20 and dr < 3:
        print(f"  ⚠️ 数据有系统性偏差，新旧矩阵可能不同")
    else:
        print(f"  ❌ 数据与旧矩阵不吻合，需重新检查采集")

    # ============================================
    # 4. 多方法 × 多方向求解
    # ============================================
    methods = {}
    for name in ['TSAI', 'PARK', 'HORAUD', 'ANDREFF', 'DANIILIDIS']:
        ck = f'CALIB_HAND_EYE_{name}'
        if hasattr(cv2, ck):
            methods[name] = getattr(cv2, ck)

    print(f"\n{'=' * 72}\n  3. 多方法 × 多方向求解\n{'=' * 72}")

    R_l6 = [f['R_bl6'] for f in frames]
    t_l6 = [f['p_bl6'] for f in frames]
    R_cb = [f['R_cb'] for f in frames]
    t_cb = [f['t_cb'] for f in frames]

    print(f"\n  {'方向/方法':<20} {'t_base_cam (mm)':<32} "
          f"{'一致性':<20} {'对旧矩阵':<18} {'pitch':>8}")
    print(f"  {'-' * 118}")

    results = []
    for dir_name in ['A', 'B']:
        if dir_name == 'A':
            Rg, tg = R_l6, t_l6
        else:
            Rg = [R.T for R in R_l6]
            tg = [-R.T @ t for R, t in zip(R_l6, t_l6)]

        for mname, mval in methods.items():
            try:
                R_bc, t_bc = cv2.calibrateHandEye(
                    Rg, tg, R_cb, t_cb, method=mval)
            except Exception:
                continue
            T_X = from_Rt(R_bc, t_bc.flatten())
            dp, dr, _, _ = link6_board_spread(frames, T_X)
            pos = T_X[:3, 3] * 1000
            d_old = float(np.linalg.norm(pos - T_OLD[:3, 3] * 1000))
            r_old = rot_angle(T_X[:3, :3], T_OLD[:3, :3])
            pitch = camera_pitch(T_X[:3, :3])

            results.append({
                'dir': dir_name, 'method': mname,
                'T': T_X, 'pos_mm': pos,
                'dp': dp, 'dr': dr,
                'd_old': d_old, 'r_old': r_old,
                'pitch': pitch,
            })
            print(f"  {dir_name}/{mname:<16} "
                  f"({pos[0]:+8.2f},{pos[1]:+8.2f},{pos[2]:+8.2f})  "
                  f"dp={dp:6.2f}mm dr={dr:5.2f}°  "
                  f"{d_old:6.1f}mm/{r_old:4.2f}°  {pitch:+6.2f}°")

    if not results:
        print(f"\n❌ 全部方法失败")
        return

    # 排序：一致性优先
    results.sort(key=lambda r: (r['dp'] >= 5, r['dp']))
    best = results[0]

    # ============================================
    # 5. 推荐
    # ============================================
    print(f"\n{'=' * 72}\n  4. 推荐\n{'=' * 72}")
    print(f"  最佳：{best['dir']}/{best['method']}")
    print(f"  一致性：dp={best['dp']:.2f}mm  dr={best['dr']:.2f}°")
    pos = best['pos_mm']
    print(f"  平移：({pos[0]:+.2f}, {pos[1]:+.2f}, {pos[2]:+.2f}) mm")
    print(f"  与旧矩阵：{best['d_old']:.1f}mm  {best['r_old']:.2f}°")
    print(f"  光轴 pitch：{best['pitch']:+.2f}°  "
          f"(预期 {EXPECT_PITCH_DEG:+.1f}°)")
    print(f"  平移 vs 预期："
          f"({pos[0] - EXPECT_POS_MM[0]:+.1f}, "
          f"{pos[1] - EXPECT_POS_MM[1]:+.1f}, "
          f"{pos[2] - EXPECT_POS_MM[2]:+.1f}) mm")

    # 判定
    print(f"\n  ── 判定 ──")
    if best['dp'] < 5 and best['dr'] < 1:
        print(f"  ✅ 一致性达标（dp<5mm, dr<1°）")
        print(f"     新矩阵可信")
    elif best['dp'] < 15 and best['dr'] < 2:
        print(f"  ⚠️ 一致性中等（dp={best['dp']:.1f}mm），可用但残差较大")
    else:
        print(f"  ❌ 一致性差（dp={best['dp']:.1f}mm）")
        print(f"     可能原因：数据覆盖不足 / 棋盘格松动 / 铁棒形变")

    # 数据覆盖检查
    j1s = [f['joints'][0] for f in frames]
    j2s = [f['joints'][1] for f in frames]
    print(f"\n  ── 数据覆盖检查 ──")
    print(f"  j1: [{min(j1s):+.1f}, {max(j1s):+.1f}]°  "
          f"跨度 {max(j1s) - min(j1s):.1f}°")
    print(f"  j2: [{min(j2s):+.1f}, {max(j2s):+.1f}]°  "
          f"跨度 {max(j2s) - min(j2s):.1f}°")

    if max(j1s) - min(j1s) < 60:
        print(f"  ⚠️ j1 跨度 < 60°，手眼在极端 j1 处外推不准")
    if max(j2s) - min(j2s) < 30:
        print(f"  ⚠️ j2 跨度 < 30°，工作区 j2=10~15° 可能不准")
    if min(j2s) > 20:
        print(f"  ⚠️ j2 最小 {min(j2s):.1f}° > 20°，工作区 j2=10~15° 完全未覆盖")

    # ============================================
    # 6. 保存
    # ============================================
    out = {
        'method': f"{best['dir']}/{best['method']}",
        'T_base_cam': best['T'].tolist(),
        'translation_mm': best['pos_mm'].tolist(),
        'consistency': {
            'dp_mm': best['dp'],
            'dr_deg': best['dr'],
        },
        'vs_old': {
            'trans_mm': best['d_old'],
            'rot_deg': best['r_old'],
        },
        'pitch_deg': best['pitch'],
        'n_frames': len(frames),
        'n_flipped': n_flip,
        'j1_range': [float(min(j1s)), float(max(j1s))],
        'j2_range': [float(min(j2s)), float(max(j2s))],
        'timestamp': time.time(),
        'all_results': [
            {'dir': r['dir'], 'method': r['method'],
             't_mm': r['pos_mm'].tolist(),
             'dp_mm': r['dp'], 'dr_deg': r['dr'],
             'd_old_mm': r['d_old'], 'r_old_deg': r['r_old'],
             'pitch_deg': r['pitch']}
            for r in results
        ],
    }
    json.dump(out, open(OUT_FILE, 'w'), indent=2, ensure_ascii=False)
    print(f"\n  已保存：{OUT_FILE}")

    # ============================================
    # 7. 输出矩阵代码
    # ============================================
    print(f"\n{'=' * 72}")
    print(f"  新 T_BASE_CAM")
    print(f"{'=' * 72}")
    print(f"T_BASE_CAM_RAW = np.array([")
    for row in best['T']:
        print(f"    [{row[0]: .6f}, {row[1]: .6f}, {row[2]: .6f}, "
              f"{row[3]: .8f}],")
    print(f"])")

    print(f"\n{'=' * 72}\n")


if __name__ == '__main__':
    main()

