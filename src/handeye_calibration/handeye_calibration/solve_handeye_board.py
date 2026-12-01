#!/usr/bin/env python3
"""手眼标定解算 v5：7×11 + 数据内 K 优先 + 自动单位 + 翻转剔除"""
import numpy as np
import cv2
import json
import os
import math

DATA_FILE = os.path.expanduser('~/ros2_ws/handeye_board_data.json')
OUT_FILE = os.path.expanduser('~/ros2_ws/T_base_cam.json')

# 内参（你 yaml 里的值，数据里没有 K 时兜底用）
K_FALLBACK = np.array([
    [562.3985731644527, 0.0, 591.2118063263397],
    [0.0, 555.0376440036687, 355.7834647541344],
    [0.0, 0.0, 1.0]
], dtype=np.float64)
DIST_FALLBACK = np.array([
    -0.13405566539721095, 0.08136250370840717, -0.0169449555532137,
    -0.027273998478156564, -0.059146740719603456
], dtype=np.float64)

# 棋盘格：与手眼采集实际用的一致
BOARD_COLS = 7
BOARD_ROWS = 11
SQUARE_MM = 30.0


def make_objp():
    objp = np.zeros((BOARD_COLS * BOARD_ROWS, 3), np.float32)
    objp[:, :2] = np.mgrid[0:BOARD_COLS, 0:BOARD_ROWS].T.reshape(-1, 2) * SQUARE_MM
    return objp


def average_rotations(Rs):
    M = np.sum(Rs, axis=0)
    U, _, Vt = np.linalg.svd(M)
    D = np.diag([1.0, 1.0, float(np.linalg.det(U @ Vt))])
    return U @ D @ Vt


def umeyama_rigid(X, Y):
    mu_x = X.mean(0); mu_y = Y.mean(0)
    Xc = X - mu_x; Yc = Y - mu_y
    C = Yc.T @ Xc / X.shape[0]
    U, S, Vt = np.linalg.svd(C)
    d = 1.0 if np.linalg.det(U @ Vt) > 0 else -1.0
    R = U @ np.diag([1.0, 1.0, d]) @ Vt
    return R, mu_y - R @ mu_x


def rot_angle_deg(R1, R2):
    cosv = (np.trace(R1.T @ R2) - 1) / 2
    return math.degrees(math.acos(np.clip(cosv, -1, 1)))


def reproj_rmse(rvec, tvec, corners, K, dist, objp):
    proj, _ = cv2.projectPoints(objp, rvec, tvec, K, dist)
    err = np.linalg.norm(proj.reshape(-1, 2) - corners.reshape(-1, 2), axis=1)
    return float(np.sqrt((err ** 2).mean()))


def backproject_to_board(pix, K, R_cb, t_cb):
    """t_cb 单位 m，返回 P_board 单位 m"""
    K_inv = np.linalg.inv(K)
    r_cam = K_inv @ np.array([pix[0], pix[1], 1.0])
    a = (R_cb.T @ r_cam)[2]
    b = (R_cb.T @ t_cb)[2]
    if abs(a) < 1e-9:
        return None
    s = b / a
    return R_cb.T @ (s * r_cam - t_cb)


def main():
    if not os.path.exists(DATA_FILE):
        print(f"❌ 找不到 {DATA_FILE}"); return
    data = json.load(open(DATA_FILE))
    N = len(data)
    if N < 6:
        print(f"❌ 数据太少（{N} 点），至少 6 点"); return
    objp = make_objp()

    # ===== 1. K =====
    if 'K' in data[0] and 'dist' in data[0]:
        K = np.array(data[0]['K'], dtype=np.float64)
        dist = np.array(data[0]['dist'], dtype=np.float64)
        print(f"✅ 数据内 K：fx={K[0,0]:.2f} fy={K[1,1]:.2f} "
              f"cx={K[0,2]:.2f} cy={K[1,2]:.2f}")
    else:
        K, dist = K_FALLBACK, DIST_FALLBACK
        print(f"⚠️ 数据里没 K，用兜底内参 fx={K[0,0]:.2f}")
    print(f"棋盘格 {BOARD_COLS}×{BOARD_ROWS} 内角点，方格 {SQUARE_MM}mm")

    # ===== 2. 单位检测 =====
    ts_mm = np.array([d['board_tvec'] for d in data], dtype=np.float64)
    t_med_mm = np.median(np.linalg.norm(ts_mm, axis=1))
    if t_med_mm > 100:
        ts = ts_mm / 1000.0
        print(f"✅ board_tvec 单位 mm（|t| 中位数 {t_med_mm:.1f}）→ 转 m")
    else:
        ts = ts_mm
        print(f"✅ board_tvec 单位 m（|t| 中位数 {t_med_mm:.3f}）")

    Rs = [np.array(d['board_R']) for d in data]

    # ===== 3. 逐帧合理性 + 重投影 =====
    print(f"\n逐帧检查（共 {N} 帧）：")
    keep = []
    for i, d in enumerate(data):
        t = ts[i]
        tlen = np.linalg.norm(t)
        tz = t[2]
        corners = np.array(d['board_corners'], dtype=np.float32).reshape(-1, 1, 2)
        rvec = np.array(d['board_rvec']).reshape(3, 1)
        tvec_mm = np.array(d['board_tvec']).reshape(3, 1)

        # corners 数量检查
        n_corners_expected = BOARD_COLS * BOARD_ROWS
        if len(corners) != n_corners_expected:
            print(f"  #{i+1:>2} ❌ corners 数={len(corners)} ≠ {n_corners_expected}，"
                  f"棋盘格参数不匹配，跳过")
            continue

        rmse = reproj_rmse(rvec, tvec_mm, corners, K, dist, objp)

        ok = True
        reasons = []
        if tz <= 0.2: ok = False; reasons.append(f't_z={tz:.2f}m')
        if tlen < 0.2 or tlen > 3.0: ok = False; reasons.append(f'|t|={tlen:.2f}m')
        if rmse > 3.0: ok = False; reasons.append(f'重投影={rmse:.1f}px')

        flag = '✅' if ok else '❌'
        rsn = ' ' + ' '.join(reasons) if reasons else ''
        print(f"  #{i+1:>2} |t|={tlen:>5.3f}m 重投影={rmse:>6.2f}px {flag}{rsn}")
        if ok:
            keep.append(i)

    if len(keep) < 5:
        print(f"\n❌ 合理帧太少（{len(keep)}/{N}），建议重采")
        return

    # ===== 4. 主群检测 =====
    Rs_k = [Rs[i] for i in keep]
    ts_k = ts[keep]
    t_med = np.median(ts_k, axis=0)
    d_t = np.linalg.norm(ts_k - t_med, axis=1)
    ref_local = int(np.argmin(d_t))
    R_ref = Rs_k[ref_local]

    print(f"\n主群检测（参考 #{keep[ref_local]+1}）：")
    keep2 = []
    for k, orig_i in enumerate(keep):
        ang = rot_angle_deg(R_ref, Rs_k[k])
        ok = ang < 10
        print(f"  #{orig_i+1:>2} R 偏差={ang:>6.2f}° "
              f"{'✅' if ok else '❌ 翻转解'}")
        if ok:
            keep2.append(orig_i)

    if len(keep2) < 5:
        print(f"\n❌ 剔除翻转后只剩 {len(keep2)} 帧")
        return
    print(f"✅ 保留 {len(keep2)}/{N}：{[i+1 for i in keep2]}")

    # ===== 5. 主群平均 =====
    Rs_g = [Rs[i] for i in keep2]
    ts_g = ts[keep2]
    R_cb = average_rotations(Rs_g)
    t_cb = np.mean(ts_g, axis=0)

    R_errs = [rot_angle_deg(R_cb, R) for R in Rs_g]
    t_errs = np.linalg.norm(ts_g - t_cb, axis=1) * 1000
    print(f"\n主群一致性：R std={np.std(R_errs):.3f}° max={np.max(R_errs):.3f}°")
    print(f"           t std={np.std(t_errs):.2f}mm max={np.max(t_errs):.2f}mm")
    print(f"t_cb(m) = ({t_cb[0]:.4f}, {t_cb[1]:.4f}, {t_cb[2]:.4f})")

    # ===== 6. Kabsch =====
    P_board, P_base, valid = [], [], []
    for orig_i in keep2:
        d = data[orig_i]
        pb = backproject_to_board(np.array(d['tip_pixel']), K, R_cb, t_cb)
        if pb is None:
            continue
        P_board.append(pb)
        P_base.append(np.array(d['tip_base']))
        valid.append(orig_i)
    P_board = np.array(P_board)
    P_base = np.array(P_base)
    print(f"\n有效点 {len(P_board)}")

    R_bb, t_bb = umeyama_rigid(P_board, P_base)
    err_bb = np.linalg.norm((R_bb @ P_board.T).T + t_bb - P_base, axis=1) * 1000
    print(f"T_base_board 拟合：RMSE={np.sqrt((err_bb**2).mean()):.3f}mm "
          f"max={err_bb.max():.3f}mm")
    print(f"t_base_board(m) = ({t_bb[0]:.4f}, {t_bb[1]:.4f}, {t_bb[2]:.4f})")

    # ===== 7. T_base_cam =====
    R_bc = R_cb.T
    t_bc = -R_cb.T @ t_cb
    R_base_cam = R_bb @ R_bc
    t_base_cam = R_bb @ t_bc + t_bb

    T = np.eye(4)
    T[:3, :3] = R_base_cam
    T[:3, 3] = t_base_cam
    print(f"\n{'='*60}\n  T_base_cam (4×4)\n{'='*60}")
    print(T)

    # ===== 8. 重投影验证 =====
    errs_px = []
    for k, orig_i in enumerate(valid):
        X_cam = R_base_cam.T @ (P_base[k] - t_base_cam)
        proj, _ = cv2.projectPoints(X_cam.reshape(1, 3),
                                     np.zeros(3), np.zeros(3), K, dist)
        u, v = proj.reshape(-1, 2)[0]
        orig = np.array(data[orig_i]['tip_pixel'])
        errs_px.append(np.hypot(u - orig[0], v - orig[1]))
    errs_px = np.array(errs_px)
    print(f"\n重投影：RMSE={np.sqrt((errs_px**2).mean()):.3f}px "
          f"max={errs_px.max():.3f}px")

    rvec, _ = cv2.Rodrigues(R_base_cam)
    json.dump({
        'T_base_cam': T.tolist(),
        'R': R_base_cam.tolist(),
        't': t_base_cam.tolist(),
        'rvec': rvec.flatten().tolist(),
        'reproj_rmse_px': float(np.sqrt((errs_px**2).mean())),
        'board_fit_rmse_mm': float(np.sqrt((err_bb**2).mean())),
        'n_points': int(len(P_base)),
        'kept_frames': [i+1 for i in valid],
    }, open(OUT_FILE, 'w'), indent=2)
    print(f"\n已保存：{OUT_FILE}")
    print(f"使用帧：{[i+1 for i in valid]}")

    # ===== 9. 与手工矩阵对比 =====
    print(f"\n{'='*60}\n  结果汇总\n{'='*60}")
    print(f"  T_base_cam 平移 (m):")
    print(f"    x = {t_base_cam[0]:+.4f}")
    print(f"    y = {t_base_cam[1]:+.4f}")
    print(f"    z = {t_base_cam[2]:+.4f}")
    print(f"  T_base_cam 旋转 (deg):")
    print(f"    rx = {np.degrees(rvec.flatten()[0]):+.2f}")
    print(f"    ry = {np.degrees(rvec.flatten()[1]):+.2f}")
    print(f"    rz = {np.degrees(rvec.flatten()[2]):+.2f}")
    print(f"\n  质量指标：")
    print(f"    棋盘格拟合 RMSE = {np.sqrt((err_bb**2).mean()):.3f}mm "
          f"({'✅' if np.sqrt((err_bb**2).mean()) < 2 else '⚠️'})")
    print(f"    重投影 RMSE     = {np.sqrt((errs_px**2).mean()):.3f}px "
          f"({'✅' if np.sqrt((errs_px**2).mean()) < 1.5 else '⚠️'})")
    print(f"    使用点数        = {len(valid)}/{N}")


if __name__ == '__main__':
    main()
