#!/usr/bin/env python3
"""独立诊断脚本：只读 handeye_data.json，不需要 ROS / 相机。

用法：
    python3 diag_handeye.py                         # 原诊断
    python3 diag_handeye.py /path/to.json           # 指定文件
    python3 diag_handeye.py --pnp                   # 交互式输入像素点，恢复正确解
    python3 diag_handeye.py --pnp --group 0 431 149 1002 291 1110 162 612 88
                                                    # 直接传像素点（第 0 组）

--pnp 模式原理：
    旧 json 里只有 3D p_cam，没有 2D 像素点，无法直接重构镜像解。
    手动提供当时点选的 4 个像素点后，用 solvePnPGeneric + IPPE 重新解 PnP，
    列出所有镜像解，对每个解与 json 里的 p_base 做 Kabsch，
    选 |R33| 最大（光轴最接近竖直）的解作为正确解，输出修正后的 T_cam2base。
"""
import os
import sys
import json
import numpy as np

try:
    import cv2
    HAVE_CV2 = True
except ImportError:
    HAVE_CV2 = False

# ===== 常量 =====
EXPECT_LONG = 900.0
EXPECT_SHORT = 450.0
TOL = 20.0
OBJ_W = 900.0
OBJ_L = 450.0

K = np.array([
    [702.7993676, 0.0, 647.62686788],
    [0.0, 699.24789231, 360.11893612],
    [0.0, 0.0, 1.0]
], dtype=np.float32)
DIST = np.array([0.11438355, -0.24280797, -0.00241821,
                 0.00073715, 0.10202041], dtype=np.float32)

OBJ_TOP = np.array([
    [-OBJ_W / 2, -OBJ_L / 2, 0],
    [ OBJ_W / 2, -OBJ_L / 2, 0],
    [ OBJ_W / 2,  OBJ_L / 2, 0],
    [-OBJ_W / 2,  OBJ_L / 2, 0],
], dtype=np.float32)

DEFAULT_PATHS = [
    os.path.expanduser('~/ros2_ws/handeye_data.json'),
    os.path.expanduser('~/ros2_ws/src/cuboid_annotator/cuboid_annotator/handeye_data.json'),
    os.path.expanduser('~/handeye_data.json'),
    'handeye_data.json',
]


def find_data_file():
    for p in DEFAULT_PATHS:
        if os.path.exists(p):
            return p
    return None


# ==================== 通用工具 ====================
def planarity(P, label, ref=None):
    P = np.asarray(P, dtype=np.float64)
    c = P.mean(0)
    _, s, vh = np.linalg.svd(P - c)
    normal = vh[2]
    if normal[2] < 0:
        normal = -normal
    dists = np.abs((P - c) @ normal)
    extra = ""
    if ref is not None:
        ref = np.asarray(ref, dtype=np.float64)
        ref = ref / np.linalg.norm(ref)
        ang = np.degrees(np.arccos(np.clip(abs(normal @ ref), -1, 1)))
        extra = f"  法向={np.round(normal, 3).tolist()}  与{list(ref)}夹角={ang:.1f}°"
    print(f"  [共面 {label}] 最大偏差 {dists.max():7.2f}mm"
          f"  奇异值={[round(float(x), 1) for x in s]}{extra}")
    return float(dists.max()), normal


def edge_lengths(P, label):
    P = np.asarray(P, dtype=np.float64)
    out = {}
    for a, b, name, exp in [(0, 1, "1-2", EXPECT_LONG), (1, 2, "2-3", EXPECT_SHORT),
                            (2, 3, "3-4", EXPECT_LONG), (3, 0, "4-1", EXPECT_SHORT)]:
        d = float(np.linalg.norm(P[a] - P[b]))
        out[name] = d
        flag = "" if abs(d - exp) <= TOL else "  <-- 超差"
        print(f"  [边长 {label}] {name}: {d:7.1f}mm  期望{exp:.0f}  偏差{d - exp:+7.1f}{flag}")
    return out


def kabsch(P_cam, P_base):
    P_cam = np.asarray(P_cam, dtype=np.float64)
    P_base = np.asarray(P_base, dtype=np.float64)
    c_cam = P_cam.mean(0)
    c_base = P_base.mean(0)
    H = (P_cam - c_cam).T @ (P_base - c_base)
    U, S, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    t = c_base - R @ c_cam
    pred = (R @ P_cam.T).T + t
    err = np.linalg.norm(pred - P_base, axis=1)
    rmse = float(np.sqrt((err ** 2).mean()))
    return R, t, rmse, err


def report_matrix(R, t):
    ang = np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))
    ortho = np.linalg.norm(R @ R.T - np.eye(3))
    det = np.linalg.det(R)
    print(f"  [R] 旋转角 = {ang:6.2f}°  正交误差 = {ortho:.2e}  det = {det:.4f}")
    cam_z = R[:, 2]
    down = np.array([0, 0, -1.0])
    pitch = np.degrees(np.arccos(np.clip(cam_z @ down, -1, 1)))
    print(f"  [R] 相机 z 轴在 base = {np.round(cam_z, 3).tolist()}")
    print(f"  [R] 相机 z 轴与 base 竖直向下夹角 = {pitch:.1f}°  (0°=正俯视, >30°=斜视)")
    print(f"  R_cam2base = np.array({R.tolist()})")
    print(f"  t_cam2base = np.array({t.tolist()})")


def report_group(idx, P_cam, P_base):
    print(f"\n---------- 第 {idx} 组 ----------")
    if P_cam.shape != (4, 3) or P_base.shape != (4, 3):
        print(f"  形状异常 cam={P_cam.shape} base={P_base.shape}")
        return
    zc = P_cam[:, 2].max() - P_cam[:, 2].min()
    zb = P_base[:, 2].max() - P_base[:, 2].min()
    print(f"  p_cam  Z范围 {P_cam[:, 2].min():7.1f}~{P_cam[:, 2].max():7.1f}"
          f"  跨度 {zc:.1f}mm")
    print(f"  p_base Z范围 {P_base[:, 2].min():7.1f}~{P_base[:, 2].max():7.1f}"
          f"  跨度 {zb:.1f}mm")
    planarity(P_cam, "p_cam", ref=[0, 0, 1])
    planarity(P_base, "p_base", ref=[0, 0, 1])
    edge_lengths(P_cam, "p_cam")
    edge_lengths(P_base, "p_base")
    R, t, rmse, err = kabsch(P_cam, P_base)
    ang = np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))
    print(f"  [Kabsch] RMSE={rmse:.2f}mm  max={err.max():.2f}mm"
          f"  旋转角={ang:.1f}°  R33={R[2, 2]:+.3f}")
    print(f"  [Kabsch] 每点误差(mm): {[round(float(e), 1) for e in err]}")

    if zb > 15:
        print(f"  ⚠️ p_base Z 跨度 {zb:.1f}mm。若物理只差几毫米，问题在 FK 侧。")
    if 0.05 < abs(R[2, 2]) < 0.95:
        print(f"  ⚠️ R33={R[2, 2]:+.3f} 不明显接近 0 或 ±1，相机姿态或 PnP 可疑。")


def diagnose(path):
    print(f"数据文件: {path}")
    with open(path) as f:
        data = json.load(f)
    all_cam = data.get('p_cam', [])
    all_base = data.get('p_base', [])
    n = len(all_cam)
    print(f"组数: {n}")
    if n == 0:
        return
    if len(all_base) != n:
        print(f"⚠️ p_cam 组数 {n} 与 p_base 组数 {len(all_base)} 不一致")
        return

    for i in range(n):
        report_group(i + 1, np.asarray(all_cam[i], dtype=np.float64),
                     np.asarray(all_base[i], dtype=np.float64))

    if n >= 1:
        print("\n---------- 全部数据合并 Kabsch ----------")
        Pc = np.vstack([np.asarray(x, dtype=np.float64) for x in all_cam])
        Pb = np.vstack([np.asarray(x, dtype=np.float64) for x in all_base])
        R, t, rmse, err = kabsch(Pc, Pb)
        print(f"  合并点数 {len(Pc)}  RMSE={rmse:.2f}mm  max={err.max():.2f}mm")
        report_matrix(R, t)


# ==================== --pnp 恢复模式 ====================
def recover_with_pnp(path, group_idx, pixels):
    if not HAVE_CV2:
        print("--pnp 模式需要 cv2：pip install opencv-python")
        return None
    with open(path) as f:
        data = json.load(f)
    all_cam = data.get('p_cam', [])
    all_base = data.get('p_base', [])
    n = len(all_base)
    if group_idx < 0 or group_idx >= n:
        print(f"组索引 {group_idx} 越界（共 {n} 组）")
        return None

    P_base = np.asarray(all_base[group_idx], dtype=np.float64)
    P_cam_stored = (np.asarray(all_cam[group_idx], dtype=np.float64)
                    if group_idx < len(all_cam) else None)
    img_pts = np.array(pixels, dtype=np.float32).reshape(-1, 2)
    if img_pts.shape != (4, 2):
        print(f"像素点需要 8 个数字，实际 {img_pts.size}")
        return None

    print(f"\n===== 用 IPPE 重新解算第 {group_idx} 组 =====")
    print(f"像素点: {img_pts.tolist()}")
    if P_cam_stored is not None:
        zs = P_cam_stored[:, 2].max() - P_cam_stored[:, 2].min()
        print(f"json 里原 p_cam 的 Z 跨度: {zs:.0f}mm")
    zb = P_base[:, 2].max() - P_base[:, 2].min()
    if zb > 15:
        print(f"注：p_base 自身 Z 跨度 {zb:.1f}mm。若物理只差几毫米，FK 或接触有问题。")

    ret = cv2.solvePnPGeneric(OBJ_TOP, img_pts, K, DIST, flags=cv2.SOLVEPNP_IPPE)
    if not ret[0]:
        print("IPPE 失败，退回 SQPNP")
        ok, rvec, tvec = cv2.solvePnP(OBJ_TOP, img_pts, K, DIST, flags=cv2.SOLVEPNP_SQPNP)
        if not ok:
            print("PnP 完全失败")
            return None
        ret = (True, [rvec], [tvec])

    n_sol = len(ret[1])
    results = []
    print(f"\nIPPE 给出 {n_sol} 个解：")
    for i in range(n_sol):
        rvec_i, tvec_i = ret[1][i], ret[2][i]
        rvec_i, tvec_i = cv2.solvePnPRefineLM(OBJ_TOP, img_pts, K, DIST, rvec_i, tvec_i)
        R_i, _ = cv2.Rodrigues(rvec_i)
        p_cam_i = (R_i @ OBJ_TOP.T).T + tvec_i.ravel()
        reproj_i, _ = cv2.projectPoints(OBJ_TOP, rvec_i, tvec_i, K, DIST)
        errs_i = np.linalg.norm(img_pts - reproj_i.reshape(-1, 2), axis=1)
        R_k, t_k, rmse_k, err_k = kabsch(p_cam_i, P_base)
        tilt = np.degrees(np.arccos(np.clip(abs(R_k[2, 2]), -1, 1)))

        print(f"\n  ---- 解 {i} ----")
        print(f"    重投影: avg={errs_i.mean():.2f}px  max={errs_i.max():.2f}px")
        print(f"    p_cam Z跨度={p_cam_i[:, 2].max() - p_cam_i[:, 2].min():.0f}mm  "
              f"|R33|(p_cam自身)={abs(R_i[2, 2]):.3f}")
        print(f"    与 p_base Kabsch: RMSE={rmse_k:.2f}mm  R33={R_k[2, 2]:+.3f}  "
              f"光轴与竖直夹角={tilt:.1f}°")
        print(f"    每点误差(mm): {[round(float(e), 1) for e in err_k]}")
        if P_cam_stored is not None:
            d_cam = np.linalg.norm(p_cam_i - P_cam_stored, axis=1).mean()
            print(f"    与原 json p_cam 的平均距离: {d_cam:.1f}mm")

        results.append({
            'idx': i, 'p_cam': p_cam_i, 'R': R_k, 't': t_k,
            'rmse': rmse_k, 'abs_r33': abs(R_k[2, 2]), 'tilt': tilt,
        })

    best = max(results, key=lambda x: x['abs_r33'])
    print(f"\n===== 推荐解 {best['idx']}"
          f"（|R33|={best['abs_r33']:.3f} 最大，光轴与竖直夹角={best['tilt']:.1f}°）=====")
    print(f"  与 p_base 的 Kabsch: RMSE={best['rmse']:.2f}mm")
    report_matrix(best['R'], best['t'])

    if best['rmse'] > 5.0:
        print(f"\n  ⚠️ 即便选用正确解，RMSE={best['rmse']:.1f}mm 仍偏大。")
        print(f"     可能原因：p_base 本身有操作误差（检查 4-1 边长偏差），")
        print(f"     或物体实际不水平。建议：用正确解重新采 3 组再解。")
    print("\n  >> 若确认推荐解正确，把上面的 R_cam2base / t_cam2base 复制到")
    print("     build_handeye_matrix 里替换旧值。")
    return best


def parse_pixel_args(args):
    nums = []
    for a in args:
        if a.startswith('--'):
            continue
        try:
            nums.append(float(a))
        except ValueError:
            pass
    return nums if len(nums) == 8 else None


def main():
    args = sys.argv[1:]
    if '--help' in args or '-h' in args:
        print(__doc__)
        return

    # 找 json 路径
    path = None
    for a in args:
        if a.endswith('.json') and os.path.exists(a):
            path = a
            break
    if path is None:
        path = find_data_file()
    if path is None or not os.path.exists(path):
        print("找不到 handeye_data.json。先确认位置：")
        print("  find ~ -name handeye_data.json 2>/dev/null")
        print("然后：")
        print("  python3 diag_handeye.py /完整路径/handeye_data.json")
        return

    if '--pnp' not in args:
        diagnose(path)
        return

    # --pnp 模式
    if not HAVE_CV2:
        print("--pnp 模式需要 cv2：pip install opencv-python")
        return

    group = 0
    if '--group' in args:
        gi = args.index('--group')
        if gi + 1 < len(args):
            try:
                group = int(args[gi + 1])
            except ValueError:
                print("--group 需要整数")
                return

    pixels = parse_pixel_args(args)
    if pixels is not None:
        recover_with_pnp(path, group, pixels)
        return

    # 交互式：逐组输入
    with open(path) as f:
        data = json.load(f)
    n = len(data.get('p_base', []))
    print(f"数据共 {n} 组。对每组输入 4 个像素点 (x1 y1 x2 y2 x3 y3 x4 y4)，")
    print("顺序与 json 里 p_base 一致（通常 1→2→3→4 绕一圈）。直接回车跳过该组。")
    collected = []
    for g in range(n):
        s = input(f"\n第 {g} 组的像素点: ").strip()
        if not s:
            continue
        try:
            px = [float(x) for x in s.replace(',', ' ').split()]
        except ValueError:
            print("  解析失败，跳过")
            continue
        if len(px) != 8:
            print(f"  需要 8 个数字，实际 {len(px)}，跳过")
            continue
        r = recover_with_pnp(path, g, px)
        if r:
            collected.append((g, r))

    if len(collected) > 1:
        print("\n===== 多组汇总（每组用推荐解，一起 Kabsch）=====")
        Pc = np.vstack([r['p_cam'] for _, r in collected])
        with open(path) as f:
            all_base = json.load(f)['p_base']
        Pb = np.vstack([np.asarray(all_base[g], dtype=np.float64) for g, _ in collected])
        R, t, rmse, err = kabsch(Pc, Pb)
        print(f"合并 {len(Pc)} 点  RMSE={rmse:.2f}mm  max={err.max():.2f}mm")
        report_matrix(R, t)


if __name__ == '__main__':
    main()
