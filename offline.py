#!/usr/bin/env python3
"""对比多种剔除组合下的 M0 结果"""
import numpy as np
import math
import json
import os

DATA_FILE = os.path.expanduser('~/ros2_ws/planar_data.json')
TOOL_LEN_M = 955.75 / 1000.0
T_INIT = np.array([-0.000791, -0.015324, -0.956223])


def solve_planar(R_list, p_list, t_init, t_len_m, max_iter=300):
    N = len(R_list)
    R_arr = np.array(R_list, dtype=np.float64)
    p_arr = np.array(p_list, dtype=np.float64)
    t = t_init / np.linalg.norm(t_init) * t_len_m
    P = np.einsum('nij,j->ni', R_arr, t) + p_arr
    c = P.mean(0)
    _, _, vh = np.linalg.svd(P - c)
    n = vh[2].copy()
    if n[2] < 0: n = -n
    d = -float(n @ c)
    lam = 1e-3; prev = None
    for _ in range(max_iter):
        P = np.einsum('nij,j->ni', R_arr, t) + p_arr
        r = P @ n + d
        cost = float(r @ r)
        if prev is not None and abs(prev - cost) < 1e-12:
            break
        prev = cost
        drdt = np.einsum('j,njk->nk', n, R_arr)
        J = np.hstack([drdt, P, np.ones((N, 1))])
        JtJ = J.T @ J; Jtr = J.T @ r
        acc = False
        for _ in range(20):
            dg = np.diag(JtJ).copy(); dg[dg < 1e-10] = 1e-10
            try:
                dx = np.linalg.solve(JtJ + lam*np.diag(dg), -Jtr)
            except np.linalg.LinAlgError:
                dx = np.linalg.lstsq(JtJ + lam*np.diag(dg), -Jtr, rcond=None)[0]
            t_try = t + dx[0:3]; n_try = n + dx[3:6]; d_try = d + dx[6]
            tn = np.linalg.norm(t_try)
            if tn > 1e-12: t_try = t_try / tn * t_len_m
            nn = np.linalg.norm(n_try)
            if nn > 1e-12: n_try = n_try / nn
            P_try = np.einsum('nij,j->ni', R_arr, t_try) + p_arr
            ct = float(np.sum((P_try @ n_try + d_try)**2))
            if ct < cost:
                t, n, d = t_try, n_try, float(d_try)
                lam = max(lam/3, 1e-10); acc = True; break
            lam *= 5
        if not acc: break
    P = np.einsum('nij,j->ni', R_arr, t) + p_arr
    return t, n, d, P @ n + d


def loo(R_list, p_list, t_init, t_len_m):
    N = len(R_list)
    errs = []
    for i in range(N):
        Rt = [R_list[j] for j in range(N) if j != i]
        pt = [p_list[j] for j in range(N) if j != i]
        ti, ni, di, _ = solve_planar(Rt, pt, t_init, t_len_m)
        P = R_list[i] @ ti + p_list[i]
        errs.append(abs(ni @ P + di) * 1000)
    return np.array(errs)


def main():
    data = json.load(open(DATA_FILE))
    N = len(data)
    print(f"加载 {N} 点\n")

    def get_Rp(x):
        if 'R_imu' in x and 'p_imu' in x:
            return np.array(x['R_imu']), np.array(x['p_imu'])
        return np.array(x['R']), np.array(x['p'])

    labels = [x['label'] for x in data]
    R_all = []; p_all = []
    for x in data:
        R, p = get_Rp(x)
        R_all.append(R); p_all.append(p)

    def idx_of(label):
        try:
            return labels.index(label)
        except ValueError:
            return None

    # 定义要对比的组合（用 label 列表）
    combos = {
        '全部 27 点': None,  # 全保留
        '删 #8 #13（用新 #26 #27）': {'remove': ['#8', '#13']},
        '删 #8 #13 #26（保留 #27）': {'remove': ['#8', '#13', '#26']},
        '删 #8 #13 #26 #27（都不留）': {'remove': ['#8', '#13', '#26', '#27']},
        '删 #26（只换 #13→#27）': {'remove': ['#26']},
        '删 #8 #13 #26 #27 及 #3 #6 #15': {
            'remove': ['#8', '#13', '#26', '#27',
                       '#3', '#6', '#15']
        },
    }

    print(f"{'组合':<40} {'点数':>4} {'t_x':>9} {'t_y':>9} {'t_z':>10} "
          f"{'RMSE':>8} {'max':>8} {'LOO':>8} {'LOOmax':>8}")
    print("-" * 108)

    for name, spec in combos.items():
        if spec is None:
            keep_idx = list(range(N))
        else:
            rm = set()
            for lb in spec['remove']:
                i = idx_of(lb)
                if i is not None:
                    rm.add(i)
            keep_idx = [i for i in range(N) if i not in rm]

        if len(keep_idx) < 8:
            continue

        Rt = [R_all[i] for i in keep_idx]
        pt = [p_all[i] for i in keep_idx]
        t, n, d, r = solve_planar(Rt, pt, T_INIT, TOOL_LEN_M)
        rmse = np.sqrt(((r*1000)**2).mean())
        mx = np.abs(r*1000).max()
        loo_e = loo(Rt, pt, T_INIT, TOOL_LEN_M)
        print(f"{name:<40} {len(keep_idx):>4} "
              f"{t[0]*1000:>+9.2f} {t[1]*1000:>+9.2f} "
              f"{t[2]*1000:>+10.2f} "
              f"{rmse:>8.3f} {mx:>8.3f} "
              f"{loo_e.mean():>8.3f} {loo_e.max():>8.3f}")

    # 详细打印每个点的残差（组合 = 删#8#13#26#27）
    print(f"\n{'='*80}")
    print("  推荐组合（删 #8 #13 #26 #27）逐点残差")
    print(f"{'='*80}")
    rm = {'#8', '#13', '#26', '#27'}
    keep_idx = [i for i, x in enumerate(data) if x['label'] not in rm]
    Rt = [R_all[i] for i in keep_idx]
    pt = [p_all[i] for i in keep_idx]
    t, n, d, r = solve_planar(Rt, pt, T_INIT, TOOL_LEN_M)
    print(f"t = ({t[0]*1000:+.4f}, {t[1]*1000:+.4f}, {t[2]*1000:+.4f}) mm")
    print(f"|t| = {np.linalg.norm(t)*1000:.4f}mm")
    print(f"RMSE = {np.sqrt(((r*1000)**2).mean()):.4f}mm")
    loo_e = loo(Rt, pt, T_INIT, TOOL_LEN_M)
    print(f"LOO = {loo_e.mean():.4f}/{loo_e.max():.4f}mm")
    print(f"\n逐点残差（排序）：")
    order = np.argsort(np.abs(r*1000))[::-1]
    for k in order:
        i = keep_idx[k]
        print(f"  {data[i]['label']:>4}  j1={data[i]['j1_enc']:+7.2f} "
              f"j2={data[i]['j2_corr']:+7.2f} j4={data[i]['j4_enc']:+7.2f}  "
              f"|r|={abs(r[k])*1000:>7.3f}mm")


if __name__ == '__main__':
    main()
