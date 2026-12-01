#!/usr/bin/env python3
"""离线表拟合 v3（全局三角函数 + RBF 残差修正 + 高j2线性修正 + 5折CV对比）
   - v2 的 11 参数三角函数作为"全局基"
   - RBF（Gaussian 核 + 岭回归）拟合局部残差
   - 高 j2（>70°）线性修正，补偿外推区残差趋势
   - 5 折交叉验证对比：纯三角 vs 三角+RBF vs 三角+RBF+高j2修正
   - 模型输出 v3，pick 程序需同步更新 offline_j2_phys
"""
import os
import sys
import math
import json
import time
import numpy as np

DATA_FILE = os.path.expanduser('~/ros2_ws/offline_table_data_v2.json')
MODEL_FILE = os.path.expanduser('~/ros2_ws/j2_phys_model_v3.json')

# ===== RBF 参数（可在命令行调整）=====
RBF_EPSILON_DEFAULT = 12.0    # 核半径（度），网格间距约 10~20°
RBF_RIDGE_DEFAULT = 0.05      # 岭回归系数（0.01~0.2），越大越稳
RBF_MIN_SAMPLES = 30          # 少于这个数不用 RBF
CV_K = 5                      # 5 折交叉验证

# ===== 高 j2 线性修正参数 =====
HIGH_J2_THRESHOLD = 70.0      # 超过这个 j2（度）启用线性修正
HIGH_J2_MIN_SAMPLES = 3       # 至少这么多条高 j2 样本才回归 slope


# ============================================================
# 特征
# ============================================================
def feat_main(j1, j2, j3):
    j1r = math.radians(j1)
    j2r = math.radians(j2)
    j3r = math.radians(j3)
    s1, c1 = math.sin(j1r), math.cos(j1r)
    s2, c2 = math.sin(j2r), math.cos(j2r)
    s3, c3 = math.sin(j3r), math.cos(j3r)
    return [
        1.0,
        s1, c1,
        s2, c2,
        s3, c3,
        s1*s2, s1*c2, c1*s2, c1*c2,
    ]


def feat_load(j2):
    return [math.sin(math.radians(j2))]


# ============================================================
# 全局三角函数拟合
# ============================================================
def fit_global(records, use_load=False):
    rows = []
    y = []
    for r in records:
        rows.append(feat_main(r['j1_enc'], r['j2_enc'], r['j3_enc']))
        y.append(r['delta_j2'])

    A = np.array(rows)
    y = np.array(y)

    if use_load:
        fl = []
        for r in records:
            is_loaded = r.get('load', 1.0) != 1.0
            if is_loaded:
                fl.append(feat_load(r['j2_enc']))
            else:
                fl.append([0.0])
        A = np.hstack([A, np.array(fl)])

    coef, *_ = np.linalg.lstsq(A, y, rcond=None)
    resid = y - A @ coef

    n_main = 11
    coef_main = coef[:n_main].tolist()
    coef_load = coef[n_main:].tolist() if use_load else []

    return coef_main, coef_load, resid


# ============================================================
# RBF 残差拟合
# ============================================================
def _rbf_matrix(centers_a, centers_b, epsilon):
    """N_a × N_b 的高斯核矩阵"""
    d2 = np.sum((centers_a[:, None, :] - centers_b[None, :, :])**2,
                axis=2)
    return np.exp(-d2 / (2.0 * epsilon * epsilon))


def fit_rbf_residual(records, coef_main, coef_load, use_load,
                     epsilon=RBF_EPSILON_DEFAULT,
                     ridge=RBF_RIDGE_DEFAULT):
    """在三角函数模型基础上拟合残差 RBF"""
    if len(records) < RBF_MIN_SAMPLES:
        return None

    centers = np.array([[r['j1_enc'], r['j2_enc'], r['j3_enc']]
                        for r in records])
    residuals = []
    for r in records:
        f = feat_main(r['j1_enc'], r['j2_enc'], r['j3_enc'])
        pred = float(np.dot(f, coef_main))
        if use_load and coef_load:
            if r.get('load', 1.0) != 1.0:
                pred += float(np.dot(feat_load(r['j2_enc']), coef_load))
        residuals.append(r['delta_j2'] - pred)
    residuals = np.array(residuals)

    K = _rbf_matrix(centers, centers, epsilon)
    N = len(centers)
    # 岭回归：K + λI 求解 beta
    A = K + ridge * np.eye(N)
    try:
        beta = np.linalg.solve(A, residuals)
    except np.linalg.LinAlgError:
        beta = np.linalg.lstsq(A, residuals, rcond=None)[0]

    return {
        'centers': centers.tolist(),
        'beta': beta.tolist(),
        'epsilon': float(epsilon),
        'ridge': float(ridge),
        'n_centers': N,
        'residual_std': float(np.std(residuals)),
        'residual_max': float(np.max(np.abs(residuals))),
    }


# ============================================================
# 高 j2 线性修正（j2 > threshold）
# ============================================================
def fit_high_j2_correction(records, coef_main, coef_load, use_load,
                            rbf, threshold=HIGH_J2_THRESHOLD):
    """对 j2 > threshold 的样本，拟合残差 = slope * (j2 - threshold)
    强制过原点，保证 threshold 处不跳变
    返回 dict 或 None（样本不足）
    """
    x_list = []
    y_list = []
    for r in records:
        if r['j2_enc'] <= threshold:
            continue
        pred = predict_full(
            r['j1_enc'], r['j2_enc'], r['j3_enc'],
            coef_main, coef_load, use_load, rbf,
            r.get('load', 1.0), high_j2_corr=None)
        res = r['delta_j2'] - pred
        x_list.append(r['j2_enc'] - threshold)
        y_list.append(res)

    n = len(x_list)
    if n < HIGH_J2_MIN_SAMPLES:
        return None

    x = np.array(x_list)
    y = np.array(y_list)
    # 过原点最小二乘：slope = Σ(xy) / Σ(x²)
    slope = float(np.sum(x * y) / np.sum(x * x))
    resid_after = y - slope * x

    return {
        'threshold': float(threshold),
        'slope': slope,
        'n_samples': int(n),
        'resid_before_std': float(np.std(y)),
        'resid_after_std': float(np.std(resid_after)),
    }


def predict_full(j1, j2, j3, coef_main, coef_load, use_load, rbf, load=1.0,
                 high_j2_corr=None):
    """完整预测：全局三角 + 负载项 + RBF 残差 + 高j2线性修正"""
    f = feat_main(j1, j2, j3)
    delta = float(np.dot(f, coef_main))
    if use_load and coef_load and load != 1.0:
        delta += float(np.dot(feat_load(j2), coef_load))
    if rbf is not None:
        centers = np.array(rbf['centers'])
        beta = np.array(rbf['beta'])
        eps = rbf['epsilon']
        p = np.array([j1, j2, j3])
        d2 = np.sum((centers - p)**2, axis=1)
        kern = np.exp(-d2 / (2.0 * eps * eps))
        delta += float(np.dot(kern, beta))
    # ★ 高 j2 线性修正
    if high_j2_corr is not None and j2 > high_j2_corr['threshold']:
        excess = j2 - high_j2_corr['threshold']
        delta += high_j2_corr['slope'] * excess
    return delta


# ============================================================
# 5 折交叉验证
# ============================================================
def kfold_validate(records, use_load, use_rbf, k=CV_K,
                   epsilon=RBF_EPSILON_DEFAULT,
                   ridge=RBF_RIDGE_DEFAULT,
                   use_high_j2_corr=False):
    N = len(records)
    if N < k * 3:
        return None
    rng = np.random.RandomState(42)
    idx = rng.permutation(N)
    folds = np.array_split(idx, k)
    errs = []
    for fold in folds:
        train_idx = [i for i in range(N) if i not in fold]
        train = [records[i] for i in train_idx]
        test = [records[i] for i in fold]

        coef_main, coef_load, _ = fit_global(train, use_load)
        rbf = None
        if use_rbf:
            rbf = fit_rbf_residual(train, coef_main, coef_load,
                                    use_load, epsilon, ridge)
        # ★ 每折训练集上重新拟合高 j2 修正（如果启用）
        hj = None
        if use_high_j2_corr:
            hj = fit_high_j2_correction(
                train, coef_main, coef_load, use_load, rbf,
                threshold=HIGH_J2_THRESHOLD)

        for r in test:
            pred = predict_full(r['j1_enc'], r['j2_enc'], r['j3_enc'],
                                coef_main, coef_load, use_load, rbf,
                                r.get('load', 1.0),
                                high_j2_corr=hj)
            errs.append(abs(pred - r['delta_j2']))
    errs = np.array(errs)
    return {
        'cv_mean': float(errs.mean()),
        'cv_max': float(errs.max()),
        'cv_p95': float(np.percentile(errs, 95)),
    }


# ============================================================
# 主流程
# ============================================================
def main():
    print(f'\n{"="*70}')
    print(f'  离线表拟合 v3（全局三角函数 + RBF 残差 + 高j2修正）')
    print(f'{"="*70}')

    if not os.path.exists(DATA_FILE):
        print(f'❌ 找不到 {DATA_FILE}')
        sys.exit(1)

    d = json.load(open(DATA_FILE))
    records = d.get('records', [])
    if len(records) < 10:
        print(f'❌ 数据太少（{len(records)} 条，至少 10）')
        sys.exit(1)

    print(f'\n加载 {len(records)} 条记录')

    # phase 分布
    phase_count = {}
    for r in records:
        p = r.get('phase', '?')
        phase_count[p] = phase_count.get(p, 0) + 1
    print(f'\n阶段分布：')
    for p in sorted(phase_count.keys()):
        print(f'  Phase {p}: {phase_count[p]} 条')

    if phase_count.get('E', 0) < 10:
        print(f'\n⚠️ Phase E 数据偏少（{phase_count.get("E", 0)}），'
              f'交叉区域可能仍不准')

    j1s = [r['j1_enc'] for r in records]
    j2s = [r['j2_enc'] for r in records]
    j3s = [r['j3_enc'] for r in records]
    ds = [r['delta_j2'] for r in records]
    print(f'\n数据范围：')
    print(f'  j1_enc: [{min(j1s):+.1f}, {max(j1s):+.1f}]°')
    print(f'  j2_enc: [{min(j2s):+.1f}, {max(j2s):+.1f}]°')
    print(f'  j3_enc: [{min(j3s):+.1f}, {max(j3s):+.1f}]°')
    print(f'  Δj2:    [{min(ds):+.3f}, {max(ds):+.3f}]°')

    use_load = phase_count.get('C', 0) >= 3

    # ===== 全局三角函数拟合 =====
    print(f'\n{"="*70}')
    print(f'  1) 全局三角函数拟合')
    print(f'{"="*70}')
    coef_main, coef_load, resid = fit_global(records, use_load)
    print(f'  样本 {len(records)}  特征 {len(coef_main)}'
          f'{" + 负载" if use_load else ""}')
    print(f'  RMSE {np.sqrt(np.mean(resid**2)):.4f}°  '
          f'std {np.std(resid):.4f}°  '
          f'max {np.max(np.abs(resid)):.4f}°')

    # ===== RBF 残差拟合 =====
    print(f'\n{"="*70}')
    print(f'  2) RBF 残差拟合（eps={RBF_EPSILON_DEFAULT}, '
          f'ridge={RBF_RIDGE_DEFAULT}）')
    print(f'{"="*70}')
    rbf = fit_rbf_residual(records, coef_main, coef_load, use_load,
                            RBF_EPSILON_DEFAULT, RBF_RIDGE_DEFAULT)
    if rbf is not None:
        print(f'  中心数 {rbf["n_centers"]}  '
              f'残差 std {rbf["residual_std"]:.4f}°  '
              f'max {rbf["residual_max"]:.4f}°')
    else:
        print(f'  样本不足 {RBF_MIN_SAMPLES}，跳过 RBF')

    # ===== 5 折交叉验证对比 =====
    print(f'\n{"="*70}')
    print(f'  3) 5 折交叉验证对比（真实泛化误差）')
    print(f'{"="*70}')
    cv_pure = kfold_validate(records, use_load, use_rbf=False)
    print(f'\n  纯三角（11 参数）：')
    if cv_pure:
        print(f'    CV mean {cv_pure["cv_mean"]:.4f}°  '
              f'p95 {cv_pure["cv_p95"]:.4f}°  '
              f'max {cv_pure["cv_max"]:.4f}°')
    else:
        print(f'    数据不足')

    cv_hybrid = None
    if rbf is not None:
        cv_hybrid = kfold_validate(records, use_load, use_rbf=True)
        print(f'\n  三角+RBF：')
        if cv_hybrid:
            print(f'    CV mean {cv_hybrid["cv_mean"]:.4f}°  '
                  f'p95 {cv_hybrid["cv_p95"]:.4f}°  '
                  f'max {cv_hybrid["cv_max"]:.4f}°')

    # 选最优模型
    use_rbf_in_model = False
    if cv_hybrid and cv_pure:
        if cv_hybrid['cv_mean'] < cv_pure['cv_mean'] * 0.9:
            use_rbf_in_model = True
            improvement = (cv_pure['cv_mean'] - cv_hybrid['cv_mean']) \
                          / cv_pure['cv_mean'] * 100
            print(f'\n  ✅ 三角+RBF 优于纯三角 '
                  f'{improvement:.1f}%，采用混合模型')
        else:
            print(f'\n  ⚠️ RBF 提升不明显，仍用混合模型（内插区域更准）')
            use_rbf_in_model = True
    elif rbf is not None:
        use_rbf_in_model = True
        print(f'\n  ✅ 数据不足做 CV，默认采用混合模型')

    # ===== 高 j2 线性修正拟合 =====
    print(f'\n{"="*70}')
    print(f'  4) 高 j2 线性修正（j2 > {HIGH_J2_THRESHOLD}°）')
    print(f'{"="*70}')
    high_j2_corr = fit_high_j2_correction(
        records, coef_main, coef_load, use_load,
        rbf if use_rbf_in_model else None,
        threshold=HIGH_J2_THRESHOLD)

    use_high_j2_corr_in_model = False
    cv_high_j2 = None

    if high_j2_corr is not None:
        print(f'  样本 n = {high_j2_corr["n_samples"]}')
        print(f'  slope = {high_j2_corr["slope"]:+.6f}  (°/°)')
        print(f'  修正前残差 std = {high_j2_corr["resid_before_std"]:.4f}°')
        print(f'  修正后残差 std = {high_j2_corr["resid_after_std"]:.4f}°')

        if high_j2_corr['resid_after_std'] < high_j2_corr['resid_before_std']:
            use_high_j2_corr_in_model = True
            print(f'  ✅ 修正有效，启用')

            # 额外做一次 CV 对比（三角+RBF vs 三角+RBF+高j2修正）
            if use_rbf_in_model:
                cv_high_j2 = kfold_validate(
                    records, use_load, use_rbf=True,
                    use_high_j2_corr=True)
                print(f'\n  三角+RBF+高j2修正（CV）：')
                if cv_high_j2:
                    print(f'    CV mean {cv_high_j2["cv_mean"]:.4f}°  '
                          f'p95 {cv_high_j2["cv_p95"]:.4f}°  '
                          f'max {cv_high_j2["cv_max"]:.4f}°')
        else:
            print(f'  ⚠️ 修正无效（残差未下降），不启用')
    else:
        print(f'  j2 > {HIGH_J2_THRESHOLD}° 样本不足 '
              f'{HIGH_J2_MIN_SAMPLES} 条，跳过')

    # ===== 分阶段残差 =====
    print(f'\n{"="*70}')
    print(f'  5) 分阶段训练残差（仅参考，RBF 会强行拟合训练点）')
    print(f'{"="*70}')
    for phase in sorted(phase_count.keys()):
        phase_recs = [r for r in records if r.get('phase') == phase]
        errs = []
        for r in phase_recs:
            pred = predict_full(
                r['j1_enc'], r['j2_enc'], r['j3_enc'],
                coef_main, coef_load, use_load,
                rbf if use_rbf_in_model else None,
                r.get('load', 1.0),
                high_j2_corr=high_j2_corr if use_high_j2_corr_in_model
                              else None)
            errs.append(abs(pred - r['delta_j2']))
        errs = np.array(errs)
        print(f'  Phase {phase} ({len(phase_recs)} 条): '
              f'mean={errs.mean():.4f}°  max={errs.max():.4f}°')

    # ===== 保存模型 v3 =====
    print(f'\n{"="*70}')
    print(f'  6) 保存模型')
    print(f'{"="*70}')

    feat_names = [
        'c0 (常数)',
        'c1 sin(j1)', 'c2 cos(j1)',
        'c3 sin(j2)', 'c4 cos(j2)',
        'c5 sin(j3)', 'c6 cos(j3)',
        'c7  sin(j1)sin(j2)',
        'c8  sin(j1)cos(j2)',
        'c9  cos(j1)sin(j2)',
        'c10 cos(j1)cos(j2)',
    ]

    model = {
        'version': 'v3',
        'model_type': ('j2_j3_separated + load + rbf_residual'
                       '+ high_j2_linear'
                       if use_high_j2_corr_in_model
                       else ('j2_j3_separated + load + rbf_residual'
                             if use_rbf_in_model
                             else 'j2_j3_separated + load')),
        'n_samples': len(records),
        'feature_names': feat_names,
        'coef_main': coef_main,
        'use_load': use_load,
        'coef_load': coef_load if use_load else [],
        'feature_load': ['sin(j2_enc)'] if use_load else [],
        'rbf': rbf if use_rbf_in_model else None,
        'use_rbf': bool(use_rbf_in_model),
        'high_j2_correction': (high_j2_corr
                               if use_high_j2_corr_in_model else None),
        'cv': {
            'pure_tri': cv_pure,
            'tri_plus_rbf': cv_hybrid,
            'tri_rbf_highj2': cv_high_j2,
        },
        'coverage': {
            'j1_range': [min(j1s), max(j1s)],
            'j2_range': [min(j2s), max(j2s)],
            'j3_range': [min(j3s), max(j3s)],
            'phase_counts': phase_count,
        },
        'data_file': DATA_FILE,
        'fit_timestamp': time.time(),
        'fit_timestamp_str': time.strftime('%Y-%m-%d %H:%M:%S'),
    }
    json.dump(model, open(MODEL_FILE, 'w'),
              indent=2, ensure_ascii=False)
    print(f'✅ 模型保存到：{MODEL_FILE}')

    # 质量判断
    print(f'\n{"="*70}')
    print(f'  质量判断')
    print(f'{"="*70}')
    if use_high_j2_corr_in_model and cv_high_j2:
        best_cv = cv_high_j2
    elif use_rbf_in_model and cv_hybrid:
        best_cv = cv_hybrid
    else:
        best_cv = cv_pure
    if best_cv:
        m = best_cv['cv_mean']
        if m < 0.05:
            print(f'  ✅ CV mean {m:.4f}° < 0.05° 优秀')
        elif m < 0.10:
            print(f'  ✅ CV mean {m:.4f}° < 0.10° 可用')
        elif m < 0.20:
            print(f'  ⚠️ CV mean {m:.4f}° 中等，末端约 {m*8:.1f}mm 误差')
        else:
            print(f'  ❌ CV mean {m:.4f}° > 0.20° 需补采样')

    if use_high_j2_corr_in_model:
        print(f'\n  🎯 高j2修正已启用：'
              f'threshold={HIGH_J2_THRESHOLD:.0f}°  '
              f'slope={high_j2_corr["slope"]:+.6f}  (°/°)')

    print(f'\n{"="*70}')
    print(f'  下一步')
    print(f'{"="*70}')
    print(f'  1. pick 程序 offline_j2_phys 需读取 high_j2_correction')
    print(f'  2. 重启 pick 程序，加载新模型')
    print(f'  3. 跑纯离线表验证')
    print(f'\n{"="*70}')


if __name__ == '__main__':
    main()
