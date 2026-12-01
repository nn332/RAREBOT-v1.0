#!/usr/bin/env python3
"""读取 imu_arm_calib.json，用物理角做二次拟合，更新 JSON

samples 格式: [[j2_phys, imu_pitch, j2_enc], ...]
拟合: j2_phys = c2 * imu_pitch^2 + c1 * imu_pitch + c0
"""
import json
import os
import numpy as np


CALIB_FILE = os.path.expanduser('~/ros2_ws/imu_arm_calib.json')


def main():
    if not os.path.exists(CALIB_FILE):
        print(f"❌ 文件不存在: {CALIB_FILE}")
        return

    with open(CALIB_FILE) as f:
        data = json.load(f)

    samples = data.get('samples', [])
    if len(samples) < 4:
        print(f"❌ 采样点太少 ({len(samples)})，二次拟合至少需要 4 个")
        return

    # 解析 samples，支持 3 列（物理角+IMU+编码器）或 2 列（兼容旧格式）
    arr = np.array(samples, dtype=float)
    if arr.shape[1] == 3:
        j2_phys = arr[:, 0]
        imu     = arr[:, 1]
        j2_enc  = arr[:, 2]
        has_enc = True
    elif arr.shape[1] == 2:
        # 旧格式：第一列是编码器，无法区分物理角
        j2_phys = arr[:, 0]
        imu     = arr[:, 1]
        j2_enc  = None
        has_enc = False
        print("⚠️ 检测到旧格式（2 列），第一列可能是编码器而非物理角。")
        print("   建议重新采集，用 imu_arm_calib.py 输入物理角。\n")
    else:
        print(f"❌ samples 列数异常: {arr.shape[1]}")
        return

    # ===== 二次拟合 =====
    c2, c1, c0 = np.polyfit(imu, j2_phys, 2)
    pred = c2 * imu * imu + c1 * imu + c0
    residuals = j2_phys - pred
    rmse = float(np.sqrt((residuals ** 2).mean()))
    max_err = float(np.abs(residuals).max())

    # 线性拟合做对比
    a_lin, b_lin = np.polyfit(imu, j2_phys, 1)
    pred_lin = a_lin * imu + b_lin
    res_lin = j2_phys - pred_lin
    rmse_lin = float(np.sqrt((res_lin ** 2).mean()))
    max_lin = float(np.abs(res_lin).max())

    # ===== 输出表 =====
    print("=" * 80)
    print("二次拟合结果（目标是物理角）")
    print("=" * 80)
    print(f"  j2_phys = {c2:.10f} * imu² + {c1:.10f} * imu + {c0:.10f}")
    print()
    if has_enc:
        print(f"  {'imu_pitch':>12}  {'j2_phys':>10}  {'j2_enc':>10}  "
              f"{'quad_fit':>10}  {'q_err':>8}  {'形变':>8}")
        print(f"  {'-'*12}  {'-'*10}  {'-'*10}  {'-'*10}  {'-'*8}  {'-'*8}")
        for i in range(len(samples)):
            deform = j2_phys[i] - j2_enc[i]
            print(f"  {imu[i]:>+12.3f}  {j2_phys[i]:>+10.3f}  {j2_enc[i]:>+10.3f}  "
                  f"{pred[i]:>+10.3f}  {residuals[i]:>+8.3f}  {deform:>+8.3f}")
    else:
        print(f"  {'imu_pitch':>12}  {'j2_phys':>10}  {'quad_fit':>10}  {'q_err':>8}")
        for i in range(len(samples)):
            print(f"  {imu[i]:>+12.3f}  {j2_phys[i]:>+10.3f}  "
                  f"{pred[i]:>+10.3f}  {residuals[i]:>+8.3f}")

    print()
    print(f"  二次模型: RMSE = {rmse:.4f}°   max = {max_err:.4f}°")
    print(f"  线性模型: RMSE = {rmse_lin:.4f}°   max = {max_lin:.4f}°")
    if rmse_lin > 1e-9:
        improve = (1 - rmse / rmse_lin) * 100
        print(f"  二次比线性提升: {improve:.1f}%")

    # ===== 判读提示 =====
    print()
    if rmse < 0.5:
        print("  ✅ 拟合质量好（RMSE < 0.5°），可以写回 JSON")
    elif rmse < 1.0:
        print("  ⚠️ 拟合质量一般（0.5° < RMSE < 1°），可用，但建议检查测量")
    else:
        print(f"  ❌ 拟合质量差（RMSE = {rmse:.2f}°），可能原因：")
        print("     - 物理角测量误差大（水平仪精度、读数位置不稳定）")
        print("     - 某些点没有真正稳定就采集了")
        print("     - IMU 和物理角之间不是二次关系")
        print("     建议重新采集，每个点测 3 次物理角取平均")

    if has_enc:
        deform_range = j2_phys - j2_enc
        print(f"\n  形变量范围: {deform_range.min():+.3f}° ~ {deform_range.max():+.3f}°")
        print(f"  （这是重力形变的直接证据，量级越大，IMU 补偿越重要）")

    # ===== 写回 JSON =====
    data['model'] = 'quadratic'
    data['c2'] = float(c2)
    data['c1'] = float(c1)
    data['c0'] = float(c0)
    data['rmse'] = rmse
    data['max_err'] = max_err
    data['a'] = float(a_lin)
    data['b'] = float(b_lin)

    with open(CALIB_FILE, 'w') as f:
        json.dump(data, f, indent=2)

    print(f"\n  ✅ 已更新 {CALIB_FILE}")
    print("  JSON 关键字段:")
    print(f'    "c2": {c2:.10f}')
    print(f'    "c1": {c1:.10f}')
    print(f'    "c0": {c0:.10f}')


if __name__ == '__main__':
    main()
