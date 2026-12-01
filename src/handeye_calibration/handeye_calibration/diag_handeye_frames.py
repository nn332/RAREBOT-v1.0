#!/usr/bin/env python3
"""逐帧诊断 board_R/board_tvec，找出 solvePnP 解崩的帧"""
import numpy as np
import json, os, math

DATA_FILE = os.path.expanduser('~/ros2_ws/handeye_board_data.json')

data = json.load(open(DATA_FILE))
N = len(data)
print(f"共 {N} 帧\n")

ts = np.array([d['board_tvec'] for d in data])
Rs = np.array([d['board_R'] for d in data])

print(f"{'#':>3} {'|t| mm':>10} {'t_z mm':>10} {'t_x':>9} {'t_y':>9}  flag")
print("-" * 70)
for i in range(N):
    t = ts[i]
    tlen = np.linalg.norm(t) * 1000
    tz = t[2] * 1000
    flag = ''
    # 棋盘格应在相机前方，Z>0；距离 0.3~3m
    if tz <= 0:
        flag += ' ❌Z<=0'
    if tlen < 300 or tlen > 3000:
        flag += ' ❌距离异常'
    print(f"{i+1:>3} {tlen:>10.1f} {tz:>10.1f} {t[0]*1000:>+9.1f} "
          f"{t[1]*1000:>+9.1f}{flag}")

# 用中位数找主群
t_med = np.median(ts, axis=0)
d_t = np.linalg.norm(ts - t_med, axis=1) * 1000
print(f"\n相对 t 中位数的偏差（mm）：")
print(f"  中位数 {np.median(d_t):.1f}  std {d_t.std():.1f}  max {d_t.max():.1f}")

# 找一个参考 R（用 t 最接近中位数的那帧）
ref_i = int(np.argmin(d_t))
R_ref = Rs[ref_i]
print(f"\n参考帧 = #{ref_i+1}（t 最接近中位数）")
print(f"{'#':>3} {'R 偏差°':>10}  flag")
print("-" * 30)
R_errs = []
for i in range(N):
    R = Rs[i]
    cosv = (np.trace(R_ref.T @ R) - 1) / 2
    ang = math.degrees(math.acos(np.clip(cosv, -1, 1)))
    R_errs.append(ang)
    flag = ' ❌' if ang > 5 else ''
    print(f"{i+1:>3} {ang:>10.2f}{flag}")

R_errs = np.array(R_errs)
bad_t = np.where(d_t > 50)[0]          # t 偏离中位数 >50mm
bad_r = np.where(R_errs > 5)[0]        # R 偏差 >5°
bad = sorted(set(bad_t.tolist()) | set(bad_r.tolist()))
print(f"\n⚠️ 可疑坏帧（t 偏离>50mm 或 R 偏差>5°）：")
for i in bad:
    print(f"  #{i+1}  |t|={np.linalg.norm(ts[i])*1000:.0f}mm  "
          f"t_z={ts[i][2]*1000:.0f}mm  R偏差={R_errs[i]:.1f}°")
if not bad:
    print("  无（说明数据没问题，是解算逻辑问题）")
