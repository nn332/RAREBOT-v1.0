#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""独立测试：平面 4 段 3 关节逆解
   - tip 位置固定
   - j5 从 -43° 走到 -90°（或更负）
   - 每步解 j2/j3
   - 不依赖 ROS，纯 Python + math
"""
import math


# ============ 连杆参数（从 URDF 提取）============
L_OFFSET = 0.35       # 基座 → j2 轴 水平偏移
L_UPPER = 0.85        # 大臂 j2→j3
L_FOREARM = math.sqrt(0.808**2 + 0.158**2)   # L 形小臂等效长度 = 0.8233
ALPHA_FOREARM_0 = math.degrees(math.atan2(0.158, 0.808))   # 11.10°
L_TOOL = math.sqrt(0.01179**2 + 0.01114**2 + 0.95561**2)   # 0.9557
ALPHA_TOOL_0 = -89.30  # 零位时工具相对水平面角度（几乎竖直向下）

print(f'=== 连杆参数 ===')
print(f'  L_offset = {L_OFFSET*1000:.1f}mm')
print(f'  L_upper  = {L_UPPER*1000:.1f}mm')
print(f'  L_forearm= {L_FOREARM*1000:.1f}mm  (α₀={ALPHA_FOREARM_0:.2f}°)')
print(f'  L_tool   = {L_TOOL*1000:.1f}mm  (α₀={ALPHA_TOOL_0:.2f}°)')
print()


# ============ 平面 FK ============
def planar_fk(j2_deg, j3_deg, j5_deg):
    """返回 tip 在平面内坐标 (x, z)，单位米
       x = 基座→B 方向（水平），z = 竖直向上
    """
    j2 = math.radians(j2_deg)
    j3 = math.radians(j3_deg)
    j5 = math.radians(j5_deg)

    # 各段角度（相对 +x 轴，逆时针为正）
    a_upper = math.pi / 2 - j2                          # 90° - j2
    a_forearm = math.radians(ALPHA_FOREARM_0) - j2 - j3 # 11.1° - j2 - j3
    a_tool = math.radians(ALPHA_TOOL_0) - j2 - j3 - j5  # -89.3° - j2 - j3 - j5

    x = (L_OFFSET
         + L_UPPER * math.cos(a_upper)
         + L_FOREARM * math.cos(a_forearm)
         + L_TOOL * math.cos(a_tool))
    z = (L_UPPER * math.sin(a_upper)
         + L_FOREARM * math.sin(a_forearm)
         + L_TOOL * math.sin(a_tool))
    return x, z


# ============ 给定 j5 和 tip 位置，2D 搜索 j2/j3 ============
def planar_ik_j5_fixed(x_t, z_t, j5_target_deg,
                        j2_min=0.0, j2_max=90.0, j2_step=0.2,
                        j3_min=-89.0, j3_max=89.0, j3_step=0.2):
    """返回 (j2_deg, j3_deg, tip_err_mm)；若无解返回 (None, None, best_err_mm)"""
    best_j2 = None
    best_j3 = None
    best_err2 = 1e9
    j2 = j2_min
    while j2 <= j2_max + 1e-9:
        j3 = j3_min
        while j3 <= j3_max + 1e-9:
            x, z = planar_fk(j2, j3, j5_target_deg)
            dx = x - x_t
            dz = z - z_t
            err2 = dx*dx + dz*dz
            if err2 < best_err2:
                best_err2 = err2
                best_j2 = j2
                best_j3 = j3
                if err2 < 1e-8:   # 0.1mm 精度提前退出
                    return (j2, j3, math.sqrt(err2)*1000)
            j3 += j3_step
        j2 += j2_step
    if best_j2 is None:
        return (None, None, 1e9)
    return (best_j2, best_j3, math.sqrt(best_err2)*1000)


# ============ 测试 ============
def main():
    # 起点：j1=37° j2=37° j3=6° j5=-43°
    j2_start = 37.0
    j3_start = 6.0
    j5_start = -43.0

    x_t, z_t = planar_fk(j2_start, j3_start, j5_start)
    print(f'=== 起点 ===')
    print(f'  j2={j2_start}°  j3={j3_start}°  j5={j5_start}°')
    print(f'  tip: x={x_t*1000:+.2f}mm  z={z_t*1000:+.2f}mm')
    print()

    # FK 验证：起点用 URDF 数据反算（你的日志）
    print(f'=== 验证平面 FK（用你日志里的数据）===')
    # 你日志里起点 tip r≈1371, z≈-529 或 r≈1407, z≈-519（不同次）
    # 这里只是看公式趋势是否合理
    print(f'  起点 FK: ({x_t*1000:.1f}, {z_t*1000:.1f})mm')
    print(f'  → 起点 j2=37°, j3=6°, j5=-43° 时 tip 在 (x, z) 平面的位置')
    print(f'  → 和 URDF 实际 tip 位置对比需要 URDF FK，此脚本不调 ROS')
    print()

    # 扫描 j5
    print(f'=== j5 从 {j5_start}° → -90° 扫描 ===')
    print(f'{"j5":>8}  {"j2":>10}  {"j3":>10}  {"Δj2":>8}  {"Δj3":>8}  {"tip误差":>10}')
    print('-' * 70)

    for j5_t in range(int(j5_start), -91, -3):
        j2_t, j3_t, err = planar_ik_j5_fixed(x_t, z_t, j5_t)
        if j2_t is None:
            print(f'{j5_t:>7}°  {"无解":>10}  {"":>10}  {"":>8}  {"":>8}  {err:>8.1f}mm')
        else:
            print(f'{j5_t:>7}°  {j2_t:>9.2f}°  {j3_t:>9.2f}°  '
                  f'{j2_t - j2_start:>+7.2f}  {j3_t - j3_start:>+7.2f}  '
                  f'{err:>8.3f}mm')
    print()

    # 延伸到 -180°
    print(f'=== j5 继续从 -90° → -180° 扫描 ===')
    print(f'{"j5":>8}  {"j2":>10}  {"j3":>10}  {"Δj2":>8}  {"Δj3":>8}  {"tip误差":>10}')
    print('-' * 70)
    for j5_t in range(-90, -181, -5):
        j2_t, j3_t, err = planar_ik_j5_fixed(x_t, z_t, j5_t)
        if j2_t is None:
            print(f'{j5_t:>7}°  {"无解":>10}  {"":>10}  {"":>8}  {"":>8}  {err:>8.1f}mm')
        else:
            print(f'{j5_t:>7}°  {j2_t:>9.2f}°  {j3_t:>9.2f}°  '
                  f'{j2_t - j2_start:>+7.2f}  {j3_t - j3_start:>+7.2f}  '
                  f'{err:>8.3f}mm')
    print()

    # 详细看 j5=-90° 的解
    print(f'=== j5=-90° 时的详细解 ===')
    j2_90, j3_90, err_90 = planar_ik_j5_fixed(x_t, z_t, -90.0)
    if j2_90 is not None:
        print(f'  j2={j2_90:.3f}°  j3={j3_90:.3f}°  误差={err_90:.3f}mm')
        x_check, z_check = planar_fk(j2_90, j3_90, -90.0)
        print(f'  验证 FK: ({x_check*1000:.3f}, {z_check*1000:.3f})mm')
        print(f'  目标 tip: ({x_t*1000:.3f}, {z_t*1000:.3f})mm')
        print(f'  误差: Δx={(x_check-x_t)*1000:+.3f}mm Δz={(z_check-z_t)*1000:+.3f}mm')
    else:
        print(f'  j5=-90° 无解，最小误差 {err_90:.1f}mm')


if __name__ == '__main__':
    main()
