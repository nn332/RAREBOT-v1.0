#!/usr/bin/env python3
"""IMU-大臂标定（零位 + 符号，比例固定 1）

IMU 刚性装在大臂上，imu_raw 变化量 = 物理角变化量。
只需标：
  imu_zero : 大臂在零位时 imu_raw 的值
  sign     : 大臂正转时 imu_raw 变大(+1) 还是变小(-1)
  zero_phys: 零位处的物理角（默认 0，即机械零位=水平）

物理角 = zero_phys + sign * (imu_raw - imu_zero)
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
import numpy as np
import json
import os
import time


OUT_FILE = os.path.expanduser('~/ros2_ws/imu_arm_calib.json')


class ImuArmCalib(Node):
    def __init__(self):
        super().__init__('imu_arm_calib')
        self.q = None
        self.joints = None
        self.create_subscription(Imu, '/imu/data', self.imu_cb, 10)
        self.create_subscription(JointState, '/joint_states', self.joint_cb, 10)

    def imu_cb(self, msg):
        self.q = [msg.orientation.x, msg.orientation.y,
                  msg.orientation.z, msg.orientation.w]

    def joint_cb(self, msg):
        self.joints = msg

    def get_imu_pitch_deg(self):
        if self.q is None:
            return None
        x, y, z, w = self.q
        sinp = 2 * (w * y - z * x)
        sinp = max(-1.0, min(1.0, sinp))
        return float(np.degrees(np.arcsin(sinp)))

    def get_j2_deg(self):
        if self.joints is None:
            return None
        names = list(self.joints.name)
        if 'j2' not in names:
            return None
        return float(np.degrees(self.joints.position[names.index('j2')]))


def collect_avg(node, n=30):
    pitches, j2s = [], []
    for _ in range(n):
        rclpy.spin_once(node, timeout_sec=0.05)
        p = node.get_imu_pitch_deg()
        j = node.get_j2_deg()
        if p is not None and j is not None:
            pitches.append(p)
            j2s.append(j)
    if not pitches:
        return None, None
    return float(np.mean(pitches)), float(np.mean(j2s))


def main():
    rclpy.init()
    node = ImuArmCalib()

    print("=" * 70)
    print("IMU-大臂标定（零位 + 符号，比例固定 1）")
    print("=" * 70)
    print("原理：IMU 刚性装在大臂上，imu_raw 变化量 = 物理角变化量。")
    print("      只需标零位和符号，形变自动保留。")
    print()

    # ===== 第 1 步：零位 =====
    print("【第 1 步】把大臂移到机械零位（编码器 j2 ≈ 0°），等 3 秒稳定")
    input("  摆好后按回车采集零位...")
    time.sleep(1.0)
    imu_zero, enc_zero = collect_avg(node)
    if imu_zero is None:
        print("❌ 数据缺失，检查 /imu/data 和 /joint_states")
        return
    print(f"  ✅ 零位: imu_raw={imu_zero:+.3f}°  j2_enc={enc_zero:+.3f}°")

    # ===== 第 2 步：非零位，判断符号 =====
    print()
    print("【第 2 步】把大臂往正方向转约 20°，等 3 秒稳定")
    input("  摆好后按回车采集符号...")
    time.sleep(1.0)
    imu_pos, enc_pos = collect_avg(node)
    if imu_pos is None:
        print("❌ 数据缺失")
        return
    print(f"  ✅ 非零位: imu_raw={imu_pos:+.3f}°  j2_enc={enc_pos:+.3f}°")

    delta_enc = enc_pos - enc_zero
    delta_imu = imu_pos - imu_zero
    if abs(delta_enc) < 5:
        print(f"❌ 两次编码器变化太小（{delta_enc:.1f}°），无法判断符号")
        return

    sign = 1.0 if (delta_enc * delta_imu) > 0 else -1.0
    print()
    print(f"  编码器变化: {delta_enc:+.3f}°")
    print(f"  imu_raw 变化: {delta_imu:+.3f}°")
    print(f"  ✅ 判定符号: sign = {sign:+.0f}")

    # ===== 第 3 步：零位物理角（可选） =====
    print()
    print("【第 3 步】零位处的物理角（如果机械零位就是水平，直接回车=0）")
    zp = input("  zero_phys（度）: ").strip()
    zero_phys = float(zp) if zp else 0.0

    # ===== 验证 =====
    print()
    print("=" * 70)
    print("验证：物理角 = zero_phys + sign * (imu_raw - imu_zero)")
    print("=" * 70)
    phys_zero = zero_phys + sign * (imu_zero - imu_zero)
    phys_pos = zero_phys + sign * (imu_pos - imu_zero)
    print(f"  零位:   物理角={phys_zero:+.3f}°  编码器={enc_zero:+.3f}°  "
          f"形变={phys_zero - enc_zero:+.3f}°")
    print(f"  非零位: 物理角={phys_pos:+.3f}°  编码器={enc_pos:+.3f}°  "
          f"形变={phys_pos - enc_pos:+.3f}°")
    print()
    print(f"  >> 形变量={phys_pos - enc_pos:+.3f}° 就是 IMU 测到的真实形变，")
    print(f"     系统会用它来补偿 j2 反馈。")

    # ===== 保存 =====
    data = {
        'model': 'zero_sign',
        'imu_zero': imu_zero,
        'sign': sign,
        'zero_phys': zero_phys,
        'note': '物理角 = zero_phys + sign * (imu_raw - imu_zero)，比例固定 1',
    }
    with open(OUT_FILE, 'w') as f:
        json.dump(data, f, indent=2)

    print(f"\n✅ 已保存 {OUT_FILE}")
    print(f'   "imu_zero": {imu_zero:.6f}')
    print(f'   "sign": {sign:.0f}')
    print(f'   "zero_phys": {zero_phys:.6f}')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
