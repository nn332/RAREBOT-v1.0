#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
import math, time, numpy as np

# ===== IMU 稳定检测参数（按现场噪声可调）=====
IMU_STAB_TOL     = 0.10   # 单窗口内 pitch range 阈值（度）
IMU_STAB_WIN     = 0.5    # 单个检测窗口时长（秒）
IMU_STAB_NEED    = 2      # 连续几个窗口稳定才算稳定（2×0.5=1 秒持续稳定）
IMU_STAB_TIMEOUT = 20.0   # 最长等待（秒）；IMU 约 5 秒才稳，给足余量
IMU_SAMPLE_N     = 60     # 稳定后正式采样次数
IMU_SAMPLE_WARN  = 2.0    # 采样期间 range 超过 tol×该倍数则告警
# ==============================================


class Diag(Node):
    def __init__(self):
        super().__init__('diag')
        self.joints = None; self.imu_q = None
        self.create_subscription(JointState, '/joint_states', self.jcb, 10)
        self.create_subscription(Imu, '/imu/data', self.icb, 10)

    def jcb(self, m): self.joints = m
    def icb(self, m): self.imu_q = (m.orientation.x, m.orientation.y,
                                    m.orientation.z, m.orientation.w)

    def j1(self):
        if self.joints is None: return None
        n = list(self.joints.name); p = list(self.joints.position)
        return math.degrees(p[n.index('j1')])

    def pitch(self):
        if self.imu_q is None: return None
        x, y, z, w = self.imu_q
        s = max(-1, min(1, 2 * (w * y - z * x)))
        return math.degrees(math.asin(s))


def wait_imu_stable(n, timeout=IMU_STAB_TIMEOUT, tol=IMU_STAB_TOL,
                    win=IMU_STAB_WIN, need=IMU_STAB_NEED):
    """等待 IMU 稳定，返回 (stable, elapsed, last_range)。"""
    t_start = time.time()
    good_count = 0
    last_range = float('inf')
    while time.time() - t_start < timeout:
        vals = []
        t0 = time.time()
        while time.time() - t0 < win:
            rclpy.spin_once(n, timeout_sec=0.02)
            p = n.pitch()
            if p is not None:
                vals.append(p)
        if len(vals) < 5:
            good_count = 0
            last_range = float('inf')
            continue
        rng = max(vals) - min(vals)
        last_range = rng
        if rng <= tol:
            good_count += 1
            if good_count >= need:
                return True, time.time() - t_start, rng
        else:
            good_count = 0
    return False, time.time() - t_start, last_range


def rec(n, label):
    """提示用户摆位 → 自动等 IMU 稳定 → 正式采样。
    成功返回 (j1, pitch)，跳过返回 (None, None)。"""
    input(f"摆到 {label}，回车后程序自动等 IMU 稳定...")
    print(f"  等待 IMU 稳定（range≤{IMU_STAB_TOL}°，"
          f"连续 {IMU_STAB_NEED}×{IMU_STAB_WIN}s，最长 {IMU_STAB_TIMEOUT}s）...")
    ok, elapsed, rng = wait_imu_stable(n)
    if not ok:
        print(f"  ⚠️ {elapsed:.1f}s 内未稳定（最后 range={rng:.4f}°）")
        ans = input("    a=强制采样 / r=重试 / 其他=跳过本点: ").strip().lower()
        if ans == 'r':
            return rec(n, label)
        if ans != 'a':
            return None, None
    else:
        print(f"  ✅ 已稳定：耗时 {elapsed:.1f}s，range={rng:.4f}°")

    ps, js = [], []
    for _ in range(IMU_SAMPLE_N):
        rclpy.spin_once(n, timeout_sec=0.02)
        p, j = n.pitch(), n.j1()
        if p is not None: ps.append(p)
        if j is not None: js.append(j)
    if not ps or not js:
        print("  ⚠️ 采样数据不足")
        return None, None

    p_range = max(ps) - min(ps)
    print(f"  正式采样：n={len(ps)}, pitch_range={p_range:.4f}°")
    if p_range > IMU_STAB_TOL * IMU_SAMPLE_WARN:
        print(f"  ⚠️ 采样期间 IMU 波动 {p_range:.4f}°，结果可能不可靠")
    return np.mean(js), np.mean(ps)


def main():
    rclpy.init(); n = Diag()
    for _ in range(100):
        rclpy.spin_once(n, timeout_sec=0.05)
        if n.joints and n.imu_q: break
    print("先把 j2 设到 ~40°，j3/j4/j5 固定不动。")
    print("提示：每点回车后程序会自动等 IMU 稳定再采样，无需手动数秒。")
    input("准备好后回车开始...")

    recs = []
    print("\n=== 正向 j1: -40 → +40 ===")
    for t in range(-40, 41, 10):
        j, p = rec(n, f"j1≈{t}°")
        if j is None:
            print(f"  跳过 j1≈{t}°")
            continue
        recs.append((j, p, 'fwd'))
        print(f"  j1={j:+.2f}  pitch={p:+.3f}")

    print("\n=== 反向 j1: +40 → -40 ===")
    for t in range(40, -41, -10):
        j, p = rec(n, f"j1≈{t}°")
        if j is None:
            print(f"  跳过 j1≈{t}°")
            continue
        recs.append((j, p, 'bwd'))
        print(f"  j1={j:+.2f}  pitch={p:+.3f}")

    fwd = [(j, p) for j, p, d in recs if d == 'fwd']
    if len(fwd) < 4:
        print(f"\n⚠️ 正向有效点仅 {len(fwd)} 个，无法拟合，先重跑")
        rclpy.shutdown(); return

    jr = np.radians([x[0] for x in fwd])
    pr = np.array([x[1] for x in fwd])
    M = np.column_stack([np.sin(jr), np.cos(jr), np.ones_like(jr)])
    (A, B, C), *_ = np.linalg.lstsq(M, pr, rcond=None)
    amp = math.hypot(A, B)
    phase = math.degrees(math.atan2(B, A))
    resid = pr - M @ np.array([A, B, C])
    print(f"\n拟合 pitch = A·sin(j1)+B·cos(j1)+C")
    print(f"  A={A:+.4f}  B={B:+.4f}  C={C:+.4f}")
    print(f"  振幅(≈基座倾斜角) = {amp:.3f}°")
    print(f"  相位 = {phase:+.1f}°")
    print(f"  残差 std={resid.std():.3f}°  max={np.abs(resid).max():.3f}°")

    fwd_d = {round(j): p for j, p, d in recs if d == 'fwd'}
    bwd_d = {round(j): p for j, p, d in recs if d == 'bwd'}
    print("\n回环检查:")
    for j in sorted(set(fwd_d) & set(bwd_d)):
        print(f"  j1={j:+d}: fwd={fwd_d[j]:+.3f} bwd={bwd_d[j]:+.3f} "
              f"diff={fwd_d[j]-bwd_d[j]:+.3f}")

    rclpy.shutdown()


if __name__ == '__main__':
    main()
