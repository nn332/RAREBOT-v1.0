#!/usr/bin/env python3
"""验证 tool_tip 定义是否准确 (TCP 验证)"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetPositionFK
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
import numpy as np
import time


JOINT_NAMES = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']


class VerifyTCP(Node):
    def __init__(self):
        super().__init__('verify_tcp')

        self.fk_client = self.create_client(GetPositionFK, '/compute_fk')
        if not self.fk_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("compute_fk 服务不可用 (确认 move_group 是否已启动)")

        self.latest_joints = None
        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.joint_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_cb, qos)

    def joint_cb(self, msg):
        self.latest_joints = msg

    def spin_for(self, duration=0.3):
        t0 = time.time()
        while time.time() - t0 < duration and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)

    def get_joint_positions(self):
        if self.latest_joints is None:
            return None
        names = list(self.latest_joints.name)
        pos = list(self.latest_joints.position)
        if len(names) < 6 or len(pos) < 6:
            return None
        result = []
        for n in JOINT_NAMES:
            if n not in names:
                return None
            result.append(pos[names.index(n)])
        return result

    def call_fk(self):
        self.spin_for(0.3)
        joints = self.get_joint_positions()
        if joints is None:
            print("  未收到 /joint_states (确认底层 ros2_control 节点是否已启动)")
            return None
        req = GetPositionFK.Request()
        req.header.frame_id = 'base_link'
        req.fk_link_names = ['tool_tip']
        req.robot_state.joint_state.name = JOINT_NAMES
        req.robot_state.joint_state.position = list(joints)
        fut = self.fk_client.call_async(req)
        t0 = time.time()
        while rclpy.ok() and not fut.done():
            rclpy.spin_once(self, timeout_sec=0.02)
            if time.time() - t0 > 5.0:
                print("  FK 超时")
                return None
        r = fut.result()
        if r is None or r.error_code.val != 1:
            print(f"  FK 失败 err={r.error_code.val if r else None}")
            return None
        p = r.pose_stamped[0].pose.position
        return np.array([p.x, p.y, p.z]) * 1000.0, joints


def main():
    rclpy.init()
    try:
        node = VerifyTCP()
    except Exception as e:
        print(f"初始化失败: {e}")
        rclpy.shutdown()
        return

    print("=" * 68)
    print("  tool_tip 验证 (TCP 精度验证)")
    print("=" * 68)
    print("  操作流程:")
    print("    1. 找一个固定参考点（针尖、V 型槽、小凹坑、螺丝孔）")
    print("    2. 机器人尖点接触它，停稳")
    print("    3. 按回车记录")
    print("    4. 换一个姿态，仍接触同一个点")
    print("    5. 重复 4~6 次，每次姿态都不同")
    print("=" * 68)
    
    # 等待一下确认有数据
    print("等待 /joint_states 数据...")
    t0 = time.time()
    while node.get_joint_positions() is None and time.time() - t0 < 3.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    
    if node.get_joint_positions() is None:
        print("❌ 警告: 目前仍收不到 /joint_states，请检查 ros2_control 环境！")
    else:
        print("✅ 已收到 /joint_states，准备开始。")
    print("=" * 68)

    results = []
    joints_list = []

    while True:
        n = len(results)
        print(f"\n--- 第 {n + 1} 次接触 ---")
        # 修复 Bug：接住用户的输入并判断
        cmd = input("用尖点接触固定点，停稳后按回车记录（q 退出并汇总）: ").strip().lower()
        if cmd == 'q':
            break

        r = node.call_fk()
        if r is None:
            print("  记录失败，本次跳过")
            continue
        
        p_base, joints = r
        results.append(p_base)
        joints_list.append(joints)

        print(f"  记录: X={p_base[0]:+.2f}  Y={p_base[1]:+.2f}  Z={p_base[2]:+.2f} mm")
        print(f"  关节角 (deg): " +
              "  ".join(f"{np.degrees(v):+.2f}" for v in joints))

        if len(results) >= 2:
            P = np.array(results)
            center = P.mean(axis=0)
            print(f"\n  当前 {len(results)} 次的统计:")
            print(f"    均值: ({center[0]:+.2f}, {center[1]:+.2f}, {center[2]:+.2f}) mm")
            for i, p in enumerate(P):
                diff = np.linalg.norm(p - center)
                print(f"    第 {i+1} 次偏差: {diff:.2f} mm")

        ans = input("\n继续下一次？(y=继续 / 其他=汇总): ").strip().lower()
        if ans != 'y':
            break

    if len(results) < 2:
        print("\n数据太少，至少 2 次")
        node.destroy_node()
        rclpy.shutdown()
        return

    P = np.array(results)
    center = P.mean(axis=0)

    print("\n" + "=" * 68)
    print("  汇总")
    print("=" * 68)
    print(f"  测试次数: {len(results)}")
    print(f"  均值: X={center[0]:+.2f}  Y={center[1]:+.2f}  Z={center[2]:+.2f} mm")
    print()
    print("  每次的坐标和偏差:")
    for i, p in enumerate(P):
        diff = np.linalg.norm(p - center)
        print(f"    {i+1}: ({p[0]:+9.2f}, {p[1]:+9.2f}, {p[2]:+9.2f})  "
              f"偏差 {diff:7.2f} mm")

    x_range = P[:, 0].max() - P[:, 0].min()
    y_range = P[:, 1].max() - P[:, 1].min()
    z_range = P[:, 2].max() - P[:, 2].min()
    total_range = np.linalg.norm(P.max(axis=0) - P.min(axis=0))

    print()
    print(f"  X range: {x_range:.2f} mm")
    print(f"  Y range: {y_range:.2f} mm")
    print(f"  Z range: {z_range:.2f} mm")
    print(f"  总跨度 (max-min 3D 距离): {total_range:.2f} mm")

    print()
    print("=" * 68)
    if total_range < 3.0:
        print("  ✅ tool_tip 准 (总跨度 < 3mm)")
    elif total_range < 10.0:
        print("  ⚠️ tool_tip 有偏差 (3~10mm)")
    else:
        print(f"  ❌ tool_tip 不准 (总跨度 {total_range:.1f}mm > 10mm)")
        print("     必须先做 TCP 标定，修正 URDF 里 tool_tip 的 origin")
    print("=" * 68)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
