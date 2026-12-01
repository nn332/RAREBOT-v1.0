#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetCartesianPath, GetPositionFK
from moveit_msgs.msg import DisplayTrajectory
from geometry_msgs.msg import Pose
import numpy as np
import time


Q_START = [-0.262032, 0.401899, 0.080774, 0.028899, -0.577884, -1.412001]
TARGET_ANGLE = 90.0
YAW_OFFSET_DEG = -45.0
NUM_WAYPOINTS = 18      # 每 5° 一个 waypoint
MAX_STEP = 0.005        # 每个轨迹点的末端位移不超过 5mm


class CartesianLayDown(Node):
    def __init__(self):
        super().__init__('cartesian_lay_down')
        self.cart_client = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.fk_client = self.create_client(GetPositionFK, '/compute_fk')
        self.display_pub = self.create_publisher(DisplayTrajectory, '/display_planned_path', 10)
        print("等待服务...")
        self.cart_client.wait_for_service(timeout_sec=10.0)
        self.fk_client.wait_for_service(timeout_sec=10.0)
        print("✅ 服务就绪")

    def spin_until_done(self, future, timeout=30.0):
        t0 = time.time()
        while rclpy.ok() and not future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.time() - t0 > timeout:
                return False
        return future.done()

    def call_fk(self, joint):
        req = GetPositionFK.Request()
        req.header.frame_id = 'base_link'
        req.fk_link_names = ['tool_tip']
        req.robot_state.joint_state.name = ['j1','j2','j3','j4','j5','j6']
        req.robot_state.joint_state.position = list(joint)
        future = self.fk_client.call_async(req)
        if not self.spin_until_done(future, 10.0):
            return None
        r = future.result()
        if r is None or r.error_code.val != 1:
            return None
        return r.pose_stamped[0].pose

    def slerp(self, q1, q2, t):
        q1 = np.array(q1, dtype=float)
        q2 = np.array(q2, dtype=float)
        dot = np.dot(q1, q2)
        if dot < 0:
            q1 = -q1
            dot = -dot
        if dot > 0.9995:
            r = q1 + t * (q2 - q1)
            return (r / np.linalg.norm(r)).tolist()
        theta_0 = np.arccos(np.clip(dot, -1.0, 1.0))
        theta = theta_0 * t
        s1 = np.cos(theta) - dot * np.sin(theta) / np.sin(theta_0)
        s2 = np.sin(theta) / np.sin(theta_0)
        r = s1 * q1 + s2 * q2
        return (r / np.linalg.norm(r)).tolist()

    def run(self):
        # 1. 起始位姿
        print("\n[1] 获取起始 tool_tip 位姿")
        pose = self.call_fk(Q_START)
        if pose is None:
            print("❌ FK 失败")
            return
        tip_pos = (pose.position.x, pose.position.y, pose.position.z)
        q_start = (pose.orientation.x, pose.orientation.y,
                   pose.orientation.z, pose.orientation.w)
        print(f"  位置: ({tip_pos[0]:.4f}, {tip_pos[1]:.4f}, {tip_pos[2]:.4f})")
        print(f"  姿态: ({q_start[0]:.4f}, {q_start[1]:.4f}, {q_start[2]:.4f}, {q_start[3]:.4f})")

        # 2. 计算目标姿态（绕 Z 旋转 YAW_OFFSET_DEG，再绕水平轴旋转 90°）
        horiz = np.array([tip_pos[0], tip_pos[1], 0.0])
        horiz = horiz / np.linalg.norm(horiz)
        yaw = np.radians(YAW_OFFSET_DEG)
        Rot_z = np.array([
            [np.cos(yaw), -np.sin(yaw), 0],
            [np.sin(yaw),  np.cos(yaw), 0],
            [0,            0,            1]
        ])
        horiz_rot = Rot_z @ horiz
        horiz_rot = horiz_rot / np.linalg.norm(horiz_rot)
        rot_axis = np.cross(horiz_rot, np.array([0, 0, 1.0]))
        rot_axis = rot_axis / np.linalg.norm(rot_axis)
        angle = np.radians(TARGET_ANGLE)
        q_rot = np.array([rot_axis[0]*np.sin(angle/2),
                          rot_axis[1]*np.sin(angle/2),
                          rot_axis[2]*np.sin(angle/2),
                          np.cos(angle/2)])
        q1 = q_rot
        q2 = np.array(q_start)
        qw = q1[3]*q2[3] - q1[0]*q2[0] - q1[1]*q2[1] - q1[2]*q2[2]
        qx = q1[3]*q2[0] + q1[0]*q2[3] + q1[1]*q2[2] - q1[2]*q2[1]
        qy = q1[3]*q2[1] - q1[0]*q2[2] + q1[1]*q2[3] + q1[2]*q2[0]
        qz = q1[3]*q2[2] + q1[0]*q2[1] - q1[1]*q2[0] + q1[2]*q2[3]
        q_end = (qx, qy, qz, qw)
        print(f"\n  目标姿态: ({qx:.4f}, {qy:.4f}, {qz:.4f}, {qw:.4f})")

        # 3. 生成 waypoints（位置不变，姿态用 slerp 插值）
        waypoints = []
        for i in range(1, NUM_WAYPOINTS + 1):
            t = i / NUM_WAYPOINTS
            q_i = self.slerp(q_start, q_end, t)
            p = Pose()
            p.position.x = float(tip_pos[0])
            p.position.y = float(tip_pos[1])
            p.position.z = float(tip_pos[2])
            p.orientation.x = float(q_i[0])
            p.orientation.y = float(q_i[1])
            p.orientation.z = float(q_i[2])
            p.orientation.w = float(q_i[3])
            waypoints.append(p)

        print(f"\n[2] 调用 compute_cartesian_path（{len(waypoints)} 个 waypoint）")
        req = GetCartesianPath.Request()
        req.header.frame_id = 'base_link'
        req.start_state.joint_state.name = ['j1','j2','j3','j4','j5','j6']
        req.start_state.joint_state.position = list(Q_START)
        req.group_name = 'arm'
        req.link_name = 'tool_tip'
        req.max_step = MAX_STEP
        req.jump_threshold = 0.0
        req.avoid_collisions = False
        req.waypoints = waypoints

        future = self.cart_client.call_async(req)
        if not self.spin_until_done(future, timeout=30.0):
            print("❌ 服务超时")
            return
        result = future.result()
        if result is None:
            print("❌ 无结果")
            return

        print(f"\n[3] 笛卡尔路径规划结果:")
        print(f"  fraction: {result.fraction * 100:.2f}%")
        print(f"  error_code: {result.error_code.val}")
        print(f"  轨迹点数: {len(result.solution.joint_trajectory.points)}")

        if result.fraction > 0.99:
            print("\n✅ 完整笛卡尔路径生成成功！")
            # 发布到 /display_planned_path
            display = DisplayTrajectory()
            display.model_id = ''
            display.trajectory_start = result.start_state
            display.trajectory.append(result.solution)
            # 多次发布让 RViz 稳定接收
            for _ in range(3):
                self.display_pub.publish(display)
                time.sleep(0.1)
            print(f"  📤 已发布到 /display_planned_path")
        else:
            print(f"\n⚠️ 只完成 {result.fraction*100:.1f}% 的路径，可能遇到奇异或碰撞")


def main():
    rclpy.init()
    try:
        node = CartesianLayDown()
        node.run()
        node.destroy_node()
    except KeyboardInterrupt:
        print("\n用户中断")
    finally:
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
