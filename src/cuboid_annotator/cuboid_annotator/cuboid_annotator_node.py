#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import PoseStamped, Point, Pose
from sensor_msgs.msg import JointState
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, RobotState, DisplayTrajectory
from moveit_msgs.msg import PositionConstraint, BoundingVolume, OrientationConstraint
from moveit_msgs.srv import GetPositionIK, GetPositionFK, GetCartesianPath
from shape_msgs.msg import SolidPrimitive
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
import cv2
import numpy as np
import json
import os
import threading
import sys
import time
import random

# 躺平动作参数
LAY_DOWN_ANGLE_DEG = 90.0
LAY_DOWN_YAW_DEG = -45.0
LAY_DOWN_NUM_WAYPOINTS = 18
LAY_DOWN_MAX_STEP = 0.005

# 倾斜动作参数（笛卡尔模式用）
TILT_ANGLE_DEG = -10.0
TILT_NUM_WAYPOINTS = 10


class CuboidAnnotatorROS(Node):
    def __init__(self):
        super().__init__('cuboid_annotator_ros')

        # ===== 参数 =====
        self.declare_parameter('camera_id', 0)
        self.declare_parameter('object_width', 0.42)
        self.declare_parameter('object_length', 0.27)
        self.declare_parameter('object_height', 0.23)
        self.declare_parameter('output_path', 'cuboid_annotations.json')

        camera_id = self.get_parameter('camera_id').value
        object_width = self.get_parameter('object_width').value
        object_length = self.get_parameter('object_length').value
        object_height = self.get_parameter('object_height').value
        output_path = self.get_parameter('output_path').value



        # ===== 相机内参 =====
        self.camera_matrix = np.array([
            [702.7993676, 0.0, 647.62686788],
            [0.0, 699.24789231, 360.11893612],
            [0.0, 0.0, 1.0]
        ], dtype=np.float32)
        self.dist_coeffs = np.array([
            0.11438355, -0.24280797, -0.00241821, 0.00073715, 0.10202041
        ], dtype=np.float32)

        # ===== 手眼矩阵 =====
        self.T_cam2base = self.build_handeye_matrix()

        # ===== worker 节点 =====
        self.worker_node = rclpy.create_node('cuboid_worker')
        self.worker_executor = SingleThreadedExecutor()
        self.worker_executor.add_node(self.worker_node)
        self.worker_thread = threading.Thread(target=self.worker_executor.spin, daemon=True)
        self.worker_thread.start()

        self.ik_client = self.worker_node.create_client(GetPositionIK, '/compute_ik')
        self.fk_client = self.worker_node.create_client(GetPositionFK, '/compute_fk')
        self.cart_client = self.worker_node.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.move_action_client = ActionClient(self.worker_node, MoveGroup, '/move_action')
        self.exec_action_client = ActionClient(self.worker_node, ExecuteTrajectory, '/execute_trajectory')

        self.get_logger().info("等待服务/action...")
        self.ik_client.wait_for_service(timeout_sec=10.0)
        self.fk_client.wait_for_service(timeout_sec=10.0)
        self.cart_client.wait_for_service(timeout_sec=10.0)
        self.move_action_client.wait_for_server(timeout_sec=10.0)
        self.exec_action_client.wait_for_server(timeout_sec=10.0)
        self.get_logger().info("✅ 服务/action 就绪")

        # ===== 发布者 =====
        self.target_pose_pub = self.create_publisher(PoseStamped, '/target_pose', 10)
        self.target_point_pub = self.create_publisher(Point, '/target_point', 10)
        self.display_pub = self.create_publisher(DisplayTrajectory, '/display_planned_path', 10)

        # ===== 摄像头 =====
        self.cap = cv2.VideoCapture(camera_id)
        if not self.cap.isOpened():
            self.get_logger().error(f"无法打开摄像头 /dev/video{camera_id}")
            return
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        self.get_logger().info(f"✅ 摄像头已打开 (ID={camera_id})")

        # ===== 标注器 =====
        self.annotator = ManualAnnotator(
            output_file=os.path.expanduser(output_path),
            object_width=object_width,
            object_length=object_length,
            object_height=object_height,
            logger=self.get_logger()
        )
        self.annotation_thread = threading.Thread(
            target=self.annotator.run,
            args=(self.cap, self.camera_matrix, self.dist_coeffs)
        )
        self.annotation_thread.daemon = True
        self.annotation_thread.start()

        # ===== 关节状态 =====
        self.latest_joint_state = None
        self.joint_state_timestamp = time.time()
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        self.joint_state_sub = self.create_subscription(JointState, '/joint_states', self.joint_state_callback, qos)

        self.timer = self.create_timer(0.5, self.check_thread_status)

        self.get_logger().info("=" * 60)
        self.get_logger().info("✅ 视觉引导节点已启动")
        self.get_logger().info("=" * 60)

    def joint_state_callback(self, msg):
        self.latest_joint_state = msg
        self.joint_state_timestamp = time.time()

    def build_handeye_matrix(self):
        R_align = np.array([[0,0,1],[-1,0,0],[0,-1,0]])
        theta = np.radians(-7.0)
        Ry = np.array([
            [np.cos(theta), 0, np.sin(theta)],
            [0, 1, 0],
            [-np.sin(theta), 0, np.cos(theta)]
        ])
        R_cam2base = Ry @ R_align
        t_cam2base = np.array([120.0, 205.0, -210.0])
        T = np.eye(4)
        T[:3, :3] = R_cam2base
        T[:3, 3] = t_cam2base
        return T

    def cam_to_base(self, point_cam):
        if self.T_cam2base is None:
            return None
        point_h = np.append(point_cam, 1.0)
        point_base = self.T_cam2base @ point_h
        return point_base[:3] / 1000.0

    def euler_to_quat(self, roll_deg, pitch_deg, yaw_deg):
        roll = np.radians(roll_deg); pitch = np.radians(pitch_deg); yaw = np.radians(yaw_deg)
        cy = np.cos(yaw * 0.5); sy = np.sin(yaw * 0.5)
        cp = np.cos(pitch * 0.5); sp = np.sin(pitch * 0.5)
        cr = np.cos(roll * 0.5); sr = np.sin(roll * 0.5)
        return (sr*cp*cy - cr*sp*sy,
                cr*sp*cy + sr*cp*sy,
                cr*cp*sy - sr*sp*cy,
                cr*cp*cy + sr*sp*sy)

    def slerp_quat(self, q1, q2, t):
        q1 = np.array(q1, dtype=float); q2 = np.array(q2, dtype=float)
        dot = np.dot(q1, q2)
        if dot < 0:
            q1 = -q1; dot = -dot
        if dot > 0.9995:
            r = q1 + t * (q2 - q1)
            return (r / np.linalg.norm(r)).tolist()
        theta_0 = np.arccos(np.clip(dot, -1.0, 1.0))
        theta = theta_0 * t
        s1 = np.cos(theta) - dot * np.sin(theta) / np.sin(theta_0)
        s2 = np.sin(theta) / np.sin(theta_0)
        r = s1 * q1 + s2 * q2
        return (r / np.linalg.norm(r)).tolist()

    def _quat_from_axis_angle(self, axis, angle_rad):
        half = angle_rad * 0.5
        s = np.sin(half)
        axis = np.array(axis, dtype=float)
        axis = axis / np.linalg.norm(axis)
        return [axis[0]*s, axis[1]*s, axis[2]*s, np.cos(half)]

    def _quat_mul(self, q1, q2):
        x1,y1,z1,w1 = q1
        x2,y2,z2,w2 = q2
        return [
            w1*x2 + x1*w2 + y1*z2 - z1*y2,
            w1*y2 - x1*z2 + y1*w2 + z1*x2,
            w1*z2 + x1*y2 - y1*x2 + z1*w2,
            w1*w2 - x1*x2 - y1*y2 - z1*z2
        ]
    def solve_ik(self, pos, quat, seed=None):
        """调用 /compute_ik 求解"""
        req = GetPositionIK.Request()
        req.ik_request.group_name = 'arm'
        req.ik_request.ik_link_name = 'tool_tip'
        if seed is not None:
            req.ik_request.robot_state.joint_state.name = ['j1','j2','j3','j4','j5','j6']
            req.ik_request.robot_state.joint_state.position = list(seed)
        req.ik_request.pose_stamped.header.frame_id = 'base_link'
        req.ik_request.pose_stamped.pose.position.x = float(pos[0])
        req.ik_request.pose_stamped.pose.position.y = float(pos[1])
        req.ik_request.pose_stamped.pose.position.z = float(pos[2])
        req.ik_request.pose_stamped.pose.orientation.x = float(quat[0])
        req.ik_request.pose_stamped.pose.orientation.y = float(quat[1])
        req.ik_request.pose_stamped.pose.orientation.z = float(quat[2])
        req.ik_request.pose_stamped.pose.orientation.w = float(quat[3])
        req.ik_request.timeout.sec = 5
        req.ik_request.avoid_collisions = False
        future = self.ik_client.call_async(req)
        if not self.wait_future(future, timeout=10.0):
            return None
        r = future.result()
        if r is None or r.error_code.val != 1 or len(r.solution.joint_state.position) < 6:
            return None
        return list(r.solution.joint_state.position[:6])
    def solve_ik_soft_j4(self, pos, quat, j4_hint, j4_tol=0.35, seed=None):
        """IK 求解，j4 加软约束（±j4_tol ≈ ±20°）"""
        req = GetPositionIK.Request()
        req.ik_request.group_name = 'arm'
        req.ik_request.ik_link_name = 'tool_tip'
        if seed is not None:
            req.ik_request.robot_state.joint_state.name = ['j1','j2','j3','j4','j5','j6']
            req.ik_request.robot_state.joint_state.position = list(seed)

        # j4 软约束
        jc4 = JointConstraint()
        jc4.joint_name = 'j4'
        jc4.position = float(j4_hint)
        jc4.tolerance_above = j4_tol
        jc4.tolerance_below = j4_tol
        jc4.weight = 1.0
        req.ik_request.constraints.joint_constraints.append(jc4)

        req.ik_request.pose_stamped.header.frame_id = 'base_link'
        req.ik_request.pose_stamped.pose.position.x = float(pos[0])
        req.ik_request.pose_stamped.pose.position.y = float(pos[1])
        req.ik_request.pose_stamped.pose.position.z = float(pos[2])
        req.ik_request.pose_stamped.pose.orientation.x = float(quat[0])
        req.ik_request.pose_stamped.pose.orientation.y = float(quat[1])
        req.ik_request.pose_stamped.pose.orientation.z = float(quat[2])
        req.ik_request.pose_stamped.pose.orientation.w = float(quat[3])
        req.ik_request.timeout.sec = 5
        req.ik_request.avoid_collisions = False

        future = self.ik_client.call_async(req)
        if not self.wait_future(future, timeout=15.0):
            return None
        r = future.result()
        if r is None or r.error_code.val != 1 or len(r.solution.joint_state.position) < 6:
            return None
        return list(r.solution.joint_state.position[:6])
    def plan_stepwise_cartesian_j4_soft(self, start_joint_state, angle_deg,
                                        yaw_deg=0.0, use_yaw_offset=True,
                                        num_waypoints=18, j4_tol=0.5,
                                        plan_only=True, label="分步笛卡尔"):
        """tool_tip 严格不动；每步 IK 选'离上一步 j4 最近'的解，j4 单调平滑"""
        if start_joint_state is None:
            print(f"  ⚠️ {label}: 起始关节为空"); return False, None

        pose = self.call_fk(start_joint_state)
        if pose is None:
            print(f"  ❌ {label}: FK 失败"); return False, None
        tip_pos = (pose.position.x, pose.position.y, pose.position.z)
        q_start = (pose.orientation.x, pose.orientation.y,
                   pose.orientation.z, pose.orientation.w)
        print(f"\n▶ {label}: 角度 {angle_deg}°, YAW {yaw_deg}°, 步数 {num_waypoints}")
        print(f"  起始 tool_tip: ({tip_pos[0]:.4f}, {tip_pos[1]:.4f}, {tip_pos[2]:.4f})")
        print(f"  j4 每步软约束: ±{np.degrees(j4_tol):.1f}°")

        angle = np.radians(angle_deg)
        if use_yaw_offset:
            horiz = np.array([tip_pos[0], tip_pos[1], 0.0])
            n = np.linalg.norm(horiz)
            if n < 1e-6:
                horiz = np.array([1.0, 0.0, 0.0])
            else:
                horiz = horiz / n
            yaw_rad = np.radians(yaw_deg)
            Rot_z = np.array([
                [np.cos(yaw_rad), -np.sin(yaw_rad), 0],
                [np.sin(yaw_rad),  np.cos(yaw_rad), 0],
                [0,                0,                1]
            ])
            horiz_rot = Rot_z @ horiz
            horiz_rot = horiz_rot / np.linalg.norm(horiz_rot)
            rot_axis = np.cross(horiz_rot, np.array([0, 0, 1.0]))
            rot_axis = rot_axis / np.linalg.norm(rot_axis)
        else:
            rot_axis = np.array([0.0, 1.0, 0.0])

        q_rot = self._quat_from_axis_angle(rot_axis, angle)
        q_end = self._quat_mul(q_rot, q_start)

        j5_start = start_joint_state[4]

        alt_seeds = [
            list(start_joint_state),
            [0.0, 0.5, -0.5, 0.0, j5_start, 0.0],
            [0.0, 0.8, -0.8, 0.0, j5_start, 0.0],
            [0.0, 1.0, -1.0, 0.0, j5_start, 0.0],
            [0.0, 1.2, -1.2, 0.0, j5_start, 0.0],
            [0.0, 1.5, -1.5, 0.0, j5_start, 0.0],
        ]

        last_q = list(start_joint_state)
        all_q_targets = []
        for i in range(1, num_waypoints + 1):
            t = i / num_waypoints
            q_i = self.slerp_quat(q_start, q_end, t)

            # ===== 关键改动：j4 hint 用"上一步的 j4" =====
            j4_hint = last_q[3]

            candidates = []
            q_t = self.solve_ik_soft_j4(tip_pos, q_i, j4_hint=j4_hint,
                                         j4_tol=j4_tol, seed=last_q)
            if q_t is not None:
                candidates.append(q_t)
            for sd in alt_seeds:
                q_t = self.solve_ik_soft_j4(tip_pos, q_i, j4_hint=j4_hint,
                                             j4_tol=j4_tol, seed=sd)
                if q_t is not None:
                    candidates.append(q_t)

            if not candidates:
                print(f"  ❌ 第 {i}/{num_waypoints} 步 IK 全部失败")
                return False, None

            # ===== 关键改动：选"离上一步 j4 最近"的解 =====
            best_q = min(candidates, key=lambda q: abs(q[3] - last_q[3]))
            j4_chg = np.degrees(best_q[3] - start_joint_state[3])
            j5_chg = np.degrees(best_q[4] - j5_start)
            step_j4 = np.degrees(best_q[3] - last_q[3])
            print(f"  step {i}/{num_waypoints}: j4累计 {j4_chg:+.1f}°(本步{step_j4:+.1f}°), j5 {j5_chg:+.1f}°  ({len(candidates)} 解)")
            all_q_targets.append(best_q)
            last_q = best_q

        print(f"\n  逐条规划 {num_waypoints} 段...")
        prev_q = list(start_joint_state)
        for i, q_target in enumerate(all_q_targets):
            ok, angles = self.send_goal_joint(q_target, f"step {i+1}/{num_waypoints}",
                                               plan_only=plan_only,
                                               start_joint_state=prev_q)
            if not ok:
                return False, None
            prev_q = angles if angles else q_target

        return True, all_q_targets[-1]
    # ============ worker 阻塞调用工具 ============
    def wait_future(self, future, timeout=30.0):
        t0 = time.time()
        while rclpy.ok() and not future.done():
            time.sleep(0.05)
            if time.time() - t0 > timeout:
                return False
        return future.done()

    def call_fk(self, joint_state):
        if joint_state is None:
            return None
        req = GetPositionFK.Request()
        req.header.frame_id = 'base_link'
        req.fk_link_names = ['tool_tip']
        req.robot_state.joint_state.name = ['j1','j2','j3','j4','j5','j6']
        req.robot_state.joint_state.position = list(joint_state)
        future = self.fk_client.call_async(req)
        if not self.wait_future(future, timeout=10.0):
            return None
        r = future.result()
        if r is None or r.error_code.val != 1:
            return None
        return r.pose_stamped[0].pose

    def send_move_goal(self, joint_constraints, start_joint_state=None, plan_only=True):
        goal = MoveGroup.Goal()
        goal.request.group_name = 'arm'
        goal.request.num_planning_attempts = 30
        goal.request.allowed_planning_time = 30.0
        goal.request.max_velocity_scaling_factor = 0.1
        goal.request.max_acceleration_scaling_factor = 0.1

        c = Constraints()
        c.joint_constraints = joint_constraints
        goal.request.goal_constraints.append(c)

        if start_joint_state is not None:
            rs = RobotState()
            rs.joint_state.name = ['j1','j2','j3','j4','j5','j6']
            rs.joint_state.position = [float(v) for v in start_joint_state]
            goal.request.start_state = rs
        goal.planning_options.plan_only = plan_only

        fut = self.move_action_client.send_goal_async(goal)
        if not self.wait_future(fut, timeout=30.0):
            return False, None
        gh = fut.result()
        if gh is None or not gh.accepted:
            return False, None
        rfut = gh.get_result_async()
        if not self.wait_future(rfut, timeout=60.0):
            return False, None
        res = rfut.result()
        if res is None or res.result.error_code.val != 1:
            return False, res.result.error_code.val if res else None
        try:
            pts = res.result.planned_trajectory.joint_trajectory.points
            if pts:
                return True, list(pts[-1].positions)
        except Exception:
            pass
        return True, None

    # ============ 通用笛卡尔旋转 ============
    def plan_cartesian_rotate(self, start_joint_state, angle_deg, yaw_deg=0.0,
                              use_yaw_offset=True, num_waypoints=18,
                              max_step=0.005, plan_only=True, label="笛卡尔旋转"):
        if start_joint_state is None:
            print(f"  ⚠️ {label}: 起始关节为空")
            return False, None

        pose = self.call_fk(start_joint_state)
        if pose is None:
            print(f"  ❌ {label}: FK 失败")
            return False, None
        tip_pos = (pose.position.x, pose.position.y, pose.position.z)
        q_start = (pose.orientation.x, pose.orientation.y,
                   pose.orientation.z, pose.orientation.w)
        print(f"\n▶ {label}: 角度 {angle_deg}°, YAW {yaw_deg}°")
        print(f"  起始 tool_tip: ({tip_pos[0]:.4f}, {tip_pos[1]:.4f}, {tip_pos[2]:.4f})")
        print(f"  起始姿态: ({q_start[0]:.4f}, {q_start[1]:.4f}, {q_start[2]:.4f}, {q_start[3]:.4f})")

        angle = np.radians(angle_deg)
        if use_yaw_offset:
            horiz = np.array([tip_pos[0], tip_pos[1], 0.0])
            n = np.linalg.norm(horiz)
            if n < 1e-6:
                horiz = np.array([1.0, 0.0, 0.0])
            else:
                horiz = horiz / n
            yaw_rad = np.radians(yaw_deg)
            Rot_z = np.array([
                [np.cos(yaw_rad), -np.sin(yaw_rad), 0],
                [np.sin(yaw_rad),  np.cos(yaw_rad), 0],
                [0,                0,                1]
            ])
            horiz_rot = Rot_z @ horiz
            horiz_rot = horiz_rot / np.linalg.norm(horiz_rot)
            rot_axis = np.cross(horiz_rot, np.array([0, 0, 1.0]))
            rot_axis = rot_axis / np.linalg.norm(rot_axis)
        else:
            rot_axis = np.array([0.0, 1.0, 0.0])

        q_rot = self._quat_from_axis_angle(rot_axis, angle)
        q_end = self._quat_mul(q_rot, q_start)
        print(f"  目标姿态: ({q_end[0]:.4f}, {q_end[1]:.4f}, {q_end[2]:.4f}, {q_end[3]:.4f})")

        waypoints = []
        for i in range(1, num_waypoints + 1):
            t = i / num_waypoints
            q_i = self.slerp_quat(q_start, q_end, t)
            p = Pose()
            p.position.x = float(tip_pos[0])
            p.position.y = float(tip_pos[1])
            p.position.z = float(tip_pos[2])
            p.orientation.x = float(q_i[0])
            p.orientation.y = float(q_i[1])
            p.orientation.z = float(q_i[2])
            p.orientation.w = float(q_i[3])
            waypoints.append(p)

        req = GetCartesianPath.Request()
        req.header.frame_id = 'base_link'
        req.start_state.joint_state.name = ['j1','j2','j3','j4','j5','j6']
        req.start_state.joint_state.position = list(start_joint_state)
        req.group_name = 'arm'
        req.link_name = 'tool_tip'
        req.max_step = max_step
        req.jump_threshold = 0.0
        req.avoid_collisions = False
        req.waypoints = waypoints

        future = self.cart_client.call_async(req)
        if not self.wait_future(future, timeout=30.0):
            print(f"  ❌ {label}: compute_cartesian_path 超时")
            return False, None
        result = future.result()
        if result is None:
            print(f"  ❌ {label}: 无结果")
            return False, None
        print(f"  fraction: {result.fraction*100:.1f}%, 轨迹点数: {len(result.solution.joint_trajectory.points)}")

        if result.fraction < 0.99:
            print(f"  ⚠️ {label}: 只完成 {result.fraction*100:.1f}%")
            return False, None

        if plan_only:
            display = DisplayTrajectory()
            display.model_id = ''
            display.trajectory_start = result.start_state
            display.trajectory.append(result.solution)
            for _ in range(3):
                self.display_pub.publish(display)
                time.sleep(0.1)
            print(f"  ✅ {label}: 已发布到 /display_planned_path")
        else:
            goal = ExecuteTrajectory.Goal()
            goal.trajectory = result.solution
            fut = self.exec_action_client.send_goal_async(goal)
            if not self.wait_future(fut, timeout=30.0):
                print(f"  ❌ {label}: ExecuteTrajectory 发送超时")
                return False, None
            gh = fut.result()
            if gh is None or not gh.accepted:
                print(f"  ❌ {label}: ExecuteTrajectory goal 被拒绝")
                return False, None
            rfut = gh.get_result_async()
            if not self.wait_future(rfut, timeout=120.0):
                print(f"  ❌ {label}: ExecuteTrajectory result 超时")
                return False, None
            res = rfut.result()
            if res is None or res.result.error_code.val != 1:
                print(f"  ❌ {label}: ExecuteTrajectory 失败")
                return False, None
            print(f"  ✅ {label}: 执行完成")

        pts = result.solution.joint_trajectory.points
        if pts:
            return True, list(pts[-1].positions)
        return True, None
    def _cartesian_one_step(self, start_joint_state, angle_deg, yaw_deg=0.0,
                            use_yaw_offset=True, max_step=0.005,
                            j4_tol=0.15, plan_only=True, label=""):
        """笛卡尔路径一步：只给终点 waypoint，MoveIt 内部插值；
           j4 加 path_constraint 防绕圈"""
        if start_joint_state is None:
            print(f"  ⚠️ {label}: 起始关节为空"); return False, None

        pose = self.call_fk(start_joint_state)
        if pose is None:
            print(f"  ❌ {label}: FK 失败"); return False, None
        tip_pos = (pose.position.x, pose.position.y, pose.position.z)
        q_start = (pose.orientation.x, pose.orientation.y,
                   pose.orientation.z, pose.orientation.w)
        print(f"\n▶ {label}: 角度 {angle_deg}°, YAW {yaw_deg}°")
        print(f"  起始 tool_tip: ({tip_pos[0]:.4f}, {tip_pos[1]:.4f}, {tip_pos[2]:.4f})")
        print(f"  j4 路径约束: ±{np.degrees(j4_tol):.1f}°")

        # 计算目标姿态
        angle = np.radians(angle_deg)
        if use_yaw_offset:
            horiz = np.array([tip_pos[0], tip_pos[1], 0.0])
            n = np.linalg.norm(horiz)
            if n < 1e-6:
                horiz = np.array([1.0, 0.0, 0.0])
            else:
                horiz = horiz / n
            yaw_rad = np.radians(yaw_deg)
            Rot_z = np.array([
                [np.cos(yaw_rad), -np.sin(yaw_rad), 0],
                [np.sin(yaw_rad),  np.cos(yaw_rad), 0],
                [0,                0,                1]
            ])
            horiz_rot = Rot_z @ horiz
            horiz_rot = horiz_rot / np.linalg.norm(horiz_rot)
            rot_axis = np.cross(horiz_rot, np.array([0, 0, 1.0]))
            rot_axis = rot_axis / np.linalg.norm(rot_axis)
        else:
            rot_axis = np.array([0.0, 1.0, 0.0])

        q_rot = self._quat_from_axis_angle(rot_axis, angle)
        q_end = self._quat_mul(q_rot, q_start)
        print(f"  目标姿态: ({q_end[0]:.4f}, {q_end[1]:.4f}, {q_end[2]:.4f}, {q_end[3]:.4f})")

        # ===== 只放一个 waypoint（终点） =====
        wp = Pose()
        wp.position.x = float(tip_pos[0])
        wp.position.y = float(tip_pos[1])
        wp.position.z = float(tip_pos[2])
        wp.orientation.x = float(q_end[0])
        wp.orientation.y = float(q_end[1])
        wp.orientation.z = float(q_end[2])
        wp.orientation.w = float(q_end[3])

        req = GetCartesianPath.Request()
        req.header.frame_id = 'base_link'
        req.start_state.joint_state.name = ['j1','j2','j3','j4','j5','j6']
        req.start_state.joint_state.position = list(start_joint_state)
        req.group_name = 'arm'
        req.link_name = 'tool_tip'
        req.max_step = max_step
        req.jump_threshold = 0.0
        req.avoid_collisions = False
        req.waypoints = [wp]     # ← 只有 1 个点！

        # ===== 加 j4 路径约束（防止绕圈） =====
        j4_start = start_joint_state[3]
        jc4 = JointConstraint()
        jc4.joint_name = 'j4'
        jc4.position = float(j4_start)
        jc4.tolerance_above = j4_tol
        jc4.tolerance_below = j4_tol
        jc4.weight = 1.0
        req.path_constraints.joint_constraints.append(jc4)

        future = self.cart_client.call_async(req)
        if not self.wait_future(future, timeout=30.0):
            print(f"  ❌ {label}: compute_cartesian_path 超时")
            return False, None
        result = future.result()
        if result is None:
            print(f"  ❌ {label}: 无结果")
            return False, None
        print(f"  fraction: {result.fraction*100:.1f}%, 轨迹点数: {len(result.solution.joint_trajectory.points)}")

        if result.fraction < 0.99:
            print(f"  ⚠️ {label}: 只完成 {result.fraction*100:.1f}%")
            return False, None

        if plan_only:
            display = DisplayTrajectory()
            display.model_id = ''
            display.trajectory_start = result.start_state
            display.trajectory.append(result.solution)
            for _ in range(3):
                self.display_pub.publish(display)
                time.sleep(0.1)
            print(f"  ✅ {label}: 已发布到 /display_planned_path")
        else:
            goal = ExecuteTrajectory.Goal()
            goal.trajectory = result.solution
            fut = self.exec_action_client.send_goal_async(goal)
            if not self.wait_future(fut, timeout=30.0):
                print(f"  ❌ {label}: ExecuteTrajectory 发送超时")
                return False, None
            gh = fut.result()
            if gh is None or not gh.accepted:
                print(f"  ❌ {label}: ExecuteTrajectory goal 被拒绝")
                return False, None
            rfut = gh.get_result_async()
            if not self.wait_future(rfut, timeout=120.0):
                print(f"  ❌ {label}: ExecuteTrajectory result 超时")
                return False, None
            res = rfut.result()
            if res is None or res.result.error_code.val != 1:
                print(f"  ❌ {label}: ExecuteTrajectory 失败")
                return False, None
            print(f"  ✅ {label}: 执行完成")

        pts = result.solution.joint_trajectory.points
        if pts:
            return True, list(pts[-1].positions)
        return True, None
    # ============ 动作发送器 ============
    def _send_goal_constrained(self, pos, quat, desc, plan_only=True, start_joint_state=None,
                  pos_tol=0.01, ori_tol=0.1):
        if pos is None:
            if "接近零位" in desc:
                return self.go_to_near_zero(desc, start_joint_state)
            return self.go_to_zero(desc, start_joint_state)

        px, py, pz = pos
        if quat is not None:
            qx, qy, qz, qw = quat
        else:
            qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0

        goal = MoveGroup.Goal()
        goal.request.group_name = 'arm'
        goal.request.num_planning_attempts = 30
        goal.request.allowed_planning_time = 30.0
        goal.request.max_velocity_scaling_factor = 0.1
        goal.request.max_acceleration_scaling_factor = 0.1

        pc = PositionConstraint()
        pc.header.frame_id = 'base_link'
        pc.link_name = 'tool_tip'
        bv = BoundingVolume()
        sp = SolidPrimitive()
        sp.type = SolidPrimitive.BOX
        sp.dimensions = [pos_tol, pos_tol, pos_tol]
        bv.primitives.append(sp)
        p = Pose()
        p.position.x = px; p.position.y = py; p.position.z = pz
        p.orientation.x = qx; p.orientation.y = qy; p.orientation.z = qz; p.orientation.w = qw
        bv.primitive_poses.append(p)
        pc.constraint_region = bv
        pc.weight = 1.0

        oc = OrientationConstraint()
        oc.header.frame_id = 'base_link'
        oc.link_name = 'tool_tip'
        oc.orientation.x = qx; oc.orientation.y = qy; oc.orientation.z = qz; oc.orientation.w = qw
        oc.absolute_x_axis_tolerance = ori_tol
        oc.absolute_y_axis_tolerance = ori_tol
        oc.absolute_z_axis_tolerance = ori_tol
        oc.weight = 1.0

        c = Constraints()
        c.position_constraints.append(pc)
        c.orientation_constraints.append(oc)
        goal.request.goal_constraints.append(c)

        if start_joint_state is not None:
            rs = RobotState()
            rs.joint_state.name = ['j1','j2','j3','j4','j5','j6']
            rs.joint_state.position = [float(v) for v in start_joint_state]
            goal.request.start_state = rs
        goal.planning_options.plan_only = plan_only

        fut = self.move_action_client.send_goal_async(goal)
        if not self.wait_future(fut, timeout=30.0):
            print(f"❌ {desc} 发送 goal 超时"); return False, None
        gh = fut.result()
        if gh is None or not gh.accepted:
            print(f"❌ {desc} goal 被拒绝"); return False, None
        rfut = gh.get_result_async()
        if not self.wait_future(rfut, timeout=60.0):
            print(f"❌ {desc} 等待 result 超时"); return False, None
        res = rfut.result()
        if res is None or res.result.error_code.val != 1:
            print(f"❌ {desc} 失败 err={res.result.error_code.val if res else None}")
            return False, None
        print(f"✅ {desc} 规划成功")
        try:
            pts = res.result.planned_trajectory.joint_trajectory.points
            if pts:
                return True, list(pts[-1].positions)
        except Exception:
            pass
        return True, None
    def send_goal(self, pos, quat, desc, plan_only=True, start_joint_state=None,
                  pos_tol=0.01, ori_tol=0.1, max_seeds=10):
        """位置+姿态目标：多种子求IK，选关节变化最小的解，用关节约束发送"""
        if pos is None:
            if "接近零位" in desc:
                return self.go_to_near_zero(desc, start_joint_state)
            return self.go_to_zero(desc, start_joint_state)

        px, py, pz = pos
        if quat is None:
            qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0
        else:
            qx, qy, qz, qw = quat

        # 没有起点时退回约束发送
        # 没有起点时，从机器人当前实际关节状态取
        if start_joint_state is None:
            if (self.latest_joint_state is not None
                    and len(self.latest_joint_state.position) >= 6):
                start_joint_state = list(self.latest_joint_state.position[:6])
                print(f"  {desc}: 使用当前关节状态作为起点")
            else:
                print(f"  {desc}: 无起点且无 joint_states，退回约束发送")
                return self._send_goal_constrained(pos, quat, desc, plan_only,
                                                    None, pos_tol, ori_tol)

        # 生成多种子（起点 + 扰动）
        random.seed(42)
        seeds = [list(start_joint_state)]
        for _ in range(max_seeds - 1):
            s = [start_joint_state[i] + random.uniform(-0.5, 0.5) for i in range(6)]
            s[1] = max(0.0, min(1.5708, s[1]))       # j2: 0~90°
            s[4] = max(-3.1416, min(0.5236, s[4]))   # j5: -180~30°
            seeds.append(s)

        # 对每个种子求 IK，收集所有合法解
        candidates = []
        for seed in seeds:
            q_ik = self.solve_ik((px, py, pz), (qx, qy, qz, qw), seed=seed)
            if q_ik is None:
                continue
            if q_ik[1] < 0.0 or q_ik[1] > 1.5708:
                continue
            if q_ik[4] < -3.1416 or q_ik[4] > 0.5236:
                continue
            candidates.append(q_ik)

        if not candidates:
            print(f"⚠️ {desc}: IK 全部失败，退回位置+姿态约束发送")
            return self._send_goal_constrained(pos, quat, desc, plan_only,
                                                start_joint_state, pos_tol, ori_tol)

        # 最短角差（处理连续关节 j6）
        def ang_diff_abs(a, b):
            d = a - b
            while d > np.pi:  d -= 2 * np.pi
            while d < -np.pi: d += 2 * np.pi
            return abs(d)

        def score(q):
            s = 0.0
            for i in range(6):
                if i == 5:  # j6 连续关节，用最短角差
                    s += ang_diff_abs(q[i], start_joint_state[i]) * 0.5
                else:
                    s += abs(q[i] - start_joint_state[i])
            return s

        best_q = min(candidates, key=score)

        # 打印关节变化
        deltas = []
        for i in range(6):
            d = best_q[i] - start_joint_state[i]
            if i == 5:
                while d > np.pi:  d -= 2 * np.pi
                while d < -np.pi: d += 2 * np.pi
            deltas.append(np.degrees(d))
        print(f"  {desc}: 选中 {len(candidates)}/{len(seeds)} 个IK解，关节变化 {[f'{d:+.1f}°' for d in deltas]}")

        # 用关节约束发送
        return self.send_goal_joint(best_q, desc, plan_only=plan_only,
                                     start_joint_state=start_joint_state)

    def send_goal_joint(self, target_joint, desc, plan_only=True, start_joint_state=None):
        names = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
        jcs = []
        for n, v in zip(names, target_joint):
            jc = JointConstraint()
            jc.joint_name = n
            jc.position = float(v)
            jc.tolerance_above = 0.002
            jc.tolerance_below = 0.002
            jc.weight = 1.0
            jcs.append(jc)
        ok, angles = self.send_move_goal(jcs, start_joint_state=start_joint_state, plan_only=plan_only)
        if ok:
            print(f"✅ {desc} 规划成功")
            return True, angles if angles else list(target_joint)
        print(f"❌ {desc} 规划失败")
        return False, None

    def go_to_zero(self, desc, start_joint_state=None):
        print(f"\n执行: {desc}")
        names = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
        tols = [0.02, 0.02, 0.02, 0.02, 0.02, 0.05]
        jcs = []
        for n, tol in zip(names, tols):
            jc = JointConstraint()
            jc.joint_name = n
            jc.position = 0.0
            jc.tolerance_above = tol
            jc.tolerance_below = tol
            jc.weight = 1.0
            jcs.append(jc)
        ok, angles = self.send_move_goal(jcs, start_joint_state=start_joint_state, plan_only=True)
        if ok:
            print(f"✅ {desc} 规划成功")
            return True, angles if angles else [0.0]*6
        print(f"❌ {desc} 规划失败")
        return False, None

    def go_to_near_zero(self, desc, start_joint_state=None):
        print(f"\n执行: {desc}")
        names = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
        targets = [0.15]*6
        tols = [0.05, 0.05, 0.05, 0.05, 0.05, 0.1]
        jcs = []
        for n, v, tol in zip(names, targets, tols):
            jc = JointConstraint()
            jc.joint_name = n
            jc.position = v
            jc.tolerance_above = tol
            jc.tolerance_below = tol
            jc.weight = 1.0
            jcs.append(jc)
        ok, angles = self.send_move_goal(jcs, start_joint_state=start_joint_state, plan_only=True)
        if ok:
            print(f"✅ {desc} 规划成功")
            return True, angles if angles else targets
        print(f"❌ {desc} 规划失败")
        return False, None

    # ============ 动作序列 ============
    def plan_sequence_from_base(self, base_pos):
        return [
            ((0, 0, 0),      (0, 0, 0),   "1. 移动到视觉点 A"),
            ((0, 0, -1.0),   (0, 0, 0),   "2. 垂直向下 1m"),
            ((0, 0, -1.0),   (0, -10, 0), "3. 姿态倾斜 10°"),
            ((0, 0, -1.0),   (0, 0, 0),   "4. 姿态恢复（回到倾斜前）"),
            ((0, 0, 0),      (0, 0, 0),   "5. 竖直提升 1m"),
            ((0, -0.4, 0),   (0, 0, 0),   "6. 移动到 B (左侧0.4m)"),
            ((0, -0.4, 0),   None,        "7. 躺平指向基座原点"),
            (None,           None,        "8. 接近零位（过渡点）"),
            (None,           None,        "9. 回归零位"),
        ]

    def _handle_lay_down(self, last_joint_state, plan_only):
        """躺平动作：分步笛卡尔，每步选 j4 最小变化，避免绕圈"""
        if last_joint_state is None:
            print("  ⚠️ 缺少起始关节"); return False, None
        return self.plan_stepwise_cartesian_j4_soft(
            last_joint_state,
            angle_deg=LAY_DOWN_ANGLE_DEG,
            yaw_deg=LAY_DOWN_YAW_DEG,
            use_yaw_offset=True,
            num_waypoints=LAY_DOWN_NUM_WAYPOINTS,
            j4_tol=0.5,                   # ±28.6°（每步最多 j4 转这么多）
            plan_only=plan_only,
            label="躺平")
    def _handle_tilt(self, last_joint_state, plan_only, pos, euler):
        """倾斜10°：笛卡尔路径一步，j4 路径约束 ±8.6°"""
        if last_joint_state is None:
            print("  ⚠️ 缺少起始关节"); return False, None
        return self._cartesian_one_step(
            last_joint_state,
            angle_deg=TILT_ANGLE_DEG,
            yaw_deg=0.0,
            use_yaw_offset=True,
            j4_tol=0.15,                     # ±8.6°
            plan_only=plan_only,
            label="倾斜10°(笛卡尔一步)")

    def _handle_untilt(self, last_joint_state, plan_only, pos, euler):
        """恢复：笛卡尔路径一步，j4 路径约束"""
        if last_joint_state is None:
            print("  ⚠️ 缺少起始关节"); return False, None
        return self._cartesian_one_step(
            last_joint_state,
            angle_deg=-TILT_ANGLE_DEG,
            yaw_deg=0.0,
            use_yaw_offset=True,
            j4_tol=0.15,
            plan_only=plan_only,
            label="恢复(笛卡尔一步)")

    def run_sequence(self, base_pos):
        sequence = self.plan_sequence_from_base(base_pos)
        print("\n" + "=" * 60)
        print(f"基于视觉点 ({base_pos[0]:.3f}, {base_pos[1]:.3f}, {base_pos[2]:.3f}) m 开始序列规划")
        print("=" * 60)

        # ===== 询问倾斜动作实现方式 =====
        

        last_joint_state = None
        n_actions = len(sequence)

        for i, (offset, euler, desc) in enumerate(sequence):
            if offset is None:
                pos = None
            else:
                pos = (base_pos[0] + offset[0], base_pos[1] + offset[1], base_pos[2] + offset[2])

            if "躺平" in desc:
                success, angles = self._handle_lay_down(last_joint_state, plan_only=True)
            elif "姿态倾斜" in desc:
                success, angles = self._handle_tilt(last_joint_state, plan_only=True,
                                                     pos=pos, euler=euler)
            elif "姿态恢复" in desc:
                success, angles = self._handle_untilt(last_joint_state, plan_only=True,
                                                       pos=pos, euler=euler)
            elif "接近零位" in desc:
                success, angles = self.go_to_near_zero(desc, start_joint_state=last_joint_state)
            elif "回归零位" in desc:
                success, angles = self.go_to_zero(desc, start_joint_state=last_joint_state)
            else:
                quat = None if euler is None else self.euler_to_quat(euler[0], euler[1], euler[2])
                success, angles = self.send_goal(pos, quat, desc, plan_only=True,
                                                 start_joint_state=last_joint_state)

            if not success:
                print(f"序列在动作 {i+1} 停止")
                return False

            if angles:
                print(f"\n📐 {desc} 最终关节角度：")
                for name, val in zip(['j1','j2','j3','j4','j5','j6'], angles):
                    print(f"  {name}: {val:.6f} rad ({np.degrees(val):.2f}°)")
                last_joint_state = angles
            else:
                print(f"⚠️ 未解析出关节角度")

            if i == n_actions - 1:
                print("\n所有动作规划完成！")
                break
            while True:
                ans = input(f"\n继续下一个动作？ (y/n/q): ").strip().lower()
                if ans == 'y':
                    break
                elif ans == 'n':
                    print("用户停止序列"); return False
                elif ans == 'q':
                    print("退出程序"); return False
                else:
                    print("请输入 'y' 继续，'n' 停止，'q' 退出")

        print("\n" + "=" * 60)
        ans = input("是否生成连续轨迹动画（机器人不动）？(y/n): ").strip().lower()
        if ans == 'y':
            print("\n▶ 开始连续规划全部动作（机器人不动）...")
            self.execute_continuous(base_pos)
        else:
            print("已取消连续规划")
        return True

    def execute_continuous(self, base_pos):
        sequence = self.plan_sequence_from_base(base_pos)
        n_actions = len(sequence)

        print("\n" + "=" * 60)
        print("▶ 连续规划（倾斜方式：笛卡尔路径）")
        print("=" * 60)

        last_joint_state = None
        for i, (offset, euler, desc) in enumerate(sequence):
            if offset is None:
                pos = None
            else:
                pos = (base_pos[0] + offset[0], base_pos[1] + offset[1], base_pos[2] + offset[2])
            print(f"\n▶ 规划动作 {i+1}/{n_actions}: {desc}")

            if "躺平" in desc:
                success, angles = self._handle_lay_down(last_joint_state, plan_only=True)
            elif "姿态倾斜" in desc:
                success, angles = self._handle_tilt(last_joint_state, plan_only=True,
                                                     pos=pos, euler=euler)
            elif "姿态恢复" in desc:
                success, angles = self._handle_untilt(last_joint_state, plan_only=True,
                                                       pos=pos, euler=euler)
            elif "接近零位" in desc:
                success, angles = self.go_to_near_zero(desc, start_joint_state=last_joint_state)
            elif "回归零位" in desc:
                success, angles = self.go_to_zero(desc, start_joint_state=last_joint_state)
            else:
                quat = None if euler is None else self.euler_to_quat(euler[0], euler[1], euler[2])
                success, angles = self.send_goal(pos, quat, desc, plan_only=True,
                                                 start_joint_state=last_joint_state)
            if not success:
                print(f"❌ 动作 {i+1} 规划失败，停止")
                return False
            if angles:
                last_joint_state = angles
                print(f"✅ {desc} 规划完成")
            time.sleep(2.0 if i < n_actions - 1 else 3.0)

        print("\n" + "=" * 60)
        print("✅ 全部动作连续规划完成！")
        print("=" * 60)

        try:
            ans = input("\n是否实际执行以上全部动作？(y/n): ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            return False
        if ans != 'y':
            print("已取消实际执行")
            return True

        print("\n" + "=" * 60)
        print("▶ 实际执行（机器人将运动））——仅第 1 个动作【测试模式】")
        print("=" * 60)

        last_joint_state = None
        for i, (offset, euler, desc) in enumerate(sequence[:1]):
            if offset is None:
                pos = None
            else:
                pos = (base_pos[0] + offset[0], base_pos[1] + offset[1], base_pos[2] + offset[2])
            print(f"\n▶ 执行动作 {i+1}/{n_actions}: {desc}")

            if "躺平" in desc:
                success, angles = self._handle_lay_down(last_joint_state, plan_only=False)
            elif "姿态倾斜" in desc:
                success, angles = self._handle_tilt(last_joint_state, plan_only=False,
                                                     pos=pos, euler=euler)
            elif "姿态恢复" in desc:
                success, angles = self._handle_untilt(last_joint_state, plan_only=False,
                                                       pos=pos, euler=euler)
            elif "接近零位" in desc:
                success, angles = self.go_to_near_zero(desc, start_joint_state=last_joint_state)
            elif "回归零位" in desc:
                success, angles = self.go_to_zero(desc, start_joint_state=last_joint_state)
            else:
                quat = None if euler is None else self.euler_to_quat(euler[0], euler[1], euler[2])
                success, angles = self.send_goal(pos, quat, desc, plan_only=False,
                                                 start_joint_state=last_joint_state)
            if not success:
                print(f"❌ 动作 {i+1} 执行失败")
                return False
            if angles:
                last_joint_state = angles
            print(f"✅ {desc} 执行完成")
            time.sleep(1.0)

        print("\n" + "=" * 60)
        print("✅ 全部动作实际执行完成！,diyige")
        print("=" * 60)
        return True

    def on_annotation_complete(self, object_points_cam):
        self.get_logger().info("=" * 60)
        self.get_logger().info("📐 标注完成，开始处理目标点...")
        if object_points_cam is None or len(object_points_cam) < 8:
            self.get_logger().error("无效的标注点"); return
        top_points = object_points_cam[4:8]
        center_cam = np.mean(top_points, axis=0)
        self.get_logger().info(f"视觉中心（相机坐标系）: ({center_cam[0]:.1f}, {center_cam[1]:.1f}, {center_cam[2]:.1f}) mm")
        base_pos = self.cam_to_base(center_cam)
        if base_pos is None:
            self.get_logger().error("无法转换到基座标"); return
        self.get_logger().info(f"基座标位置: ({base_pos[0]:.3f}, {base_pos[1]:.3f}, {base_pos[2]:.3f}) m")
        self.run_sequence(base_pos)
        self.get_logger().info("序列规划完成，关闭节点")
        rclpy.shutdown()

    def check_thread_status(self):
        if not self.annotation_thread.is_alive():
            if hasattr(self.annotator, 'result_data') and self.annotator.result_data:
                object_points = np.array(self.annotator.result_data['object_points'])
                self.on_annotation_complete(object_points)
            else:
                self.get_logger().info("标注线程已完成，但未获取到数据")
                self.destroy_node()
                rclpy.shutdown()

    def destroy_node(self):
        try:
            self.worker_executor.shutdown()
        except Exception:
            pass
        if hasattr(self, 'cap') and self.cap.isOpened():
            self.cap.release()
        super().destroy_node()


# ===== ManualAnnotator 类（保持不变） =====
class ManualAnnotator:
    def __init__(self, output_file="annotations.json",
                 object_width=0.27, object_length=0.42, object_height=0.23,
                 logger=None):
        self.logger = logger
        self.result_data = None
        self.output_file = os.path.expanduser(output_file)
        self.width_mm = object_width * 1000
        self.length_mm = object_length * 1000
        self.height_mm = object_height * 1000
        self.obj_points_3d = np.array([
            [-self.width_mm/2, -self.length_mm/2, 0],
            [ self.width_mm/2, -self.length_mm/2, 0],
            [ self.width_mm/2,  self.length_mm/2, 0],
            [-self.width_mm/2,  self.length_mm/2, 0],
            [-self.width_mm/2, -self.length_mm/2, self.height_mm],
            [ self.width_mm/2, -self.length_mm/2, self.height_mm],
            [ self.width_mm/2,  self.length_mm/2, self.height_mm],
            [-self.width_mm/2,  self.length_mm/2, self.height_mm]
        ], dtype=np.float32)
        self.points = []
        self.window_name = "Annotate Cuboid (Top 4 -> Bottom 3)"
        self.current_image = None
        self.mouse_x, self.mouse_y = -1, -1
        self.logger.info(f"物体尺寸: 宽={object_width*1000:.0f}mm, 长={object_length*1000:.0f}mm, 高={object_height*1000:.0f}mm")

    def mouse_callback(self, event, x, y, flags, param):
        self.mouse_x, self.mouse_y = x, y
        if event == cv2.EVENT_LBUTTONDOWN:
            if len(self.points) < 7:
                self.points.append((x, y))
                self.logger.info(f"标注点 {len(self.points)}: ({x}, {y})")
                self.draw_annotations()
        elif event == cv2.EVENT_RBUTTONDOWN:
            if len(self.points) > 0:
                removed = self.points.pop()
                self.logger.info(f"撤销点: ({removed[0]}, {removed[1]})")
                self.draw_annotations()
        elif event == cv2.EVENT_MOUSEMOVE:
            if len(self.points) > 0:
                self.draw_annotations()

    def draw_annotations(self):
        if self.current_image is None:
            return
        img = self.current_image.copy()
        for i, (x, y) in enumerate(self.points):
            color = (0, 0, 255) if i < 4 else (255, 0, 0)
            cv2.circle(img, (x, y), 5, color, -1)
            cv2.putText(img, str(i+1), (x+10, y-10), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,255,0), 2)
        if len(self.points) >= 4:
            for i in range(4):
                cv2.line(img, self.points[i], self.points[(i+1)%4], (0,255,0), 2)
        if self.mouse_x > 0 and self.mouse_y > 0:
            x, y = self.mouse_x, self.mouse_y
            hs = 40
            x1, x2 = max(0, x-hs), min(img.shape[1], x+hs)
            y1, y2 = max(0, y-hs), min(img.shape[0], y+hs)
            if x2 > x1 and y2 > y1:
                zoom = img[y1:y2, x1:x2]
                if zoom.size > 0:
                    zoom = cv2.resize(zoom, (200, 200), interpolation=cv2.INTER_CUBIC)
                    h, w = img.shape[:2]
                    if w > 250 and h > 250:
                        img[50:250, w-250:w-50] = zoom
                        cv2.line(zoom, (80, 100), (120, 100), (0, 255, 0), 1)
                        cv2.line(zoom, (100, 80), (100, 120), (0, 255, 0), 1)
        cv2.imshow(self.window_name, img)

    def calculate_ground_points(self, camera_matrix, dist_coeffs):
        if len(self.points) != 7:
            return None
        img_top = np.array(self.points[:4], dtype=np.float32).reshape(-1,2)
        img_bottom_visible = np.array(self.points[4:7], dtype=np.float32).reshape(-1,2)
        obj_top = self.obj_points_3d[4:8]
        obj_bottom_visible = self.obj_points_3d[[0,1,3]]
        obj_points = np.vstack((obj_top, obj_bottom_visible))
        img_points = np.vstack((img_top, img_bottom_visible))
        success, rvec, tvec = cv2.solvePnP(
            obj_points, img_points, camera_matrix, dist_coeffs,
            flags=cv2.SOLVEPNP_ITERATIVE)
        if not success:
            return None
        obj_bottom = self.obj_points_3d[:4]
        proj_bottom, _ = cv2.projectPoints(obj_bottom, rvec, tvec, camera_matrix, dist_coeffs)
        return proj_bottom.reshape(-1,2), rvec, tvec

    def save_annotations(self, camera_matrix, dist_coeffs):
        if len(self.points) != 7:
            self.logger.error("需要标注7个点！"); return False
        result = self.calculate_ground_points(camera_matrix, dist_coeffs)
        if result is None:
            return False
        img_bottom, rvec, tvec = result
        img_points = np.vstack((img_bottom, np.array(self.points[:4], dtype=np.float32)))
        R, _ = cv2.Rodrigues(rvec)
        obj_transformed = np.dot(R, self.obj_points_3d.T).T + tvec.T
        reprojected, _ = cv2.projectPoints(self.obj_points_3d, rvec, tvec, camera_matrix, dist_coeffs)
        reprojected = reprojected.reshape(-1, 2)
        all_img_pts = np.vstack((img_bottom, np.array(self.points[:4], dtype=np.float32)))
        errors = np.linalg.norm(all_img_pts - reprojected, axis=1)
        self.logger.info(f"重投影误差: {np.mean(errors):.2f} 像素")
        self.result_data = {
            'object_points': obj_transformed.tolist(),
            'image_points': img_points.tolist(),
            'rvec': rvec.tolist(), 'tvec': tvec.tolist()
        }
        with open(self.output_file, 'w') as f:
            json.dump(self.result_data, f, indent=4)
        self.logger.info(f"标注结果已保存至 {self.output_file}")
        return True

    def run(self, cap, camera_matrix, dist_coeffs):
        cv2.namedWindow(self.window_name)
        cv2.setMouseCallback(self.window_name, self.mouse_callback)
        self.logger.info("1-4: 顶面四角；5-7: 底面三个可见角点")
        self.logger.info("按 's' 保存，按 'q' 退出，按 'r' 重置")
        sharpen_kernel = np.array([[0,-1,0],[-1,5,-1],[0,-1,0]], dtype=np.float32)
        while True:
            ret, frame = cap.read()
            if not ret:
                self.logger.warn("摄像头读取失败"); continue
            sharpened = cv2.filter2D(frame, -1, sharpen_kernel)
            self.current_image = sharpened
            if len(self.points) == 0:
                cv2.imshow(self.window_name, sharpened)
            else:
                self.draw_annotations()
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            elif key == ord('s'):
                if self.save_annotations(camera_matrix, dist_coeffs):
                    self.logger.info("标注成功...")
                    break
            elif key == ord('r'):
                self.points = []
                self.logger.info("已重置所有标注点")
                self.draw_annotations()
        cv2.destroyAllWindows()
        return True


def main(args=None):
    rclpy.init(args=args)
    try:
        node = CuboidAnnotatorROS()
        rclpy.spin(node)
        node.destroy_node()
        rclpy.shutdown()
    except Exception as e:
        print(f"节点运行时发生错误: {str(e)}")
        sys.exit(1)


if __name__ == '__main__':
    main()
