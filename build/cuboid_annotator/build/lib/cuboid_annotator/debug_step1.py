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


class DebugStep1(Node):
    def __init__(self):
        super().__init__('debug_step1')

        # ===== 参数 =====
        self.declare_parameter('camera_id', 0)
        self.declare_parameter('object_width', 0.43)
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
        self.worker_node = rclpy.create_node('debug_worker')
        self.worker_executor = SingleThreadedExecutor()
        self.worker_executor.add_node(self.worker_node)
        self.worker_thread = threading.Thread(target=self.worker_executor.spin, daemon=True)
        self.worker_thread.start()

        self.ik_client = self.worker_node.create_client(GetPositionIK, '/compute_ik')
        self.fk_client = self.worker_node.create_client(GetPositionFK, '/compute_fk')
        self.move_action_client = ActionClient(self.worker_node, MoveGroup, '/move_action')
        self.exec_action_client = ActionClient(self.worker_node, ExecuteTrajectory, '/execute_trajectory')

        self.get_logger().info("等待服务/action...")
        self.ik_client.wait_for_service(timeout_sec=10.0)
        self.fk_client.wait_for_service(timeout_sec=10.0)
        self.move_action_client.wait_for_server(timeout_sec=10.0)
        self.exec_action_client.wait_for_server(timeout_sec=10.0)
        self.get_logger().info("✅ 服务/action 就绪")

        # ===== 发布者 =====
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
        self.get_logger().info("✅ DebugStep1 已启动（只做第 1 个动作）")
        self.get_logger().info("=" * 60)

    # ============ 基础工具函数（保留必要部分） ============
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

    def solve_ik(self, pos, quat, seed=None):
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

    def _send_goal_constrained(self, pos, quat, desc, plan_only=True, start_joint_state=None,
                               pos_tol=0.01, ori_tol=0.1):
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
        """位置+姿态目标：多种子求IK，选关节变化最小的解"""
        px, py, pz = pos
        if quat is None:
            qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0
        else:
            qx, qy, qz, qw = quat

        if start_joint_state is None:
            if (self.latest_joint_state is not None
                    and len(self.latest_joint_state.position) >= 6):
                start_joint_state = list(self.latest_joint_state.position[:6])
                print(f"  {desc}: 使用当前关节状态作为起点")
            else:
                print(f"  {desc}: 无起点且无 joint_states，退回约束发送")
                return self._send_goal_constrained(pos, quat, desc, plan_only,
                                                    None, pos_tol, ori_tol)

        random.seed(42)
        seeds = [list(start_joint_state)]
        for _ in range(max_seeds - 1):
            s = [start_joint_state[i] + random.uniform(-0.5, 0.5) for i in range(6)]
            s[1] = max(0.0, min(1.5708, s[1]))
            s[4] = max(-3.1416, min(0.5236, s[4]))
            seeds.append(s)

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

        def ang_diff_abs(a, b):
            d = a - b
            while d > np.pi:  d -= 2 * np.pi
            while d < -np.pi: d += 2 * np.pi
            return abs(d)

        def score(q):
            s = 0.0
            for i in range(6):
                if i == 5:
                    s += ang_diff_abs(q[i], start_joint_state[i]) * 0.5
                else:
                    s += abs(q[i] - start_joint_state[i])
            return s

        best_q = min(candidates, key=score)

        deltas = []
        for i in range(6):
            d = best_q[i] - start_joint_state[i]
            if i == 5:
                while d > np.pi:  d -= 2 * np.pi
                while d < -np.pi: d += 2 * np.pi
            deltas.append(np.degrees(d))
        print(f"  {desc}: 选中 {len(candidates)}/{len(seeds)} 个IK解，关节变化 {[f'{d:+.1f}°' for d in deltas]}")

        return self.send_goal_joint(best_q, desc, plan_only=plan_only,
                                     start_joint_state=start_joint_state)

    # ============ 主流程：只做第一步 ============
    def run_single_step(self, base_pos):
        print("\n" + "=" * 60)
        print(f"调试模式：仅执行第 1 个动作")
        print(f"视觉点 base_pos: ({base_pos[0]:.3f}, {base_pos[1]:.3f}, {base_pos[2]:.3f}) m")
        print("=" * 60)

        # 动作 1：移动到视觉点 A（位置 = base_pos，姿态 = 0）
        pos = base_pos
        quat = self.euler_to_quat(0, 0, 0)
        desc = "1. 移动到视觉点 A"

        # 起点用当前关节状态
        start_joint_state = None
        if (self.latest_joint_state is not None
                and len(self.latest_joint_state.position) >= 6):
            start_joint_state = list(self.latest_joint_state.position[:6])
            print(f"当前关节状态: {[f'{np.degrees(v):+.1f}°' for v in start_joint_state]}")
        else:
            print("⚠️ 未获取到关节状态，起点将用零位")
            start_joint_state = [0.0]*6

        # ===== 规划 =====
        print(f"\n▶ [阶段1] 规划 {desc}")
        ok, angles = self.send_goal(pos, quat, desc, plan_only=True,
                                     start_joint_state=start_joint_state)
        if not ok:
            print("❌ 规划失败，退出")
            return False

        if angles:
            print(f"\n📐 规划终点关节角度：")
            for name, val in zip(['j1','j2','j3','j4','j5','j6'], angles):
                print(f"  {name}: {val:.6f} rad ({np.degrees(val):.2f}°)")

        # ===== 询问是否执行 =====
        print("\n" + "=" * 60)
        try:
            ans = input("是否实际执行此动作？(y/n): ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            ans = 'n'

        if ans != 'y':
            print("⏸️ 已取消执行，仅保留规划结果。")
            return True

        # ===== 执行 =====
        print(f"\n▶ [阶段2] 执行 {desc}")
        ok, angles2 = self.send_goal(pos, quat, desc, plan_only=False,
                                      start_joint_state=start_joint_state)
        if not ok:
            print("❌ 执行失败")
            return False

        print(f"\n✅ {desc} 执行完成")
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
        self.run_single_step(base_pos)
        self.get_logger().info("调试完成，关闭节点")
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
# ===== ManualAnnotator 类（4 点顶面 + 已知高度反推底面） =====
class ManualAnnotator:
    def __init__(self, output_file="annotations.json",
                 object_width=0.27, object_length=0.43, object_height=0.23,
                 logger=None):
        self.logger = logger
        self.result_data = None
        self.output_file = os.path.expanduser(output_file)
        self.width_mm = object_width * 1000
        self.length_mm = object_length * 1000
        self.height_mm = object_height * 1000

        # 兼容旧接口，实际 PnP 用局部构造的 obj_top/obj_bottom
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
        self.window_name = "Annotate Cuboid (Top 4 only)"
        self.current_image = None
        self.mouse_x, self.mouse_y = -1, -1

        # 运行期注入
        self.camera_matrix = None
        self.dist_coeffs = None
        self._last_pose = None

        self.logger.info(
            f"物体尺寸: 宽={object_width*1000:.0f}mm, "
            f"长={object_length*1000:.0f}mm, "
            f"高={object_height*1000:.0f}mm")

    # ---------- 亚像素吸附 ----------
    def refine_click(self, x, y, win=15, max_shift=10):
        """点击后自动吸附到最近的角点（亚像素）"""
        if self.current_image is None:
            return (x, y)
        gray = cv2.cvtColor(self.current_image, cv2.COLOR_BGR2GRAY)
        x1, x2 = max(0, x - win), min(gray.shape[1], x + win)
        y1, y2 = max(0, y - win), min(gray.shape[0], y + win)
        roi = gray[y1:y2, x1:x2]
        if roi.size == 0:
            return (x, y)
        corners = cv2.goodFeaturesToTrack(
            roi, maxCorners=1, qualityLevel=0.01,
            minDistance=5, blockSize=5)
        if corners is None:
            return (x, y)
        corners = cv2.cornerSubPix(
            roi, corners, (5, 5), (-1, -1),
            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
        cx, cy = corners[0].ravel()
        fx, fy = x1 + cx, y1 + cy
        if np.hypot(fx - x, fy - y) > max_shift:
            return (x, y)
        return (int(round(fx)), int(round(fy)))

    # ---------- 鼠标回调 ----------
    def mouse_callback(self, event, x, y, flags, param):
        self.mouse_x, self.mouse_y = x, y
        if event == cv2.EVENT_LBUTTONDOWN:
            if len(self.points) < 4:
                rx, ry = self.refine_click(x, y)
                self.points.append((rx, ry))
                self.logger.info(f"标注点 {len(self.points)}: ({rx}, {ry})")
                self._last_pose = None
                self.draw_annotations()
        elif event == cv2.EVENT_RBUTTONDOWN:
            if len(self.points) > 0:
                removed = self.points.pop()
                self.logger.info(f"撤销点: ({removed[0]}, {removed[1]})")
                self._last_pose = None
                self.draw_annotations()
        elif event == cv2.EVENT_MOUSEMOVE:
            if len(self.points) > 0:
                self.draw_annotations()

    # ---------- PnP + 反推底面 ----------
    def compute_pose(self):
        """
        用顶面 4 点做 IPPE PnP，返回：
          R, t, top_cam, bottom_cam, reproj_top, reproj_bottom, errors
        坐标系：以顶面中心为原点，顶面 z=0，底面 z=-h
        """
        if len(self.points) != 4 or self.camera_matrix is None:
            return None

        img_top = np.array(self.points, dtype=np.float32).reshape(-1, 2)
        w, l, h = self.width_mm, self.length_mm, self.height_mm

        # 顶面 4 点（顶面坐标系，z=0）
        obj_top = np.array([
            [-w/2, -l/2, 0],
            [ w/2, -l/2, 0],
            [ w/2,  l/2, 0],
            [-w/2,  l/2, 0],
        ], dtype=np.float32)

        # IPPE：共面 4 点专用
        ok, rvec, tvec = cv2.solvePnP(
            obj_top, img_top, self.camera_matrix, self.dist_coeffs,
            flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            return None
        rvec, tvec = cv2.solvePnPRefineLM(
            obj_top, img_top, self.camera_matrix, self.dist_coeffs,
            rvec, tvec)
        R, _ = cv2.Rodrigues(rvec)

        # 顶面 4 点在相机坐标系
        top_cam = (R @ obj_top.T).T + tvec.ravel()

        # 底面 4 点（顶面坐标系下 z=-h），反推相机坐标
        obj_bottom = np.array([
            [-w/2, -l/2, -h],
            [ w/2, -l/2, -h],
            [ w/2,  l/2, -h],
            [-w/2,  l/2, -h],
        ], dtype=np.float32)
        bottom_cam = (R @ obj_bottom.T).T + tvec.ravel()

        # 重投影误差（只对顶面 4 点）
        reproj_top, _ = cv2.projectPoints(
            obj_top, rvec, tvec, self.camera_matrix, self.dist_coeffs)
        reproj_top = reproj_top.reshape(-1, 2)
        errors = np.linalg.norm(img_top - reproj_top, axis=1)

        # 反推底面的重投影（用于可视化）
        reproj_bottom, _ = cv2.projectPoints(
            obj_bottom, rvec, tvec, self.camera_matrix, self.dist_coeffs)
        reproj_bottom = reproj_bottom.reshape(-1, 2)

        return {
            'rvec': rvec, 'tvec': tvec, 'R': R,
            'obj_top': obj_top, 'obj_bottom': obj_bottom,
            'top_cam': top_cam, 'bottom_cam': bottom_cam,
            'reproj_top': reproj_top, 'reproj_bottom': reproj_bottom,
            'errors': errors,
        }

    # ---------- 绘制 ----------
    def draw_annotations(self):
        if self.current_image is None:
            return
        img = self.current_image.copy()

        # 已点击的点
        for i, (x, y) in enumerate(self.points):
            cv2.circle(img, (x, y), 5, (0, 0, 255), -1)
            cv2.putText(img, str(i + 1), (x + 10, y - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

        # 连线
        if len(self.points) >= 2:
            pts = np.array(self.points, dtype=np.int32)
            if len(pts) == 4:
                cv2.polylines(img, [pts], True, (0, 255, 0), 2)
            else:
                cv2.polylines(img, [pts], False, (0, 255, 0), 2)

        # 4 点齐了：PnP + 反推底面 + 误差
        if len(self.points) == 4:
            if self._last_pose is None:
                self._last_pose = self.compute_pose()
            pose = self._last_pose
            if pose is not None:
                # 反推底面四边形（蓝色）
                rb = pose['reproj_bottom']
                for i in range(4):
                    p1 = (int(rb[i][0]), int(rb[i][1]))
                    p2 = (int(rb[(i + 1) % 4][0]), int(rb[(i + 1) % 4][1]))
                    cv2.line(img, p1, p2, (255, 100, 0), 2, cv2.LINE_AA)
                for (x, y) in rb:
                    cv2.drawMarker(img, (int(x), int(y)), (255, 100, 0),
                                   cv2.MARKER_TILTED_CROSS, 15, 2)

                # 顶面重投影（黄色）
                for (x, y), err in zip(pose['reproj_top'], pose['errors']):
                    cv2.circle(img, (int(x), int(y)), 4, (0, 255, 255), -1)
                    cv2.putText(img, f"{err:.1f}",
                                (int(x) + 8, int(y) + 22),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                                (0, 255, 255), 1)

                mean_err = float(pose['errors'].mean())
                max_err = float(pose['errors'].max())
                color = (0, 255, 0) if max_err < 3.0 else (0, 0, 255)
                cv2.putText(img,
                            f"Reproj mean={mean_err:.2f}px  max={max_err:.2f}px",
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                            color, 2)

        # 放大镜
        if self.mouse_x > 0 and self.mouse_y > 0:
            x, y = self.mouse_x, self.mouse_y
            hs = 40
            x1, x2 = max(0, x - hs), min(img.shape[1], x + hs)
            y1, y2 = max(0, y - hs), min(img.shape[0], y + hs)
            if x2 > x1 and y2 > y1:
                zoom = img[y1:y2, x1:x2].copy()
                if zoom.size > 0:
                    zoom = cv2.resize(zoom, (200, 200),
                                      interpolation=cv2.INTER_CUBIC)
                    # 先画十字，再贴回去
                    cv2.line(zoom, (80, 100), (120, 100), (0, 255, 0), 1)
                    cv2.line(zoom, (100, 80), (100, 120), (0, 255, 0), 1)
                    h, w = img.shape[:2]
                    if w > 250 and h > 250:
                        img[50:250, w - 250:w - 50] = zoom

        cv2.imshow(self.window_name, img)

    # ---------- 保存 ----------
    def save_annotations(self, camera_matrix, dist_coeffs):
        if len(self.points) != 4:
            self.logger.error("需要标注 4 个顶面点！")
            return False

        self.camera_matrix = camera_matrix
        self.dist_coeffs = dist_coeffs
        pose = self.compute_pose()
        if pose is None:
            self.logger.error("PnP 求解失败")
            return False

        errors = pose['errors']
        self.logger.info(
            f"顶面重投影误差: 平均 {errors.mean():.2f}px, "
            f"最大 {errors.max():.2f}px")

        # 组装 8 点（顺序：底面4 + 顶面4），兼容 on_annotation_complete
        object_points_cam = np.vstack([pose['bottom_cam'], pose['top_cam']])

        # 图像点：反推底面 + 手动顶面
        img_points = np.vstack([
            pose['reproj_bottom'],
            np.array(self.points, dtype=np.float32),
        ])

        self.result_data = {
            'object_points': object_points_cam.tolist(),
            'image_points': img_points.tolist(),
            'rvec': pose['rvec'].tolist(),
            'tvec': pose['tvec'].tolist(),
            'reproj_error_mean': float(errors.mean()),
            'reproj_error_max': float(errors.max()),
        }
        with open(self.output_file, 'w') as f:
            json.dump(self.result_data, f, indent=4)
        self.logger.info(f"标注结果已保存至 {self.output_file}")
        return True

    # ---------- 主循环 ----------
    def run(self, cap, camera_matrix, dist_coeffs):
        self.camera_matrix = camera_matrix
        self.dist_coeffs = dist_coeffs

        cv2.namedWindow(self.window_name)
        cv2.setMouseCallback(self.window_name, self.mouse_callback)
        self.logger.info("请点击物体顶面 4 个角点（按顺序，例如：左上、右上、右下、左下）")
        self.logger.info("底面 4 点由已知高度自动反推")
        self.logger.info("左键添加，右键撤销，'s' 保存，'q' 退出，'r' 重置")

        sharpen_kernel = np.array(
            [[0, -1, 0], [-1, 5, -1], [0, -1, 0]], dtype=np.float32)

        while True:
            ret, frame = cap.read()
            if not ret:
                self.logger.warn("摄像头读取失败")
                continue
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
                self._last_pose = None
                self.logger.info("已重置所有标注点")
                self.draw_annotations()

        cv2.destroyAllWindows()
        return True

def main(args=None):
    rclpy.init(args=args)
    try:
        node = DebugStep1()
        rclpy.spin(node)
        node.destroy_node()
        rclpy.shutdown()
    except Exception as e:
        print(f"节点运行时发生错误: {str(e)}")
        sys.exit(1)


if __name__ == '__main__':
    main()
