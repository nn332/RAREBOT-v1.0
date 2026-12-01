#!/usr/bin/env python3
"""综合微调 GUI：笛卡尔平移 (X/Y/Z) + 高精度单关节微调
特点：运动前确认、连续采样抗晃动、五次多项式（S型曲线）、死区过滤防冲击。
"""
import tkinter as tk
from tkinter import messagebox
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from moveit_msgs.action import ExecuteTrajectory
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from builtin_interfaces.msg import Duration
import numpy as np
import time
import random

JOINT_NAMES = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
CART_STEPS = [1.0, 3.0, 5.0, 10.0, 50.0]  # mm
JOINT_STEPS = [0.1, 0.2, 0.5, 1.0]        # deg


class RobotJogGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("Robot Jog (Smooth S-Curve)")

        rclpy.init()
        self.node = rclpy.create_node('robot_jog_gui')

        self.fk_client = self.node.create_client(GetPositionFK, '/compute_fk')
        self.ik_client = self.node.create_client(GetPositionIK, '/compute_ik')
        self.exec_ac = ActionClient(self.node, ExecuteTrajectory, '/execute_trajectory')

        self.node.get_logger().info("等待服务...")
        self.fk_client.wait_for_service(timeout_sec=10.0)
        self.ik_client.wait_for_service(timeout_sec=10.0)
        self.exec_ac.wait_for_server(timeout_sec=10.0)
        self.node.get_logger().info("服务就绪")

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.joint_sub = self.node.create_subscription(
            JointState, '/joint_states', self.joint_cb, qos)

        self.latest_joints = None
        self.busy = False
        self._tick = 0

        self.cart_step_idx = tk.IntVar(value=1) # 默认 3mm
        self.joint_step_var = tk.DoubleVar(value=0.1) # 默认 0.1度

        self.joint_labels = []

        self._build_ui()
        self.root.after(50, self.ros_loop)

    def joint_cb(self, msg):
        self.latest_joints = msg

    def get_joint_positions(self):
        """连续采样 5 次求平均，抗 IMU 晃动"""
        if self.latest_joints is None: return None
        samples = []
        for _ in range(5):
            rclpy.spin_once(self.node, timeout_sec=0.01)
            names = list(self.latest_joints.name)
            pos = list(self.latest_joints.position)
            if len(names) >= 6:
                samples.append([pos[names.index(n)] for n in JOINT_NAMES])
            time.sleep(0.02)
        if not samples: return None
        return list(np.mean(samples, axis=0))

    def _build_ui(self):
        top = tk.Frame(self.root, bg="#e8f0ff")
        top.pack(fill=tk.X, padx=10, pady=8)
        tk.Label(top, text="tool_tip (mm)", font=("Courier", 11, "bold"), bg="#e8f0ff").pack(anchor="w")
        self.pose_var = tk.StringVar(value="X=     ---   Y=     ---   Z=     ---")
        tk.Label(top, textvariable=self.pose_var, font=("Courier", 14, "bold"), bg="#e8f0ff", fg="#003366").pack(anchor="w", pady=2)

        tk.Frame(self.root, height=2, bg="#cccccc").pack(fill=tk.X, padx=10, pady=5)

        cart_frame = tk.LabelFrame(self.root, text=" Cartesian Jog (End Effector) ", font=("Courier", 10, "bold"), fg="#0055aa")
        cart_frame.pack(fill=tk.X, padx=10, pady=5)
        mid1 = tk.Frame(cart_frame); mid1.pack(fill=tk.X, padx=10, pady=5)
        tk.Label(mid1, text="Step:", font=("Courier", 10)).pack(side=tk.LEFT, padx=5)
        for i, s in enumerate(CART_STEPS):
            tk.Radiobutton(mid1, text=f"{s}", variable=self.cart_step_idx, value=i, font=("Courier", 10)).pack(side=tk.LEFT, padx=2)
        tk.Label(mid1, text="mm", font=("Courier", 10)).pack(side=tk.LEFT)

        mid2 = tk.Frame(cart_frame); mid2.pack(fill=tk.X, padx=10, pady=5)
        def mk_cart_btn(parent, text, axis, sign, bg):
            return tk.Button(parent, text=text, width=6, height=1, font=("Courier", 11, "bold"), bg=bg, command=lambda: self.cartesian_jog(axis, sign))
        row_x = tk.Frame(mid2); row_x.pack(fill=tk.X, pady=2)
        tk.Label(row_x, text="X :", width=3, font=("Courier", 11, "bold")).pack(side=tk.LEFT)
        mk_cart_btn(row_x, "X -", "x", -1, "#ffdddd").pack(side=tk.LEFT, padx=5)
        mk_cart_btn(row_x, "X +", "x", +1, "#ddffdd").pack(side=tk.LEFT, padx=5)
        row_y = tk.Frame(mid2); row_y.pack(fill=tk.X, pady=2)
        tk.Label(row_y, text="Y :", width=3, font=("Courier", 11, "bold")).pack(side=tk.LEFT)
        mk_cart_btn(row_y, "Y -", "y", -1, "#ffdddd").pack(side=tk.LEFT, padx=5)
        mk_cart_btn(row_y, "Y +", "y", +1, "#ddffdd").pack(side=tk.LEFT, padx=5)
        row_z = tk.Frame(mid2); row_z.pack(fill=tk.X, pady=2)
        tk.Label(row_z, text="Z :", width=3, font=("Courier", 11, "bold")).pack(side=tk.LEFT)
        mk_cart_btn(row_z, "Z -", "z", -1, "#ffdddd").pack(side=tk.LEFT, padx=5)
        mk_cart_btn(row_z, "Z +", "z", +1, "#ddffdd").pack(side=tk.LEFT, padx=5)

        tk.Frame(self.root, height=2, bg="#cccccc").pack(fill=tk.X, padx=10, pady=5)

        joint_frame = tk.LabelFrame(self.root, text=" Joint Jog (High Precision) ", font=("Courier", 10, "bold"), fg="#aa5500")
        joint_frame.pack(fill=tk.X, padx=10, pady=5)
        j_top = tk.Frame(joint_frame); j_top.pack(fill=tk.X, padx=10, pady=5)
        tk.Label(j_top, text="Step (deg):", font=("Courier", 10)).pack(side=tk.LEFT, padx=5)
        for s in JOINT_STEPS:
            tk.Radiobutton(j_top, text=str(s), variable=self.joint_step_var, value=s, font=("Courier", 10)).pack(side=tk.LEFT, padx=2)

        j_mid = tk.Frame(joint_frame); j_mid.pack(fill=tk.X, padx=10, pady=5)
        for i, name in enumerate(JOINT_NAMES):
            row = tk.Frame(j_mid); row.pack(fill=tk.X, pady=1)
            tk.Label(row, text=f"{name} :", width=4, font=("Courier", 10, "bold")).pack(side=tk.LEFT)
            lbl = tk.Label(row, text="+0.000", width=9, font=("Courier", 10), bg="#f8f8f8", relief=tk.SUNKEN)
            lbl.pack(side=tk.LEFT, padx=5)
            self.joint_labels.append(lbl)
            tk.Button(row, text="-", width=3, bg="#ffdddd", command=lambda idx=i: self.joint_jog(idx, -1)).pack(side=tk.LEFT, padx=2)
            tk.Button(row, text="+", width=3, bg="#ddffdd", command=lambda idx=i: self.joint_jog(idx, +1)).pack(side=tk.LEFT, padx=2)

        bot = tk.Frame(self.root); bot.pack(fill=tk.X, padx=10, pady=5)
        self.status_var = tk.StringVar(value="ready")
        tk.Label(bot, textvariable=self.status_var, font=("Courier", 10), anchor="w", bg="#f8f8f8", relief=tk.SUNKEN).pack(fill=tk.X, ipady=2)

        logf = tk.Frame(self.root); logf.pack(fill=tk.BOTH, expand=True, padx=10, pady=5)
        self.log = tk.Text(logf, height=6, font=("Courier", 9), bg="#1e1e1e", fg="#d0d0d0")
        self.log.pack(fill=tk.BOTH, expand=True)
        self.log.configure(state=tk.DISABLED)

    def log_line(self, text):
        self.log.configure(state=tk.NORMAL); self.log.insert(tk.END, text + "\n"); self.log.see(tk.END); self.log.configure(state=tk.DISABLED)

    def call_fk(self, joints_rad):
        req = GetPositionFK.Request(); req.header.frame_id = 'base_link'; req.fk_link_names = ['tool_tip']
        req.robot_state.joint_state.name = list(JOINT_NAMES); req.robot_state.joint_state.position = [float(v) for v in joints_rad]
        fut = self.fk_client.call_async(req)
        t0 = time.time()
        while not fut.done():
            rclpy.spin_once(self.node, timeout_sec=0.005)
            if time.time() - t0 > 2.0: return None
        r = fut.result()
        return r.pose_stamped[0].pose if (r and r.error_code.val == 1) else None

    def call_ik(self, pose, seed):
        req = GetPositionIK.Request()
        req.ik_request.group_name = 'arm'; req.ik_request.ik_link_name = 'tool_tip'
        req.ik_request.pose_stamped.header.frame_id = 'base_link'; req.ik_request.pose_stamped.pose = pose
        req.ik_request.robot_state.joint_state.name = list(JOINT_NAMES)
        req.ik_request.robot_state.joint_state.position = list(seed)
        req.ik_request.timeout.sec = 1; req.ik_request.avoid_collisions = False
        fut = self.ik_client.call_async(req)
        t0 = time.time()
        while not fut.done():
            rclpy.spin_once(self.node, timeout_sec=0.005)
            if time.time() - t0 > 2.0: return None
        r = fut.result()
        if r and r.error_code.val == 1 and len(r.solution.joint_state.position) >= 6:
            return list(r.solution.joint_state.position[:6])
        return None

    def move_to_joints(self, cur_joints, target_joints, action_desc):
        # === 核心修改：死区过滤，防止 J2 等未涉及关节产生微小冲击 ===
        DEAD_ZONE = np.radians(0.1) # 0.1度死区
        for i in range(6):
            if abs(target_joints[i] - cur_joints[i]) < DEAD_ZONE:
                target_joints[i] = cur_joints[i]

        msg_lines = []
        msg_lines.append(f"Action: {action_desc}")
        msg_lines.append("")
        msg_lines.append(f"{'Joint':<6}{'Cur(deg)':>10}{'Tgt(deg)':>10}{'Delta':>10}")
        msg_lines.append("-" * 40)
        
        max_delta = 0.0
        for i, n in enumerate(JOINT_NAMES):
            cur_deg = np.degrees(cur_joints[i])
            tgt_deg = np.degrees(target_joints[i])
            dlt = tgt_deg - cur_deg
            max_delta = max(max_delta, abs(dlt))
            mark = "  <--" if abs(dlt) > 0.01 else ""
            msg_lines.append(f"{n:<6}{cur_deg:>+10.3f}{tgt_deg:>+10.3f}{dlt:>+10.3f}{mark}")
        
        msg_str = "\n".join(msg_lines)
        for line in msg_lines: self.log_line(line)
        
        if not messagebox.askyesno("Confirm Move", msg_str):
            self.log_line("[CANCEL] user cancelled execution")
            self.status_var.set("cancelled")
            return False

        self.busy = True
        self.status_var.set("generating S-Curve...")
        self.root.update_idletasks()

        # 动态时间分配：最小 2.5 秒，动作大适度延长
        duration_sec = max(2.5, max_delta / 3.0) 
        
        traj = JointTrajectory()
        traj.joint_names = list(JOINT_NAMES)

        num_points = 40
        for i in range(num_points + 1):
            t_ratio = i / num_points
            s = 10 * (t_ratio**3) - 15 * (t_ratio**4) + 6 * (t_ratio**5)
            ds = 30 * (t_ratio**2) - 60 * (t_ratio**3) + 30 * (t_ratio**4)
            dds = 60 * t_ratio - 180 * (t_ratio**2) + 120 * (t_ratio**3)

            pt = JointTrajectoryPoint()
            pt.positions = [float(cur + (tgt - cur) * s) for cur, tgt in zip(cur_joints, target_joints)]
            pt.velocities = [float((tgt - cur) * ds / duration_sec) for cur, tgt in zip(cur_joints, target_joints)]
            pt.accelerations = [float((tgt - cur) * dds / (duration_sec**2)) for cur, tgt in zip(cur_joints, target_joints)]
            
            time_from_start = duration_sec * t_ratio
            sec = int(time_from_start)
            nsec = int(round((time_from_start - sec) * 1e9))
            if nsec >= 1000000000:
                nsec -= 1000000000
                sec += 1
            pt.time_from_start = Duration(sec=sec, nanosec=nsec)
            traj.points.append(pt)

        self.status_var.set("executing S-Curve...")
        self.root.update_idletasks()

        goal = ExecuteTrajectory.Goal()
        goal.trajectory.joint_trajectory = traj
        goal.trajectory.multi_dof_joint_trajectory.header.frame_id = "base_link"
        
        fut = self.exec_ac.send_goal_async(goal)
        while not fut.done(): rclpy.spin_once(self.node, timeout_sec=0.02)
        gh = fut.result()
        if not gh or not gh.accepted:
            self.status_var.set("goal rejected")
            self.log_line("[FAIL] Execution rejected by controller")
            self.busy = False
            return False
            
        rfut = gh.get_result_async()
        while not rfut.done(): rclpy.spin_once(self.node, timeout_sec=0.02)
        res = rfut.result()
        
        if not res or res.result.error_code.val != 1:
            err = res.result.error_code.val if res else '?'
            self.status_var.set(f"exec failed err={err}")
            self.log_line(f"[FAIL] exec err={err}")
            self.busy = False
            return False
        else:
            self.status_var.set("OK")
            self.log_line(f"[OK] moved in {duration_sec:.1f}s")
            time.sleep(0.2)
            self.busy = False
            return True

    def cartesian_jog(self, axis, sign):
        if self.busy: return
        cur_joints = self.get_joint_positions()
        if cur_joints is None: return
        start_pose = self.call_fk(cur_joints)
        if start_pose is None: return

        step_mm = CART_STEPS[self.cart_step_idx.get()]
        step_m = step_mm / 1000.0 * sign
        
        target = Pose()
        target.position.x = start_pose.position.x + (step_m if axis == 'x' else 0)
        target.position.y = start_pose.position.y + (step_m if axis == 'y' else 0)
        target.position.z = start_pose.position.z + (step_m if axis == 'z' else 0)
        target.orientation = start_pose.orientation

        self.status_var.set(f"Computing IK for {axis.upper()}{sign:+d} {step_mm}mm...")
        self.root.update_idletasks()

        random.seed(42)
        seeds = [list(cur_joints)]
        for _ in range(9):
            s = [cur_joints[i] + random.uniform(-0.05, 0.05) for i in range(6)]
            seeds.append(s)

        candidates = []
        for seed in seeds:
            q = self.call_ik(target, seed)
            if q:
                max_diff = max(abs(a - b) for a, b in zip(q, cur_joints))
                if max_diff < np.radians(5.0):
                    candidates.append(q)

        if not candidates:
            self.status_var.set("IK failed or out of reach")
            self.log_line(f"[FAIL] IK failed for {axis.upper()}{sign:+d} {step_mm}mm")
            return

        best_q = min(candidates, key=lambda q: sum(abs(a - b) for a, b in zip(q, cur_joints)))
        self.move_to_joints(cur_joints, best_q, f"Cartesian {axis.upper()} {sign:+d} {step_mm} mm")

    def joint_jog(self, joint_idx, sign):
        if self.busy: return
        cur_joints = self.get_joint_positions()
        if cur_joints is None: return
        step_deg = self.joint_step_var.get() * sign
        target_joints = list(cur_joints)
        target_joints[joint_idx] += np.radians(step_deg)
        self.move_to_joints(cur_joints, target_joints, f"Joint {JOINT_NAMES[joint_idx]} {step_deg:+.1f} deg")

    def ros_loop(self):
        try: rclpy.spin_once(self.node, timeout_sec=0.005)
        except Exception: pass
        self._tick += 1
        if self._tick >= 5:
            self._tick = 0
            if not self.busy:
                cur = self.get_joint_positions()
                if cur is not None:
                    pose = self.call_fk(cur)
                    if pose is not None:
                        p = pose.position
                        self.pose_var.set(f"X={p.x*1000:+9.2f}  Y={p.y*1000:+9.2f}  Z={p.z*1000:+9.2f}")
                    for i in range(6):
                        self.joint_labels[i].config(text=f"{np.degrees(cur[i]):+8.3f}")
        self.root.after(100, self.ros_loop)

def main():
    root = tk.Tk()
    app = RobotJogGUI(root)
    try: root.mainloop()
    except KeyboardInterrupt: pass
    finally:
        try: app.node.destroy_node()
        except: pass
        rclpy.shutdown()

if __name__ == '__main__':
    main()
