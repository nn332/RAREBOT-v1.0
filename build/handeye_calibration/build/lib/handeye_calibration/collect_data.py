#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import cv2
import numpy as np
import json
import os
import yaml
import tf2_ros
import threading
import sys
import time

class HandEyeCollector(Node):
    def __init__(self):
        super().__init__('handeye_collector')
        
        # ---------------------------
        # 1. 加载相机参数配置
        # ---------------------------
        config_path = os.path.expanduser('~/ros2_ws/src/handeye_calibration/config/camera_params.yaml')
        if os.path.exists(config_path):
            with open(config_path, 'r') as f:
                config = yaml.safe_load(f)
            self.pattern_size = tuple(config.get('pattern_size', [9, 6]))
            self.square_size = config.get('square_size', 30.0)
            self.camera_matrix = np.array(config['camera_matrix']['data'], dtype=np.float32).reshape(3, 3)
            self.dist_coeffs = np.array(config['dist_coeffs']['data'], dtype=np.float32)
            self.get_logger().info(f"✅ 加载配置文件: {config_path}")
        else:
            self.get_logger().error(f"❌ 配置文件不存在: {config_path}")
            self.pattern_size = (9, 6)
            self.square_size = 30.0
            self.camera_matrix = np.array([[920,0,640],[0,920,360],[0,0,1]], dtype=np.float32)
            self.dist_coeffs = np.array([-0.05,0.01,0.001,0.002,0.0], dtype=np.float32)
        
        # 棋盘格3D点（棋盘格自身坐标系，Z=0 平面）
        self.objp = np.zeros((self.pattern_size[0] * self.pattern_size[1], 3), np.float32)
        self.objp[:, :2] = np.mgrid[0:self.pattern_size[0], 0:self.pattern_size[1]].T.reshape(-1, 2)
        self.objp *= self.square_size

        # ===== 棋盘格安装偏移（相对于 link6 坐标系） =====
        # 1. 平移：沿 Z 轴负方向 720mm（沿杆子向下）
        translation = np.array([0.0, 0.0, -720.0])
        
        # 2. 旋转：绕 X 轴 -90°（使棋盘格法线指向 link6 的 Y 轴方向，即面向基座）
        # 使用 OpenCV 的 Rodrigues 生成旋转矩阵
        rvec = np.array([-np.pi/2, 0, 0])  # 绕 X 轴旋转 -90°
        rot, _ = cv2.Rodrigues(rvec)
        
        # 应用变换：先旋转，再平移
        self.objp = (rot @ self.objp.T).T + translation
        self.get_logger().info("✅ 棋盘格安装偏移已应用：Z -720mm，绕 X 轴 -90°")
        # ========================================================
        
        # ---------------------------
        # 2. 摄像头初始化（固定 1280x720）
        # ---------------------------
        self.cam_index = 0
        self.cap = cv2.VideoCapture(self.cam_index)
        if not self.cap.isOpened():
            self.get_logger().warn(f"⚠️ 无法打开 /dev/video{self.cam_index}，尝试 /dev/video1")
            self.cam_index = 1
            self.cap = cv2.VideoCapture(self.cam_index)
            if not self.cap.isOpened():
                self.get_logger().error("❌ 摄像头全部打开失败，请检查设备号")
                return
        
        # 固定分辨率 1280x720（与内参匹配）
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        actual_w = self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)
        actual_h = self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
        self.get_logger().info(f"📷 摄像头已打开: /dev/video{self.cam_index}，实际分辨率: {actual_w}x{actual_h}")
        
        # 测试摄像头
        ret, test_frame = self.cap.read()
        if ret:
            self.get_logger().info("✅ 摄像头读取测试成功")
        else:
            self.get_logger().error("❌ 摄像头读取测试失败")
        
        # ---------------------------
        # 3. TF 监听器
        # ---------------------------
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # ---------------------------
        # 4. 数据存储
        # ---------------------------
        self.current_image = None
        self.data = {
            'R_gripper2base': [],
            't_gripper2base': [],
            'R_board2cam': [],
            't_board2cam': [],
        }
        
        # ---------------------------
        # 5. OpenCV 窗口（稳定模式）
        # ---------------------------
        self.window_name = "Chessboard"
        cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.window_name, 960, 540)
        cv2.startWindowThread()
        
        self.get_logger().info("="*60)
        self.get_logger().info("手眼标定数据采集节点 (稳定版)")
        self.get_logger().info(f"棋盘格: {self.pattern_size[0]}x{self.pattern_size[1]}, 边长: {self.square_size}mm")
        self.get_logger().info("操作: 'c' 采集, 's' 保存, 'q' 退出")
        self.get_logger().info("="*60)
    
    # ============================================================
    # 核心方法
    # ============================================================
    
    def get_robot_pose(self):
        """从 TF 获取机器人末端位姿"""
        try:
            tf = self.tf_buffer.lookup_transform('base_link', 'link6', rclpy.time.Time())
            t = tf.transform.translation
            r = tf.transform.rotation
            R = self.quat_to_rot([r.x, r.y, r.z, r.w])
            return R, np.array([t.x, t.y, t.z]) * 1000.0
        except Exception as e:
            self.get_logger().warn(f"⚠️ 获取机器人位姿失败: {e}")
            return None, None
    
    def quat_to_rot(self, q):
        """四元数 → 旋转矩阵"""
        x, y, z, w = q
        return np.array([
            [1-2*y*y-2*z*z, 2*x*y-2*z*w, 2*x*z+2*y*w],
            [2*x*y+2*z*w, 1-2*x*x-2*z*z, 2*y*z-2*x*w],
            [2*x*z-2*y*w, 2*y*z+2*x*w, 1-2*x*x-2*y*y]
        ])
    
    def detect_board(self, image):
        """检测棋盘格，返回 R_board2cam, t_board2cam"""
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        gray_eq = cv2.equalizeHist(gray)
        ret, corners = cv2.findChessboardCorners(gray_eq, self.pattern_size, None)
        if not ret:
            ret, corners = cv2.findChessboardCorners(gray, self.pattern_size, None)
        if not ret:
            return None, None
        
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
        corners_sub = cv2.cornerSubPix(gray, corners, (11,11), (-1,-1), criteria)
        
        ret, rvec, tvec = cv2.solvePnP(self.objp, corners_sub, self.camera_matrix, self.dist_coeffs)
        if not ret:
            return None, None
        R, _ = cv2.Rodrigues(rvec)
        return R, tvec.flatten()
    
    def collect(self):
        """采集一组数据"""
        self.get_logger().info("📥 采集命令收到...")
        
        if self.current_image is None:
            self.get_logger().warn("⚠️ 没有图像帧")
            return
        
        R_g, t_g = self.get_robot_pose()
        if R_g is None:
            self.get_logger().warn("⚠️ 获取机器人位姿失败，请检查TF")
            return
        
        R_b, t_b = self.detect_board(self.current_image)
        if R_b is None:
            self.get_logger().warn("⚠️ 未检测到棋盘格")
            return
        
        self.data['R_gripper2base'].append(R_g.tolist())
        self.data['t_gripper2base'].append(t_g.tolist())
        self.data['R_board2cam'].append(R_b.tolist())
        self.data['t_board2cam'].append(t_b.tolist())
        count = len(self.data['R_gripper2base'])
        self.get_logger().info(f"✅ [{count}] 采集成功")
    
    def save(self):
        """保存数据到 JSON"""
        count = len(self.data['R_gripper2base'])
        self.get_logger().info(f"💾 尝试保存，当前数据组数: {count}")
        if count < 10:
            self.get_logger().warn(f"⚠️ 数据太少 ({count}组)，至少需要10组")
            return
        output_path = os.path.expanduser('~/handeye_data.json')
        try:
            with open(output_path, 'w') as f:
                json.dump(self.data, f, indent=2)
            self.get_logger().info(f"✅ 已保存 {count} 组数据到 {output_path}")
        except Exception as e:
            self.get_logger().error(f"❌ 保存失败: {e}")
    
    def destroy_node(self):
        if hasattr(self, 'cap') and self.cap is not None and self.cap.isOpened():
            self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()


# ============================================================
# main 函数
# ============================================================
def main(args=None):
    rclpy.init(args=args)
    node = HandEyeCollector()
    
    def spin():
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    
    spin_thread = threading.Thread(target=spin)
    spin_thread.daemon = True
    spin_thread.start()
    
    print("\n按 'c' 采集, 's' 保存, 'q' 退出")
    
    while rclpy.ok():
        if node.cap is not None and node.cap.isOpened():
            ret, frame = node.cap.read()
            if ret:
                node.current_image = frame
                cv2.imshow(node.window_name, frame)
                cv2.waitKey(1)
        
        try:
            import sys, select
            if select.select([sys.stdin], [], [], 0)[0]:
                key = sys.stdin.read(1)
                if key == 'c':
                    node.collect()
                elif key == 's':
                    node.save()
                elif key == 'q':
                    break
        except Exception as e:
            print(f"键盘监听错误: {e}")
            time.sleep(0.1)
        
        time.sleep(0.005)
    
    node.destroy_node()
    rclpy.shutdown()
    cv2.destroyAllWindows()
    print("程序已退出。")


if __name__ == '__main__':
    main()
