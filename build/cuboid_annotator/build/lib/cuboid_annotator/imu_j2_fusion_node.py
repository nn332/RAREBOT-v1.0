#!/usr/bin/env python3
"""IMU-编码器 j2 融合节点（Humble）

订阅:
  /joint_states     (joint_state_broadcaster 发布的纯编码器)
  /imu/data         (IMU)
发布:
  /joint_states_fused  (j2 替换为物理角，其余关节原样转发)

标定参数: ~/ros2_ws/imu_arm_calib.json  (imu_zero / sign / zero_phys)
"""
import math
import json
import os
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu


class ImuJ2Fusion(Node):
    def __init__(self):
        super().__init__('imu_j2_fusion')

        self.declare_parameter('calib_path', '/home/rarebot/ros2_ws/imu_arm_calib.json')
        self.declare_parameter('imu_timeout_sec', 3.0)
        self.declare_parameter('hold_deg', 0.05)
        self.declare_parameter('publish_rate_hz', 100.0)

        self.calib_path = self.get_parameter('calib_path').value
        self.imu_timeout_sec = self.get_parameter('imu_timeout_sec').value
        self.hold_deg = self.get_parameter('hold_deg').value
        rate_hz = self.get_parameter('publish_rate_hz').value

        self.imu_zero = 0.0
        self.imu_sign = -1.0
        self.zero_phys = 0.0
        self.load_calib(self.calib_path)

        self.create_subscription(JointState, '/joint_states', self.js_cb, 10)
        self.create_subscription(Imu, '/imu/data', self.imu_cb, 10)
        self.pub = self.create_publisher(JointState, '/joint_states_fused', 10)

        self.latest_js = None
        self.imu_pitch = 0.0
        self.imu_valid = False
        self.last_imu_time = 0.0
        self.j2_hold = None

        self.create_timer(1.0 / rate_hz, self.publish_fused)

        self.get_logger().info(
            f'imu_j2_fusion 启动: calib={self.calib_path}  '
            f'imu_zero={self.imu_zero:.4f}°  sign={self.imu_sign:+.0f}  '
            f'zero_phys={self.zero_phys:.4f}°  rate={rate_hz:.0f}Hz')

    def load_calib(self, path):
        if not os.path.exists(path):
            self.get_logger().warn(f'标定文件不存在: {path}，用默认 imu_zero=0 sign=-1 zero_phys=0')
            return
        try:
            with open(path) as f:
                data = json.load(f)
            self.imu_zero = float(data.get('imu_zero', 0.0))
            self.imu_sign = float(data.get('sign', -1.0))
            self.zero_phys = float(data.get('zero_phys', 0.0))
        except Exception as e:
            self.get_logger().error(f'加载标定失败: {e}')

    def imu_cb(self, msg):
        q = msg.orientation
        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        sinp = max(-1.0, min(1.0, sinp))
        pitch_deg = math.degrees(math.asin(sinp))
        alpha = 0.05
        self.imu_pitch = (1.0 - alpha) * self.imu_pitch + alpha * pitch_deg
        self.imu_valid = True
        self.last_imu_time = time.time()

    def js_cb(self, msg):
        self.latest_js = msg

    def publish_fused(self):
        if self.latest_js is None:
            return

        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.latest_js.header.frame_id
        out.name = list(self.latest_js.name)
        out.position = list(self.latest_js.position)
        if self.latest_js.velocity:
            out.velocity = list(self.latest_js.velocity)
        if self.latest_js.effort:
            out.effort = list(self.latest_js.effort)

        imu_ok = self.imu_valid and (time.time() - self.last_imu_time < self.imu_timeout_sec)

        if imu_ok and 'j2' in out.name:
            idx = out.name.index('j2')
            j2_phys_deg = self.zero_phys + self.imu_sign * (self.imu_pitch - self.imu_zero)
            j2_phys_rad = math.radians(j2_phys_deg)

            # 静止防抖
            if self.j2_hold is None:
                self.j2_hold = j2_phys_rad
            if abs(j2_phys_rad - self.j2_hold) * 57.29578 > self.hold_deg:
                self.j2_hold = j2_phys_rad

            out.position[idx] = self.j2_hold

        self.pub.publish(out)


def main():
    rclpy.init()
    node = ImuJ2Fusion()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
