#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import PositionIKRequest, MoveItErrorCodes
import numpy as np

class IKNode(Node):
    def __init__(self):
        super().__init__('ik_node')
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        while not self.ik_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().info('等待 /compute_ik 服务...')
        self.get_logger().info('IK 服务已连接')

        self.joint_names = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
        self.lower_limits = [-3.14, -3.14, -3.14, -3.14, -3.14, -3.14]
        self.upper_limits = [3.14, 3.14, 3.14, 3.14, 3.14, 3.14]

        self.ee_link_name = 'link6'   # 必须与 FK 节点一致

        self.sub = self.create_subscription(
            PoseStamped, '/target_pose', self.pose_callback, 10)

    def pose_callback(self, msg: PoseStamped):
        self.get_logger().info(f'收到目标位姿: pos({msg.pose.position.x:.3f}, {msg.pose.position.y:.3f}, {msg.pose.position.z:.3f})')
        solutions = self.compute_all_ik(msg)
        if solutions:
            self.get_logger().info(f'找到 {len(solutions)} 组有效逆解:')
            for i, sol in enumerate(solutions):
                angles_str = ', '.join([f'{a:.3f}' for a in sol])
                self.get_logger().info(f'  解{i+1}: [{angles_str}]')
        else:
            self.get_logger().warn('未找到有效逆解')

    def compute_all_ik(self, target_pose: PoseStamped, num_seeds=30):
        solutions = []
        for i in range(num_seeds):
            seed = np.random.uniform(self.lower_limits, self.upper_limits).tolist()

            req = GetPositionIK.Request()
            ik_req = PositionIKRequest()
            ik_req.group_name = 'arm'
            ik_req.pose_stamped = target_pose
            ik_req.ik_link_name = self.ee_link_name   # 关键参数
            ik_req.avoid_collisions = False           # 关键参数
            ik_req.robot_state.joint_state.name = self.joint_names
            ik_req.robot_state.joint_state.position = seed
            ik_req.timeout.sec = 0
            ik_req.timeout.nanosec = 10000000         # 10 ms

            req.ik_request = ik_req
            future = self.ik_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=0.2)

            if future.result() is not None:
                if future.result().error_code.val == MoveItErrorCodes.SUCCESS:
                    joint_vals = future.result().solution.joint_state.position[:6]
                    solutions.append(joint_vals)

        # 去重
        unique = []
        for sol in solutions:
            if not any(np.allclose(sol, u, atol=1e-3) for u in unique):
                unique.append(sol)

        # 限位过滤
        valid = []
        for sol in unique:
            if all(self.lower_limits[i] - 1e-4 <= sol[i] <= self.upper_limits[i] + 1e-4 for i in range(6)):
                valid.append(sol)

        self.get_logger().info(f'原始解: {len(solutions)}, 去重后: {len(unique)}, 限位内: {len(valid)}')
        return valid

def main():
    rclpy.init()
    node = IKNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
