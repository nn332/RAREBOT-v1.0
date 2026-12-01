#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetPositionFK
from moveit_msgs.msg import RobotState, MoveItErrorCodes

class FKNode(Node):
    def __init__(self):
        super().__init__('fk_node')
        self.fk_client = self.create_client(GetPositionFK, '/compute_fk')
        while not self.fk_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().info('等待 /compute_fk 服务...')
        self.get_logger().info('FK 服务已连接')

        self.pose_pub = self.create_publisher(PoseStamped, '/target_pose', 10)

        self.angles_list = [
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.5, -0.5, 0.3, 0.2, -0.3, 0.4],
            [-0.5, 0.5, -0.3, -0.2, 0.3, -0.4],
            [1.0, 0.0, 0.8, 0.5, -0.7, 0.9],
            [-1.0, 0.0, -0.8, -0.5, 0.7, -0.9],
            [0.2, 0.8, -0.4, 0.6, 0.1, -0.2]
        ]
        self.joint_names = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
        self.base_frame = 'base_link'

        self.timer = self.create_timer(2.0, self.timer_callback)
        self.counter = 0

    def timer_callback(self):
        if self.counter >= len(self.angles_list):
            self.get_logger().info('所有 FK 目标已发布')
            self.timer.cancel()
            return

        angles = self.angles_list[self.counter]
        self.get_logger().info(f'计算第 {self.counter+1} 组关节角度的 FK: {angles}')

        req = GetPositionFK.Request()
        req.header.frame_id = self.base_frame
        req.fk_link_names = ['link6']      # 直接硬编码，确保不为空

        robot_state = RobotState()
        robot_state.joint_state.name = self.joint_names
        robot_state.joint_state.position = angles
        robot_state.is_diff = False
        req.robot_state = robot_state

        # 调试：打印即将发送的请求内容
        self.get_logger().info(f'请求 FK: fk_link_names={req.fk_link_names}, joints={self.joint_names}, angles={angles}')

        future = self.fk_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        if not future.done():
            self.get_logger().error('FK 服务调用超时（5秒）！')
            self.counter += 1
            return

        result = future.result()
        if result is None:
            self.get_logger().error('FK 服务返回空结果！')
        elif result.error_code.val != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(f'FK 求解失败，错误码：{result.error_code.val}')
        elif len(result.pose_stamped) == 0:
            self.get_logger().error('FK 服务返回的 pose_stamped 数组为空！')
        else:
            pose = result.pose_stamped[0]
            self.pose_pub.publish(pose)
            self.get_logger().info(
                f'发布位姿: pos({pose.pose.position.x:.3f}, {pose.pose.position.y:.3f}, {pose.pose.position.z:.3f}), '
                f'quat({pose.pose.orientation.x:.3f}, {pose.pose.orientation.y:.3f}, '
                f'{pose.pose.orientation.z:.3f}, {pose.pose.orientation.w:.3f})'
            )

        self.counter += 1

def main():
    rclpy.init()
    node = FKNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
