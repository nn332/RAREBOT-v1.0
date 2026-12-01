#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionIK
from robot_kinematics.srv import SolveIK
from sensor_msgs.msg import JointState
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

class IKMoveitAdapter(Node):
    def __init__(self):
        super().__init__('ik_moveit_adapter')
        # 使用多线程回调组支持并发请求
        self.callback_group = ReentrantCallbackGroup()
        
        # 创建MoveIt标准IK服务
        self.srv = self.create_service(
            GetPositionIK, 
            'compute_ik',
            self.handle_ik_request,
            callback_group=self.callback_group)
        
        # 创建自定义IK服务的客户端
        self.ik_client = self.create_client(
            SolveIK,
            'robot_kinematics/solve_ik',
            callback_group=self.callback_group)
        
        # 等待自定义IK服务上线
        while not self.ik_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('自定义IK服务不可用，等待中...')
        
        self.get_logger().info("MoveIt IK适配器已启动")

    def handle_ik_request(self, request, response):
        # 确保我们有足够的信息处理请求
        if not request.ik_request.pose_stamped or not request.ik_request.ik_link_name:
            response.error_code.val = response.error_code.INVALID_LINK_NAME
            return response
        
        # 提取目标位姿
        target_pose = request.ik_request.pose_stamped.pose
        
        # 提取种子状态（如果提供）
        seed_state = []
        if request.ik_request.robot_state.joint_state:
            joint_state = request.ik_request.robot_state.joint_state
            seed_state = self.extract_seed_state(joint_state)
        
        # 准备自定义IK请求
        ik_request = SolveIK.Request()
        ik_request.target_pose = target_pose
        ik_request.seed_state = seed_state
        
        # 调用自定义IK服务
        future = self.ik_client.call_async(ik_request)
        rclpy.spin_until_future_complete(self, future)
        
        # 处理响应
        if future.result() is not None:
            result = future.result()
            if result.error_code == 0:
                # 构建MoveIt响应
                solution_state = JointState()
                solution_state.name = [
                    "joint1", "joint2", "joint3", 
                    "joint4", "joint5", "joint6"
                ]
                solution_state.position = result.solution
                
                response.solution = solution_state
                response.error_code.val = response.error_code.SUCCESS
            else:
                response.error_code.val = response.error_code.NO_IK_SOLUTION
                self.get_logger().error(f"自定义IK求解失败: {result.error_msg}")
        else:
            response.error_code.val = response.error_code.FAILURE
            self.get_logger().error("自定义IK服务调用超时或失败")
        
        return response

    def extract_seed_state(self, joint_state):
        """提取相关关节的种子状态"""
        # 我们的机器人关节顺序
        expected_joints = [
            "joint1", "joint2", "joint3",
            "joint4", "joint5", "joint6"
        ]
        
        seed_state = []
        for joint in expected_joints:
            if joint in joint_state.name:
                idx = joint_state.name.index(joint)
                seed_state.append(joint_state.position[idx])
            else:
                # 使用默认值
                seed_state.append(0.0)
        
        return seed_state

def main(args=None):
    rclpy.init(args=args)
    node = IKMoveitAdapter()
    
    # 使用多线程执行器处理并发请求
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    
    try:
        executor.spin()
    finally:
        executor.shutdown()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
