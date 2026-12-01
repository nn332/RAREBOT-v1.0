#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionIK
from my_robot_ik_plugin import MyRobotIKPlugin
from rclpy.qos import QoSProfile

class IKServiceNode(Node):
    def __init__(self):
        super().__init__('ik_service_server')
        self.get_logger().info("Starting IK Service Server...")
        
        # 加载IK插件
        self.ik_plugin = MyRobotIKPlugin()
        self.ik_plugin.initialize(self)
        
        # 创建IK服务
        self.ik_service = self.create_service(
            GetPositionIK,
            'compute_ik',
            self.handle_ik_request,
            qos_profile=QoSProfile(depth=10)
        )
        
        self.get_logger().info("IK Service ready")
        
        # 定时输出统计信息
        self.timer = self.create_timer(30.0, self.log_stats)
    
    def handle_ik_request(self, request, response):
        """处理IK请求"""
        seed_state = request.ik_request.robot_state.joint_state.position
        target_pose = request.ik_request.pose_stamped.pose
        
        # 调用IK插件
        solution, all_solutions = self.ik_plugin.get_position_ik(target_pose, seed_state)
        
        if solution:
            response.solution.joint_state.name = self.ik_plugin.joint_names
            response.solution.joint_state.position = solution
            response.error_code.val = 1  # SUCCESS
        else:
            response.error_code.val = -31  # NO_IK_SOLUTION
        
        return response
    
    def log_stats(self):
        """输出插件统计信息"""
        self.ik_plugin.log_debug_stats()

def main(args=None):
    rclpy.init(args=args)
    node = IKServiceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down IK Service")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()