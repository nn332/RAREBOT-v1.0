#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from moveit_msgs.srv import GetPositionIK
from visualization_msgs.msg import Marker
from std_msgs.msg import ColorRGBA

class IKVisualDebugger(Node):
    def __init__(self):
        super().__init__('ik_visual_debugger')
        
        # 创建IK客户端
        self.ik_client = self.create_client(GetPositionIK, 'compute_ik')
        while not self.ik_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('IK service not available, waiting...')
        
        # 创建可视化发布者
        self.marker_pub = self.create_publisher(Marker, 'ik_solutions', 10)
        
        # 定时发送测试请求
        self.timer = self.create_timer(2.0, self.test_ik)
        self.test_counter = 0
        self.test_poses = [
            self.create_pose(0.5, 0.0, 0.5, 0, 0, 0),  # 中心位置
            self.create_pose(0.7, 0.0, 0.3, 0, 0, 0),  # 右下
            self.create_pose(0.3, 0.4, 0.4, 0, 0, 0),  # 左上
            self.create_pose(0.6, 0.0, 0.1, 0, 0, 0),  # 边界位置
        ]
    
    def create_pose(self, x, y, z, roll, pitch, yaw):
        """创建测试位姿"""
        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z
        
        # 欧拉角转四元数
        from tf_transformations import quaternion_from_euler
        q = quaternion_from_euler(roll, pitch, yaw)
        pose.orientation.x = q[0]
        pose.orientation.y = q[1]
        pose.orientation.z = q[2]
        pose.orientation.w = q[3]
        return pose
    
    def test_ik(self):
        """发送IK请求并可视化结果"""
        # 循环测试位置
        test_pose = self.test_poses[self.test_counter % len(self.test_poses)]
        self.test_counter += 1
        
        # 创建IK请求
        request = GetPositionIK.Request()
        request.ik_request.group_name = "manipulator"
        request.ik_request.avoid_collisions = True
        request.ik_request.pose_stamped.header.frame_id = "base_link"
        request.ik_request.pose_stamped.pose = test_pose
        request.ik_request.timeout.sec = 1
        
        # 发送请求
        future = self.ik_client.call_async(request)
        future.add_done_callback(self.handle_ik_response)
    
    def handle_ik_response(self, future):
        """处理IK响应并可视化"""
        try:
            response = future.result()
            if response.error_code.val == 1:  # SUCCESS
                self.visualize_solution(response.solution.joint_state)
            else:
                self.get_logger().warn(f"IK failed: error code {response.error_code.val}")
        except Exception as e:
            self.get_logger().error(f"IK service call failed: {str(e)}")
    
    def visualize_solution(self, joint_state):
        """可视化所有可能的IK解"""
        # 这里应该调用正运动学计算每个关节角度的末端位置
        # 简化实现：使用固定点演示
        marker = Marker()
        marker.header.frame_id = "base_link"
        marker.type = Marker.SPHERE_LIST
        marker.action = Marker.ADD
        marker.scale.x = 0.02
        marker.scale.y = 0.02
        marker.scale.z = 0.02
        
        # 添加解决方案点 (多个解)
        # 实际应用中应根据关节状态计算真实位置
        colors = [
            ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0),    # 红色 - 主解
            ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.7),    # 绿色 - 备用解
            ColorRGBA(r=0.0, g=0.0, b=1.0, a=0.7),    # 蓝色 - 备用解
        ]
        
        # 模拟多个解的位置
        solution_points = [
            [0.5, 0.0, 0.5],   # 解1
            [0.49, 0.01, 0.52], # 解2
            [0.51, -0.01, 0.48] # 解3
        ]
        
        for i, point in enumerate(solution_points):
            marker.points.append(self.create_point(point))
            if i < len(colors):
                marker.colors.append(colors[i])
            else:
                marker.colors.append(ColorRGBA(r=0.5, g=0.5, b=0.5, a=0.5))
        
        self.marker_pub.publish(marker)
        self.get_logger().info("Visualized IK solutions")
    
    def create_point(self, position):
        """创建点消息"""
        from geometry_msgs.msg import Point
        return Point(x=position[0], y=position[1], z=position[2])

def main(args=None):
    rclpy.init(args=args)
    node = IKVisualDebugger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down visual debugger")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()