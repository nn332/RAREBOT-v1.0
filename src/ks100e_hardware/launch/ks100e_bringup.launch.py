import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    interface_arg = DeclareLaunchArgument('interface', default_value='enp1s0')
    
    # 读取 URDF 文件内容
    robot_description_path = os.path.join(
        get_package_share_directory('my_robot'),
        'urdf', 'my_robot.urdf'
    )
    with open(robot_description_path, 'r') as f:
        robot_description_content = f.read()

    return LaunchDescription([
        interface_arg,
        
        # ===== 新增：robot_state_publisher =====
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description_content}],
            output='screen'
        ),
        
        # ===== 控制器层（原有） =====
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[
                {'robot_description': robot_description_content},
                os.path.join(get_package_share_directory('ks100e_hardware'), 'config', 'ks100e_controllers.yaml')
            ],
            output='screen'
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
            output='screen'
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['arm_controller', '--controller-manager', '/controller_manager'],
            output='screen'
        ),
    ])
