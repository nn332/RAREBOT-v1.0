import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    interface_arg = DeclareLaunchArgument('interface', default_value='enp1s0')
    
    # 读取 URDF 文件内容（仅用于传递给 ros2_control_node）
    robot_description_path = os.path.join(
        get_package_share_directory('my_robot'),
        'urdf', 'my_robot.urdf'
    )
    with open(robot_description_path, 'r') as f:
        robot_description_content = f.read()

    return LaunchDescription([
        interface_arg,
        # 注意：这里不启动 robot_state_publisher，因为 MoveIt 会启动它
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
