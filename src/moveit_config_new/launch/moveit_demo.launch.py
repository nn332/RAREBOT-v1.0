import os
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("my_robot", package_name="moveit_config_new").to_moveit_configs()
    
    # 确保使用你提供的 controllers.yaml（保存为文件）
    controllers_file = os.path.join(moveit_config.package_path, 'config', 'moveit_controllers.yaml')
    
    # 添加控制器配置到 move_group 参数
    move_group_params = moveit_config.to_dict()
    move_group_params['moveit_controller_manager'] = 'moveit_simple_controller_manager/MoveItSimpleControllerManager'
    move_group_params['moveit_controller_manager_config'] = controllers_file
    
    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': moveit_config.robot_description}],
            output='screen'
        ),
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            parameters=[move_group_params],
            output='screen'
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(moveit_config.package_path, 'config', 'moveit.rviz')],
            parameters=[move_group_params],
            output='screen'
        )
    ])
