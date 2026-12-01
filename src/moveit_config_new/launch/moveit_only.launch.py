import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    moveit_config_dir = get_package_share_directory('moveit_config_new')
    my_robot_dir = get_package_share_directory('my_robot')

    urdf_file = os.path.join(my_robot_dir, 'urdf', 'my_robot.urdf')
    srdf_file = os.path.join(moveit_config_dir, 'config', 'my_robot.srdf')
    kinematics_file = os.path.join(moveit_config_dir, 'config', 'kinematics.yaml')
    rviz_config_file = os.path.join(moveit_config_dir, 'config', 'moveit.rviz')

    with open(urdf_file, 'r') as f:
        robot_description = f.read()
    with open(srdf_file, 'r') as f:
        robot_description_semantic = f.read()

    # 直接以字符串形式定义控制器配置（使用标准 controller_list 格式）
    controllers_yaml = """
moveit_controller_manager: moveit_simple_controller_manager/MoveItSimpleControllerManager

moveit_simple_controller_manager:
  controller_names:
    - arm_controller

  arm_controller:
    type: FollowJointTrajectory
    action_ns: follow_joint_trajectory
    default: true
    joints:
      - j1
      - j2
      - j3
      - j4
      - j5
      - j6
"""
    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen'
        ),
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            parameters=[
                {'robot_description': robot_description},
                {'robot_description_semantic': robot_description_semantic},
                {'robot_description_kinematics': kinematics_file},
                {'use_sim_time': False},
                {'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager'},
                {'moveit_controller_manager_config': controllers_yaml}
            ],
            output='screen'
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config_file],
            parameters=[
                {'robot_description': robot_description},
                {'robot_description_semantic': robot_description_semantic},
                {'use_sim_time': False}
            ],
            output='screen'
        )
    ])
