import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 获取包路径
    moveit_config_dir = get_package_share_directory('moveit_config_new')
    my_robot_dir = get_package_share_directory('my_robot')
    
    # URDF 和 SRDF 文件
    urdf_file = os.path.join(my_robot_dir, 'urdf', 'my_robot.urdf')
    srdf_file = os.path.join(moveit_config_dir, 'config', 'my_robot.srdf')
    kinematics_file = os.path.join(moveit_config_dir, 'config', 'kinematics.yaml')
    controllers_file = os.path.join(moveit_config_dir, 'config', 'ros2_controllers.yaml')
    rviz_config_file = os.path.join(moveit_config_dir, 'config', 'moveit.rviz')

    # 读取 URDF 内容
    with open(urdf_file, 'r') as f:
        robot_description = f.read()
    with open(srdf_file, 'r') as f:
        robot_description_semantic = f.read()

    # robot_state_publisher 节点
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen'
    )

    # move_group 节点
    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        parameters=[
            {'robot_description': robot_description},
            {'robot_description_semantic': robot_description_semantic},
            {'robot_description_kinematics': kinematics_file},
            {'use_sim_time': False},
            controllers_file
        ],
        output='screen'
    )

    # RViz2 节点 - 关键：添加 env 参数
    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': False}],
        output='screen',
        env={
            'LD_LIBRARY_PATH': '/opt/ros/humble/opt/rviz_ogre_vendor/lib',
            'DISPLAY': ':0',
            'XDG_RUNTIME_DIR': os.environ.get('XDG_RUNTIME_DIR', '/tmp/runtime-rarebot')
        }
    )

    return LaunchDescription([
        robot_state_publisher,
        move_group,
        rviz2
    ])
