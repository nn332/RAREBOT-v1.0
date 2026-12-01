from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='robot_kinematics',
            executable='fk_node.py',
            name='fk_node',
            output='screen'
        ),
        Node(
            package='robot_kinematics',
            executable='ik_node.py',
            name='ik_node',
            output='screen'
        )
    ])
