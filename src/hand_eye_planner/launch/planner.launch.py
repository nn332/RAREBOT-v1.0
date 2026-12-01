from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    share = get_package_share_directory('hand_eye_planner')
    return LaunchDescription([
        Node(
            package='hand_eye_planner',
            executable='planner',
            name='hand_eye_planner',
            output='screen',
            parameters=[os.path.join(share, 'config', 'all.yaml')],
        ),
    ])
