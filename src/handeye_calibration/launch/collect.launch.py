import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='handeye_calibration',
            executable='collect_data',
            name='handeye_collector',
            output='screen'
        )
    ])
