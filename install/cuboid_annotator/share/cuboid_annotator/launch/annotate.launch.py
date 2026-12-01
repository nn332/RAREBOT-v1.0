import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        ExecuteProcess(
            cmd=[
                'python3', '-m', 'cuboid_annotator.cuboid_annotator_node',
                '--ros-args',
                '-p', 'image_path:="/home/rarebot/ros2_ws/src/cuboid_annotator/pictures/pic.jpg"',
                '-p', 'camera_matrix:="920.0,0.0,640.0,0.0,920.0,360.0,0.0,0.0,1.0"',
                '-p', 'dist_coeffs:="-0.05,0.01,0.001,0.002,0.0"',
                '-p', 'object_width:=0.118',
                '-p', 'object_height:=0.123',
                '-p', 'object_depth:=0.067',
                '-p', 'output_path:="/home/rarebot/ros2_ws/cuboid_annotation_results.json"'
            ],
            output='screen'
        )
    ])
