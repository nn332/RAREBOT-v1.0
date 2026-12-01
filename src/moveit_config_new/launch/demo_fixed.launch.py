from launch import LaunchDescription
from launch.actions import ExecuteProcess
import os

def generate_launch_description():
    # 复制当前终端的所有环境变量
    env = os.environ.copy()
    # 确保 Ogre 库路径存在（如需要）
    if 'LD_LIBRARY_PATH' not in env or '/opt/ros/humble/opt/rviz_ogre_vendor/lib' not in env['LD_LIBRARY_PATH']:
        env['LD_LIBRARY_PATH'] = '/opt/ros/humble/opt/rviz_ogre_vendor/lib:' + env.get('LD_LIBRARY_PATH', '')
    
    return LaunchDescription([
        ExecuteProcess(
            cmd=['ros2', 'launch', 'moveit_config_new', 'demo.launch.py'],
            output='screen',
            env=env,
            shell=True
        )
    ])
