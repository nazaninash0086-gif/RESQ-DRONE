from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('resq_mission_manager'), 'config', 'mission.yaml')
    return LaunchDescription([
        Node(
            package='resq_mission_manager',
            executable='mission_manager',
            name='resq_mission_manager',
            output='screen',
            parameters=[cfg, {'use_sim_time': True}]
        )
    ])
