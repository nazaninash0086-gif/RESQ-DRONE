from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('resq_emergency_dashboard'), 'config', 'dashboard.yaml')
    return LaunchDescription([
        Node(
            package='resq_emergency_dashboard',
            executable='dashboard',
            name='resq_emergency_dashboard',
            output='screen',
            parameters=[cfg, {'use_sim_time': True}]
        )
    ])
