from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('resq_drone_control'), 'config', 'control.yaml')
    return LaunchDescription([
        Node(
            package='resq_drone_control',
            executable='control_node',
            name='resq_drone_control_node',
            output='screen',
            parameters=[cfg, {'use_sim_time': True}]
        )
    ])
