from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('resq_drone_perception'), 'config', 'perception.yaml')
    return LaunchDescription([
        Node(
            package='resq_drone_perception',
            executable='event_manager',
            name='resq_event_manager',
            output='screen',
            parameters=[cfg, {'use_sim_time': True}]
        ),
        Node(
            package='resq_drone_perception',
            executable='detector_stub',
            name='resq_detector_stub',
            output='screen',
            parameters=[{'auto_detection_enabled': False, 'use_sim_time': True}]
        ),
        Node(
            package='resq_drone_perception',
            executable='world_markers',
            name='resq_world_markers',
            output='screen',
            parameters=[{'use_sim_time': True}]
        ),
    ])
