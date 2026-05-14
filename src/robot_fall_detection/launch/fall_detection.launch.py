#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    robot_fall_detection_pkg = get_package_share_directory('robot_fall_detection')
    fall_detection_params = os.path.join(robot_fall_detection_pkg, 'config', 'fall_detection_params.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument('use_sim_time', default_value='true'))
    
    fall_detector_node = Node(
        package='robot_fall_detection',
        executable='fall_detector_node',
        name='fall_detector',
        output='screen',
        parameters=[fall_detection_params, {'use_sim_time': use_sim_time}],
        remappings=[
            ('/camera/image_raw', '/camera/image_raw'),
            ('/imu/data', '/imu/data'),
        ]
    )
    ld.add_action(fall_detector_node)
    return ld
