#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    robot_description_pkg = get_package_share_directory('robot_description')
    robot_navigation_pkg = get_package_share_directory('robot_navigation')
    
    robot_urdf = os.path.join(robot_description_pkg, 'urdf', 'robot.urdf')
    rviz_config = os.path.join(robot_navigation_pkg, 'rviz', 'nav2_default_view.rviz')
    
    ld = LaunchDescription()
    
    with open(robot_urdf, 'r') as f:
        robot_description = f.read()
    
    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
        output='screen'
    )
    ld.add_action(robot_state_publisher)
    
    # RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': False}]
    )
    ld.add_action(rviz_node)
    
    return ld
