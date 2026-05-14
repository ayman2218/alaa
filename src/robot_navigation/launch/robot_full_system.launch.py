#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    robot_description_pkg = get_package_share_directory('robot_description')
    robot_navigation_pkg = get_package_share_directory('robot_navigation')
    
    robot_urdf = os.path.join(robot_description_pkg, 'urdf', 'robot.urdf')
    world_file = os.path.join(get_package_share_directory('robot_simulation'), 'worlds', 'robot_world.sdf')
    rviz_config = os.path.join(robot_navigation_pkg, 'rviz', 'nav2_default_view.rviz')
    
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    
    ld = LaunchDescription()
    
    with open(robot_urdf, 'r') as f:
        robot_description = f.read()
    
    # Gazebo Server
    gazebo_server = ExecuteProcess(
        cmd=['gazebo', '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so', world_file],
        output='screen'
    )
    ld.add_action(gazebo_server)
    
    # Spawn Robot
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-entity', 'mobile_robot', '-topic', 'robot_description', '-x', '0', '-y', '0', '-z', '0.1'],
        output='screen'
    )
    ld.add_action(TimerAction(period=3.0, actions=[spawn_robot]))
    
    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
        output='screen'
    )
    ld.add_action(robot_state_publisher)
    
    # Joint State Publisher
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )
    ld.add_action(joint_state_publisher)
    
    # RViz
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}]
    )
    ld.add_action(TimerAction(period=2.0, actions=[rviz_node]))
    
    return ld
