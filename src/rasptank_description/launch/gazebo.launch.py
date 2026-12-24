"""
Gazebo simulation for the RaspTank Pro robot.

Usage:
    ros2 launch rasptank_description gazebo.launch.py
    
In another terminal:
    ros2 launch rasptank_bringup bringup.launch.py use_mock_hardware:=true rviz:=true

This simulates the robot in Gazebo while allowing you to test with mock hardware.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    # Paths
    pkg_description = FindPackageShare('rasptank_description')
    pkg_gazebo_ros = FindPackageShare('gazebo_ros')
    
    # Arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    world_file = LaunchConfiguration('world', default=
        PathJoinSubstitution([pkg_description, 'worlds', 'empty_table.world']))
    
    # Robot description
    robot_description = ParameterValue(
        Command(['xacro ', 
                 PathJoinSubstitution([pkg_description, 'urdf', 'rasptank.urdf.xacro']),
                 ' use_mock_hardware:=true']),
        value_type=str)

    # Gazebo server
    gzserver = ExecuteProcess(
        cmd=['gazebo', '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so',
             LaunchConfiguration('world')],
        output='screen')

    # Gazebo client
    gzclient = ExecuteProcess(
        cmd=['gazebo', '--verbose', '-c'],
        output='screen')

    return LaunchDescription([
        # Arguments
        DeclareLaunchArgument('world', default_value=str(world_file),
                              description='Gazebo world file'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use simulation time'),
        
        # Gazebo
        gzserver,
        gzclient,
        
        # Robot state publisher
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description,
                          'use_sim_time': use_sim_time}]),
        
        # Spawn robot in Gazebo
        Node(package='gazebo_ros', executable='spawn_entity.py',
             arguments=['-topic', 'robot_description',
                       '-entity', 'rasptank'],
             parameters=[{'use_sim_time': use_sim_time}],
             output='screen'),
    ])
