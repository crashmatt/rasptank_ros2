"""Simulate the RaspTank Pro in Gazebo with the same controllers and IMU chain as the robot.

    ros2 launch rasptank_sim sim.launch.py              # Gazebo window and RViz
    ros2 launch rasptank_sim sim.launch.py gui:=false   # headless

Drive (use_sim_time is needed, or the drive controller misjudges the command's age):
    ros2 run teleop_twist_keyboard teleop_twist_keyboard \
        --ros-args -p stamped:=true -p use_sim_time:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.substitutions import (
    EnvironmentVariable, IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gui = LaunchConfiguration('gui')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='Show the Gazebo window and RViz'),
        DeclareLaunchArgument('ideal_tracks', default_value='false',
                              description='true: no stiction, belts run at the commanded speed'),
        DeclareLaunchArgument('heading_hold', default_value='true',
                              description='Correct veering and under-turning with the IMU'),
        DeclareLaunchArgument('obstacle_stop', default_value='true',
                              description='Stop before obstacles seen by the ultrasonic sensor'),
        DeclareLaunchArgument('raw_track_duty', default_value='false',
                              description='true: for calibrate_tracks.py (see bringup)'),
        DeclareLaunchArgument('world', default_value=PathJoinSubstitution(
            [FindPackageShare('rasptank_sim'), 'worlds', 'arena.sdf'])),

        # Keep Gazebo's own traffic on this machine. Otherwise it goes out through the network card,
        # where a firewall such as ufw blocks it and nothing finds the simulator.
        SetEnvironmentVariable('GZ_IP', EnvironmentVariable('GZ_IP', default_value='127.0.0.1')),

        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']),
            launch_arguments={
                'gz_args': [IfElseSubstitution(gui, '-r ', '-r -s --headless-rendering '), LaunchConfiguration('world')],
                'on_exit_shutdown': 'true',
            }.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                        '/sim/ultrasonic@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                        '/sim/left_belt_speed@std_msgs/msg/Float64]gz.msgs.Double',
                        '/sim/right_belt_speed@std_msgs/msg/Float64]gz.msgs.Double'],
             output='screen'),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description', '-name', 'rasptank', '-z', '0.002'],
             output='screen'),

        # Controller output -> motor and track friction -> belt speeds in Gazebo.
        Node(package='rasptank_sim', executable='track_motors', name='track_motors',
             parameters=[PathJoinSubstitution(
                 [FindPackageShare('rasptank_sim'), 'config', 'track_motors.yaml']),
                 {'ideal': ParameterValue(LaunchConfiguration('ideal_tracks'), value_type=bool),
                  'use_sim_time': True}],
             output='screen'),

        Node(package='rasptank_sim', executable='scan_to_range', output='screen'),

        # Gazebo provides the controller manager; everything else is the normal bringup.
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('rasptank_bringup'), 'launch', 'bringup.launch.py']),
            launch_arguments={'use_sim': 'true', 'rviz': gui,
                              'heading_hold': LaunchConfiguration('heading_hold'),
                              'obstacle_stop': LaunchConfiguration('obstacle_stop'),
                              'raw_track_duty': LaunchConfiguration('raw_track_duty')}.items()),
    ])
