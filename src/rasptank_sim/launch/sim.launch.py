"""Simulate the RaspTank Pro in Gazebo with the same controllers and IMU chain as the robot.

    ros2 launch rasptank_sim sim.launch.py              # Gazebo window and RViz
    ros2 launch rasptank_sim sim.launch.py gui:=false   # headless
    ros2 launch rasptank_sim sim.launch.py objects:=true   # camera, and objects to find

Drive (use_sim_time is needed, or the drive controller misjudges the command's age):
    ros2 run teleop_twist_keyboard teleop_twist_keyboard \
        --ros-args -p stamped:=true -p use_sim_time:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import (
    EnvironmentVariable, IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# Name: middle x and y, size x, y and z in m, colour. check_objects.py knows where their near sides are.
OBJECTS = {'red_box': (0.725, 0.10, 0.05, 0.05, 0.05, '0.8 0.05 0.05'),
           'green_box': (0.93, -0.15, 0.06, 0.06, 0.12, '0.05 0.6 0.1'),
           'blue_box': (1.34, 0.20, 0.08, 0.08, 0.08, '0.05 0.15 0.8'),
           'black_box': (0.83, -0.02, 0.06, 0.06, 0.10, '0.03 0.03 0.03')}


def coloured_box(name, x, y, sx, sy, sz, colour):
    shape = f'<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
    sdf = (f'<sdf version="1.9"><model name="{name}"><static>true</static><link name="link">'
           f'<collision name="c">{shape}</collision><visual name="v">{shape}<material>'
           f'<ambient>{colour} 1</ambient><diffuse>{colour} 1</diffuse></material></visual></link></model></sdf>')
    return Node(package='ros_gz_sim', executable='create', name=f'create_{name}',
                arguments=['-string', sdf, '-name', name, '-x', str(x), '-y', str(y), '-z', str(sz / 2)],
                condition=IfCondition(LaunchConfiguration('objects')), output='screen')


def generate_launch_description():
    gui = LaunchConfiguration('gui')
    objects = IfCondition(LaunchConfiguration('objects'))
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
        DeclareLaunchArgument('objects', default_value='false',
                              description='Simulate the camera, and find objects with it'),
        DeclareLaunchArgument('find_method', default_value='both',
                              description='How to find them: floor, narrow, colour or both (floor and colour)'),
        DeclareLaunchArgument('world', default_value=PathJoinSubstitution(
            [FindPackageShare('rasptank_sim'), 'worlds', 'arena.sdf'])),

        # Keep Gazebo's own traffic on this machine. Otherwise it goes out through the network card,
        # where a firewall such as ufw blocks it and nothing finds the simulator.
        SetEnvironmentVariable('GZ_IP', EnvironmentVariable('GZ_IP', default_value='127.0.0.1')),

        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']),
            launch_arguments={
                'gz_args': [IfElseSubstitution(gui, '-r ', '-r -s --headless-rendering '),
                            LaunchConfiguration('world')],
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

        Node(package='ros_gz_bridge', executable='parameter_bridge', name='camera_bridge',
             arguments=['/sim/camera@sensor_msgs/msg/Image[gz.msgs.Image',
                        '/sim/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'],
             remappings=[('/sim/camera', '/camera/image_raw'), ('/sim/camera_info', '/camera/camera_info')],
             condition=objects, output='screen'),
        *[coloured_box(name, *v) for name, v in OBJECTS.items()],
        Node(package='rasptank_bringup', executable='find_objects.py', name='find_objects',
             parameters=[PathJoinSubstitution(
                 [FindPackageShare('rasptank_bringup'), 'config', 'find_objects.yaml']),
                 {'method': LaunchConfiguration('find_method'), 'compressed': False, 'use_sim_time': True}],
             remappings=[('image', '/camera/image_raw'), ('camera_info', '/camera/camera_info')],
             condition=objects, output='screen'),

        # Gazebo provides the controller manager; everything else is the normal bringup.
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('rasptank_bringup'), 'launch', 'bringup.launch.py']),
            launch_arguments={'use_sim': 'true', 'rviz': gui,
                              'heading_hold': LaunchConfiguration('heading_hold'),
                              'obstacle_stop': LaunchConfiguration('obstacle_stop'),
                              'raw_track_duty': LaunchConfiguration('raw_track_duty')}.items()),
    ])
