"""Start the RaspTank Pro: model, ros2_control hardware and all controllers.

On the PC, no hardware:   ros2 launch rasptank_bringup bringup.launch.py use_mock_hardware:=true
On the Pi:                ros2 launch rasptank_bringup bringup.launch.py rviz:=false

Drive:  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
Arm:    ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

CONTROLLERS = [
    'joint_state_broadcaster',
    'arm_controller',
    'gripper_controller',
    'camera_tilt_controller',
]


def generate_launch_description():
    description_pkg = FindPackageShare('rasptank_description')
    bringup_pkg = FindPackageShare('rasptank_bringup')

    use_mock_hardware = LaunchConfiguration('use_mock_hardware')
    robot_description = ParameterValue(
        Command([
            'xacro ', PathJoinSubstitution([description_pkg, 'urdf', 'rasptank.urdf.xacro']),
            ' use_mock_hardware:=', use_mock_hardware,
            ' gpio_chip:=', LaunchConfiguration('gpio_chip'),
        ]),
        value_type=str)

    controllers_file = PathJoinSubstitution([bringup_pkg, 'config', 'controllers.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument('use_mock_hardware', default_value='false',
                              description='true: no GPIO/I2C, runs anywhere'),
        DeclareLaunchArgument('gpio_chip', default_value='0',
                              description='gpiochip number for the motor pins'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}],
             output='screen'),

        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[controllers_file],
             remappings=[('~/robot_description', '/robot_description')],
             output='screen'),

        Node(package='controller_manager', executable='spawner',
             arguments=CONTROLLERS + ['--controller-manager', '/controller_manager'],
             output='screen'),

        # Drive controller listens on /cmd_vel (geometry_msgs/TwistStamped).
        Node(package='controller_manager', executable='spawner',
             arguments=['diff_drive_controller', '--controller-manager', '/controller_manager',
                        '--controller-ros-args',
                        '-r /diff_drive_controller/cmd_vel:=/cmd_vel'],
             output='screen'),

        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([description_pkg, 'rviz', 'drive.rviz'])],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
