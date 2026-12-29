"""Start the RaspTank Pro: model, ros2_control hardware and all controllers.

On the PC, no hardware:   ros2 launch rasptank_bringup bringup.launch.py use_mock_hardware:=true
On the Pi:                ros2 launch rasptank_bringup bringup.launch.py

Drive:  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
Arm:    ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller
"""
import subprocess

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    AndSubstitution, Command, EnvironmentVariable, IfElseSubstitution, LaunchConfiguration,
    NotSubstitution, OrSubstitution, PathJoinSubstitution)
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

CONTROLLERS = [
    'joint_state_broadcaster',
    'arm_controller',
    'gripper_controller',
    'camera_tilt_controller',
]


def ultrasonic_service_on():
    """Whether the service from tools/install_services.sh runs. Only one program can use the pins."""
    try:
        state = subprocess.run(['systemctl', 'is-active', 'rasptank-ultrasonic'],
                               capture_output=True, text=True, timeout=5).stdout.strip()
    except (OSError, subprocess.TimeoutExpired):
        return False
    return state in ('active', 'activating')


def rviz_installed():
    """Not on the Pi. Trying to start it there stops the launch halfway and leaves programs running."""
    try:
        get_package_prefix('rviz2')
    except PackageNotFoundError:
        return False
    return True


def generate_launch_description():
    description_pkg = FindPackageShare('rasptank_description')
    bringup_pkg = FindPackageShare('rasptank_bringup')

    use_mock_hardware = LaunchConfiguration('use_mock_hardware')
    use_imu = LaunchConfiguration('use_imu')
    use_sim = LaunchConfiguration('use_sim')
    raw_track_duty = LaunchConfiguration('raw_track_duty')
    # These need an IMU that sees the robot turn, which the mock one doesn't.
    use_ekf = AndSubstitution(use_imu, NotSubstitution(use_mock_hardware))
    heading_hold = AndSubstitution(
        AndSubstitution(LaunchConfiguration('heading_hold'), use_ekf),
        NotSubstitution(raw_track_duty))  # it would disturb the track calibration
    # Commands arrive on /cmd_vel and pass through obstacle_stop, then heading_hold. Either can be off.
    obstacle_stop = AndSubstitution(
        LaunchConfiguration('obstacle_stop'), NotSubstitution(raw_track_duty))
    checked_cmd = IfElseSubstitution(obstacle_stop, '/cmd_vel_checked', '/cmd_vel')
    controllers_file = PathJoinSubstitution([bringup_pkg, 'config', 'controllers.yaml'])
    robot_description = ParameterValue(
        Command([
            'xacro ', PathJoinSubstitution([description_pkg, 'urdf', 'rasptank.urdf.xacro']),
            ' use_mock_hardware:=', use_mock_hardware,
            ' gpio_chip:=', LaunchConfiguration('gpio_chip'),
            ' use_imu:=', use_imu,
            ' use_sim:=', use_sim,
            ' raw_track_duty:=', raw_track_duty,
            ' controllers_file:=', controllers_file,
        ]),
        value_type=str)

    imu_file = PathJoinSubstitution([bringup_pkg, 'config', 'imu.yaml'])

    drive_spawner = Node(package='controller_manager', executable='spawner',
        arguments=['diff_drive_controller', '--controller-manager', '/controller_manager',
                   # With "=", or the spawner takes -p for an option of its own.
                   ['--controller-ros-args=-r /diff_drive_controller/cmd_vel:=', IfElseSubstitution(
                       heading_hold, '/diff_drive_controller/cmd_vel', checked_cmd)],
                   ['--controller-ros-args=-p enable_odom_tf:=', IfElseSubstitution(use_ekf, 'false', 'true')]],
        output='screen')
    imu_spawner = Node(package='controller_manager', executable='spawner',
        arguments=['imu_sensor_broadcaster', '--controller-manager', '/controller_manager',
                   '--controller-ros-args',
                   '-r /imu_sensor_broadcaster/imu:=/imu/data_raw'],
        condition=IfCondition(use_imu),
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('use_mock_hardware', default_value='false',
                              description='true: no GPIO/I2C, runs anywhere'),
        DeclareLaunchArgument('gpio_chip', default_value='0',
                              description='gpiochip number for the motor pins'),
        DeclareLaunchArgument('use_imu', default_value='true',
                              description='false: run without the MPU6050'),
        DeclareLaunchArgument('heading_hold', default_value='true',
                              description='Correct veering and under-turning with the IMU '
                                          '(always off with mock hardware)'),
        DeclareLaunchArgument('obstacle_stop', default_value='true',
                              description='Stop before obstacles seen by the ultrasonic sensor. Without '
                                          'its readings, the robot does not drive forwards'),
        DeclareLaunchArgument('raw_track_duty', default_value='false',
                              description='true: no friction compensation, for calibrate_tracks.py'),
        DeclareLaunchArgument('use_sim', default_value='false',
                              description='Set by rasptank_sim: Gazebo runs the controllers'),
        DeclareLaunchArgument('use_camera',
                              default_value=NotSubstitution(
                                  OrSubstitution(use_mock_hardware, use_sim)),
                              description='Start the Pi camera. Default: only on real hardware'),
        DeclareLaunchArgument('find_objects', default_value='false',
                              description='Find objects on the floor with the camera'),
        DeclareLaunchArgument('find_method', default_value='floor',
                              description='How to find them: floor, narrow, colour or both (floor and colour)'),
        DeclareLaunchArgument('use_ultrasonic',
                              default_value='false' if ultrasonic_service_on() else NotSubstitution(use_sim),
                              description='Start the ultrasonic rangefinder. Default: not in simulation, '
                                          'or when its service already runs'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Start RViz, if it is installed'),

        SetParameter('use_sim_time', use_sim),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}],
             output='screen'),

        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[controllers_file],
             remappings=[('~/robot_description', '/robot_description')],
             condition=UnlessCondition(use_sim),
             output='screen'),

        Node(package='controller_manager', executable='spawner',
             arguments=CONTROLLERS + ['--controller-manager', '/controller_manager'],
             output='screen'),

        Node(package='rasptank_control', executable='obstacle_stop', name='obstacle_stop',
             parameters=[PathJoinSubstitution([bringup_pkg, 'config', 'obstacle_stop.yaml'])],
             remappings=[('cmd_vel', '/cmd_vel'),
                         ('cmd_vel_out', '/cmd_vel_checked'),
                         ('range', '/ultrasonic/range')],
             condition=IfCondition(obstacle_stop),
             output='screen'),
        Node(package='rasptank_control', executable='heading_hold', name='heading_hold',
             parameters=[PathJoinSubstitution([bringup_pkg, 'config', 'heading_hold.yaml'])],
             remappings=[('cmd_vel', checked_cmd),
                         ('cmd_vel_out', '/diff_drive_controller/cmd_vel'),
                         ('imu', '/imu/data')],
             condition=IfCondition(heading_hold),
             output='screen'),
        drive_spawner,

        # IMU: raw data -> gyro bias removed (learned while the robot is at rest) -> roll/pitch.
        # Only once the drive controller runs: gyro_bias needs to hear that the tracks are stopped.
        RegisterEventHandler(OnProcessExit(target_action=drive_spawner, on_exit=[imu_spawner])),
        Node(package='rasptank_control', executable='gyro_bias', name='gyro_bias',
             parameters=[imu_file],
             remappings=[('imu', '/imu/data_raw'),
                         ('odom', '/diff_drive_controller/odom'),
                         ('imu_unbiased', '/imu/data_unbiased'),
                         ('bias', '/imu/gyro_bias')],
             condition=IfCondition(use_imu),
             output='screen'),
        Node(package='imu_filter_madgwick', executable='imu_filter_madgwick_node',
             name='imu_filter_madgwick', parameters=[imu_file],
             remappings=[('imu/data_raw', '/imu/data_unbiased'),
                         ('imu/data', '/imu/data')],
             condition=IfCondition(use_imu),
             output='screen'),

        # Track speed + gyro -> /odometry/filtered and TF odom -> base_footprint.
        # Without it, the drive controller publishes that TF from the tracks alone.
        Node(package='robot_localization', executable='ekf_node', name='ekf_odom',
             parameters=[PathJoinSubstitution([bringup_pkg, 'config', 'ekf.yaml'])],
             condition=IfCondition(use_ekf),
             output='screen'),

        Node(package='rasptank_hardware', executable='ultrasonic_node', name='ultrasonic',
             parameters=[{'mock_hardware': ParameterValue(use_mock_hardware, value_type=bool),
                          'gpio_chip': ParameterValue(
                              LaunchConfiguration('gpio_chip'), value_type=int)}],
             condition=IfCondition(LaunchConfiguration('use_ultrasonic')),
             output='screen'),

        # Prefers the libcamera built by tools/build_libcamera_pi.sh over the packaged one.
        Node(package='camera_ros', executable='camera_node', name='camera',
             parameters=[PathJoinSubstitution([bringup_pkg, 'config', 'camera.yaml'])],
             additional_env={'LD_LIBRARY_PATH': [
                 EnvironmentVariable('HOME'), '/libcamera_rpi/lib:',
                 EnvironmentVariable('LD_LIBRARY_PATH', default_value='')]},
             condition=IfCondition(LaunchConfiguration('use_camera')),
             output='screen'),

        Node(package='rasptank_bringup', executable='find_objects.py', name='find_objects',
             parameters=[PathJoinSubstitution([bringup_pkg, 'config', 'find_objects.yaml']),
                         {'method': LaunchConfiguration('find_method')}],
             remappings=[('image/compressed', '/camera/image_raw/compressed'),
                         ('camera_info', '/camera/camera_info')],
             condition=IfCondition(LaunchConfiguration('find_objects')),
             output='screen'),

        *([Node(package='rviz2', executable='rviz2',
                arguments=['-d', PathJoinSubstitution([description_pkg, 'rviz', 'drive.rviz'])],
                condition=IfCondition(LaunchConfiguration('rviz')))] if rviz_installed() else []),
    ])
