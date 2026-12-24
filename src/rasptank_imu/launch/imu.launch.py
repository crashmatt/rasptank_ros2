"""
Launch file for the IMU node.

Can be used standalone or included in the main bringup.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Generate launch description."""
    
    # Arguments
    use_mock = DeclareLaunchArgument(
        "use_mock_hardware",
        default_value="false",
        description="Use mock hardware (for testing without sensor)",
    )
    publish_rate = DeclareLaunchArgument(
        "publish_rate",
        default_value="100",
        description="IMU publish rate (Hz)",
    )
    accel_range = DeclareLaunchArgument(
        "accel_range",
        default_value="4G",
        description="Accelerometer range (2G/4G/8G/16G)",
    )
    gyro_range = DeclareLaunchArgument(
        "gyro_range",
        default_value="500DEG",
        description="Gyroscope range (250DEG/500DEG/1000DEG/2000DEG)",
    )
    filter_bw = DeclareLaunchArgument(
        "filter_bandwidth",
        default_value="42Hz",
        description="Digital filter bandwidth (256Hz/188Hz/98Hz/42Hz/20Hz/10Hz/5Hz)",
    )

    # IMU node
    imu_node = Node(
        package="rasptank_imu",
        executable="imu_node",
        name="imu_node",
        output="screen",
        parameters=[
            {"use_mock_hardware": LaunchConfiguration("use_mock_hardware")},
            {"publish_rate": LaunchConfiguration("publish_rate")},
            {"accel_range": LaunchConfiguration("accel_range")},
            {"gyro_range": LaunchConfiguration("gyro_range")},
            {"filter_bandwidth": LaunchConfiguration("filter_bandwidth")},
            {"frame_id": "imu_link"},
        ],
    )

    return LaunchDescription(
        [
            use_mock,
            publish_rate,
            accel_range,
            gyro_range,
            filter_bw,
            imu_node,
        ]
    )
