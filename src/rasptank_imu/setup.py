from setuptools import setup
import os
from glob import glob

package_name = 'rasptank_imu'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob(os.path.join('launch', '*launch.py'))),
        ('share/' + package_name + '/config', glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='crashmatt',
    maintainer_email='noreply@example.com',
    description='ROS2 IMU node for Adeept RaspTank Pro MPU6050',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'imu_node = rasptank_imu.imu_node:main',
        ],
    },
)
