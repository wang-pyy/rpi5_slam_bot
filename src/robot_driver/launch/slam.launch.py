#!/usr/bin/env python3
"""
SLAM Launch File for Raspberry Pi 5 Robot

This launch file starts:
1. RPLIDAR A1 driver (sllidar_ros2)
2. Robot driver node (motor control + IMU)
3. Static TF transforms (base_link -> laser, base_link -> imu_link)
4. SLAM Toolbox for mapping

Hardware:
- RPLIDAR A1 on /dev/ttyUSB0
- BNO055 IMU on I2C (0x28)
- Yahboom motor driver on I2C (0x16)
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Get package directories
    robot_driver_share = get_package_share_directory('robot_driver')
    sllidar_share = get_package_share_directory('sllidar_ros2')

    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    serial_port = LaunchConfiguration('serial_port', default='/dev/ttyUSB0')
    serial_baudrate = LaunchConfiguration('serial_baudrate', default='115200')
    frame_id = LaunchConfiguration('frame_id', default='laser')
    slam_params_file = LaunchConfiguration('slam_params_file',
        default=os.path.join(robot_driver_share, 'config', 'mapper_params.yaml'))
    enable_slam = LaunchConfiguration('enable_slam', default='true')

    # Declare launch arguments
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )

    declare_serial_port = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyUSB0',
        description='RPLIDAR serial port'
    )

    declare_serial_baudrate = DeclareLaunchArgument(
        'serial_baudrate',
        default_value='115200',
        description='RPLIDAR serial baudrate (A1: 115200)'
    )

    declare_frame_id = DeclareLaunchArgument(
        'frame_id',
        default_value='laser',
        description='LIDAR frame ID'
    )

    declare_slam_params = DeclareLaunchArgument(
        'slam_params_file',
        default_value=os.path.join(robot_driver_share, 'config', 'mapper_params.yaml'),
        description='SLAM Toolbox parameters file'
    )

    declare_enable_slam = DeclareLaunchArgument(
        'enable_slam',
        default_value='true',
        description='Enable SLAM Toolbox'
    )

    # RPLIDAR A1 Node
    rplidar_node = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        parameters=[{
            'serial_port': serial_port,
            'serial_baudrate': serial_baudrate,
            'frame_id': frame_id,
            'inverted': False,
            'angle_compensate': True,
            'scan_mode': 'Standard',  # A1 default mode
        }],
        output='screen'
    )

    # Robot Driver Node (motor control + IMU)
    # Motor driver uses /dev/i2c-2, IMU uses /dev/i2c-1
    driver_node = Node(
        package='robot_driver',
        executable='driver_node',
        name='driver_node',
        parameters=[{
            'motor_i2c_device': '/dev/i2c-2',  # Yahboom motor driver
            'imu_i2c_device': '/dev/i2c-1',    # BNO055 IMU
            'wheel_base': 0.15,                # Adjust based on your robot
            'max_linear_speed': 0.5,           # m/s
            'max_angular_speed': 2.0,          # rad/s
            'imu_publish_rate': 50,            # Hz
            'imu_frame_id': 'imu_link',
        }],
        output='screen'
    )

    # Static TF: base_link -> laser
    # Adjust translation (x, y, z) based on your LIDAR mounting position
    # Example: LIDAR mounted 5cm forward and 10cm above base_link center
    static_tf_base_to_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_laser',
        arguments=[
            '--x', '0.05',      # 5cm forward
            '--y', '0.0',       # centered
            '--z', '0.10',      # 10cm up
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'laser'
        ]
    )

    # Static TF: base_link -> imu_link
    # Adjust based on your IMU mounting position
    static_tf_base_to_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_imu',
        arguments=[
            '--x', '0.0',       # centered
            '--y', '0.0',       # centered
            '--z', '0.05',      # 5cm up
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'imu_link'
        ]
    )

    # Static TF: base_footprint -> base_link
    # base_footprint is on the ground, base_link is at robot center
    static_tf_footprint_to_base = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_footprint_base',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.03',      # Robot base height from ground
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_footprint',
            '--child-frame-id', 'base_link'
        ]
    )

    # Fake odometry publisher (since we don't have wheel encoders)
    # This publishes identity transform; SLAM will correct via scan matching
    # In production, consider using robot_localization with IMU
    fake_odom_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='fake_odom_publisher',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'odom',
            '--child-frame-id', 'base_footprint'
        ]
    )

    # SLAM Toolbox Node (Online Async mode for Raspberry Pi)
    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[
            slam_params_file,
            {'use_sim_time': use_sim_time}
        ],
        output='screen',
        condition=IfCondition(enable_slam)
    )

    # Create launch description
    ld = LaunchDescription()

    # Add launch arguments
    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_serial_port)
    ld.add_action(declare_serial_baudrate)
    ld.add_action(declare_frame_id)
    ld.add_action(declare_slam_params)
    ld.add_action(declare_enable_slam)

    # Add nodes
    ld.add_action(rplidar_node)
    ld.add_action(driver_node)
    ld.add_action(static_tf_base_to_laser)
    ld.add_action(static_tf_base_to_imu)
    ld.add_action(static_tf_footprint_to_base)
    ld.add_action(fake_odom_node)
    ld.add_action(slam_toolbox_node)

    return ld
