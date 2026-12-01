

"""
slam_bringup_launch.py
Brings up: RPLIDAR A1 (via official launch file, avoids param-underspecification crash)
           MPU6050 -> Madgwick filter
           robot_localization EKF (fuses both) -> /odometry/filtered
           SLAM Toolbox (online async)

Usage:
  ros2 launch robot_slam_bringup slam_bringup_launch.py
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    # ---- EDIT THESE to match your physical robot ----
    laser_offset = ['0.13', '0', '0.18', '0', '0', '0']   # x y z roll pitch yaw, base_link -> laser_frame
    imu_offset   = ['0.15', '0', '0.15', '0', '0', '0']    # x y z roll pitch yaw, base_link -> imu_link

    bringup_share = get_package_share_directory('robot_slam_bringup')
    ekf_yaml = os.path.join(bringup_share, 'config', 'ekf.yaml')
    imu_filter_yaml = os.path.join(bringup_share, 'config', 'imu_filter.yaml')
    slam_yaml = os.path.join(bringup_share, 'config', 'mapper_params_online_async.yaml')

    rplidar_share = get_package_share_directory('rplidar_ros')
    rplidar_launch = os.path.join(rplidar_share, 'launch', 'rplidar_a1_launch.py')

    return LaunchDescription([

        # --- Static TF: base_link -> laser_frame ---
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_laser_tf',
            arguments=laser_offset + ['base_link', 'laser_frame'],
        ),

        # --- Static TF: base_link -> imu_link ---
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_imu_tf',
            arguments=imu_offset + ['base_link', 'imu_link'],
        ),

        # --- RPLIDAR A1: include the OFFICIAL launch file, not a bare Node ---
        # A bare Node() here with only a couple of parameters set is what caused
        # "*** buffer overflow detected ***" — the SDK layer needs channel_type,
        # scan_mode, serial_baudrate, inverted, and angle_compensate all set
        # explicitly, and this launch file already does that correctly.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rplidar_launch),
            launch_arguments={
                'serial_port': '/dev/ttyUSB0',   # <-- your lidar's actual port
                'frame_id': 'laser_frame',
            }.items(),
        ),

        # --- MPU6050 driver: /imu/data_raw ---
        Node(
            package='mpu6050_driver',
            executable='mpu6050_node',
            name='mpu6050_node',
            parameters=[{
                'i2c_bus': 7,          # <-- set this to whichever bus your visualizer script printed
                'i2c_addr': 0x68,
                'frame_id': 'imu_link',
                'publish_rate': 50.0,
                'calibrate_samples': 200,
            }],
            output='screen',
        ),

        # --- Madgwick filter: /imu/data_raw -> /imu/data ---
        Node(
            package='imu_filter_madgwick',
            executable='imu_filter_madgwick_node',
            name='imu_filter_madgwick',
            parameters=[imu_filter_yaml],
            remappings=[
                ('imu/data_raw', '/imu/data_raw'),
                ('imu/data', '/imu/data'),
            ],
            output='screen',
        ),

        # --- RF2O laser odometry: /scan -> /odom ---
        Node(
            package='rf2o_laser_odometry',
            executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry',
            parameters=[{
                'laser_scan_topic': '/scan',
                'odom_topic': '/odom',
                'publish_tf': False,       # EKF will own odom->base_link
                'base_frame_id': 'base_link',
                'odom_frame_id': 'odom',
                'init_pose_from_topic': '',
                'freq': 20.0,
            }],
            output='screen',
        ),

        # --- EKF: fuses /odom + /imu/data -> /odometry/filtered, odom->base_link TF ---
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            parameters=[ekf_yaml],
            output='screen',
        ),

        # --- SLAM Toolbox: /scan + odom->base_link TF -> map ---
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            parameters=[slam_yaml],
            output='screen',
        ),
    ])
