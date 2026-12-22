"""Caretta on the real robot: ros2_control + LiDAR + EKF, in one launch file.

  ros2 launch caretta_bringup robot.launch.py
  ros2 launch caretta_bringup robot.launch.py serial_port:=/dev/ttyUSB1   (ESP32 on another port)
  ros2 launch caretta_bringup robot.launch.py lidar:=false               (no LiDAR)
  ros2 launch caretta_bringup robot.launch.py lidar_port:=/dev/serial/by-id/usb-1a86_...   (LiDAR port)

Starts:
  caretta_control/hardware.launch.py           robot_state_publisher, ros2_control (ESP32), controllers, twist_mux
  lslidar_driver_node                          LSLiDAR N10 -> /scan_raw (settings in config/lidar.yaml)
  scan_resampler                               /scan_raw -> /scan with a fixed number of readings (slam_toolbox
                                               rejects scans whose size changes, and the N10's size does)
  caretta_localization/localization.launch.py  EKF -> TF odom -> caretta_base_footprint
SLAM and Nav2 are started separately (caretta_navigation).

Lift the wheels for the first runs.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    control_launch = os.path.join(
        get_package_share_directory('caretta_control'), 'launch', 'hardware.launch.py')
    localization_launch = os.path.join(
        get_package_share_directory('caretta_localization'), 'launch', 'localization.launch.py')
    lidar_params = os.path.join(
        get_package_share_directory('caretta_bringup'), 'config', 'lidar.yaml')

    # motors: ESP32 over serial, controllers, twist_mux
    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(control_launch),
        launch_arguments={'serial_port': LaunchConfiguration('serial_port')}.items(),
    )

    # LiDAR: the driver publishes the raw scans, the resampler gives them a fixed size on /scan.
    # name must match the top key in config/lidar.yaml, or the driver runs with its defaults
    lidar = GroupAction(
        condition=IfCondition(LaunchConfiguration('lidar')),
        actions=[
            Node(
                package='lslidar_driver',
                executable='lslidar_driver_node',
                name='lslidar_driver_node',
                parameters=[lidar_params, {'serial_port_': LaunchConfiguration('lidar_port')}],
                output='screen',
            ),
            Node(
                package='caretta_bringup',
                executable='scan_resampler.py',
                name='scan_resampler',
                parameters=[{'num_readings': ParameterValue(
                    LaunchConfiguration('scan_readings'), value_type=int)}],
                output='screen',
            ),
        ],
    )

    # EKF: wheel odometry (+ IMU once connected) -> odom -> caretta_base_footprint
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(localization_launch),
        launch_arguments={'use_sim_time': 'false'}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0',
                              description='serial port of the ESP32 motor board'),
        DeclareLaunchArgument('lidar', default_value='true', description='start the LiDAR'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyACM0',
                              description='serial port of the LiDAR; /dev/serial/by-id/... does not '
                                          'change with the plug order'),
        DeclareLaunchArgument('scan_readings', default_value='360',
                              description='readings per /scan after resampling (below the ~447 the N10 gives per turn)'),
        hardware,
        lidar,
        localization,
    ])
