"""Caretta on the real robot: robot_state_publisher + ros2_control_node + controllers + twist_mux.

The motor board is the ESP32 on a serial line (caretta_hardware plugin).
  ros2 launch caretta_control hardware.launch.py
  ros2 launch caretta_control hardware.launch.py serial_port:=/dev/ttyUSB1

Lift the wheels for the first runs.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description_share = get_package_share_directory('caretta_description')
    control_share = get_package_share_directory('caretta_control')
    xacro_path = os.path.join(description_share, 'urdf', 'caretta.urdf.xacro')
    controllers_file = os.path.join(control_share, 'config', 'caretta_controllers.yaml')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_path, ' use_hardware:=true',
                 ' serial_port:=', LaunchConfiguration('serial_port'),
                 ' baud_rate:=', LaunchConfiguration('baud_rate'),
                 ' counts_per_rev:=', LaunchConfiguration('counts_per_rev')]),
        value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen',
    )

    # On Humble the controller_manager takes the URDF as a parameter
    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[{'robot_description': robot_description}, controllers_file],
        output='screen',
    )

    # same spawners and twist_mux as in Gazebo
    control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(control_share, 'launch', 'control.launch.py')),
        launch_arguments={'use_sim_time': 'false'}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0',
                              description='serial port of the ESP32 motor board'),
        DeclareLaunchArgument('baud_rate', default_value='115200'),
        DeclareLaunchArgument('counts_per_rev', default_value='2540',
                              description='encoder counts per wheel turn (measured)'),
        robot_state_publisher,
        control_node,
        control,
    ])
