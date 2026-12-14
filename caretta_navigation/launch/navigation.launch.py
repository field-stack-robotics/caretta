"""Caretta navigation: AMCL on the saved map + Nav2 (go to a goal on its own).

  ros2 launch caretta_navigation navigation.launch.py use_sim_time:=true   (RViz; rviz:=false to skip)
  other map: map:=/path/to/map.yaml   (default: maps/caretta_house.yaml)
  no map:    use_map:=false   (no map_server/AMCL; Nav2 in the odom frame, config/nav2_odom.yaml)

Give a goal in RViz with "2D Goal Pose". Keyboard teleop (/cmd_vel_teleop) always wins over Nav2
(/cmd_vel) in twist_mux, and /e_stop stops both.
Starts amcl.launch.py itself: do NOT run it together with amcl.launch.py or slam.launch.py.
Settings: config/nav2.yaml (Nav2), config/amcl.yaml (AMCL), config/nav2_odom.yaml (use_map:=false)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    navigation_share = get_package_share_directory('caretta_navigation')
    nav2_config = os.path.join(navigation_share, 'config', 'nav2.yaml')
    nav2_odom_config = os.path.join(navigation_share, 'config', 'nav2_odom.yaml')
    default_map = os.path.join(navigation_share, 'maps', 'caretta_house.yaml')
    rviz_config = os.path.join(navigation_share, 'rviz', 'navigation.rviz')
    amcl_launch = os.path.join(navigation_share, 'launch', 'amcl.launch.py')
    nav2_launch = os.path.join(get_package_share_directory('nav2_bringup'),
                               'launch', 'navigation_launch.py')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_map = LaunchConfiguration('use_map')
    # use_map:=false -> no map frame: Nav2 params and RViz Fixed Frame switch to odom
    nav2_params = PythonExpression(
        ["'", nav2_config, "' if '", use_map, "' == 'true' else '", nav2_odom_config, "'"])
    fixed_frame = PythonExpression(["'map' if '", use_map, "' == 'true' else 'odom'"])

    # where am I: map_server + AMCL (RViz is started below, not there).
    # GroupAction scopes the include: without it, its rviz:=false leaks out and turns off our RViz.
    amcl = GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(amcl_launch),
        launch_arguments={'use_sim_time': use_sim_time,
                          'map': LaunchConfiguration('map'),
                          'rviz': 'false'}.items(),
    )], condition=IfCondition(use_map))

    # how do I get there: planner, controller, costmaps, behavior tree, recoveries (our nav2.yaml)
    nav2 = GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch),
        launch_arguments={'use_sim_time': use_sim_time,
                          'params_file': nav2_params,
                          'autostart': 'true'}.items(),
    )])

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config, '-f', fixed_frame],   # -f: goals are sent in this frame
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='true in Gazebo (use the /clock topic)'),
        DeclareLaunchArgument('map', default_value=default_map,
                              description='map yaml file (from map_saver_cli)'),
        DeclareLaunchArgument('use_map', default_value='true',
                              description='false: no saved map/AMCL, navigate in the odom frame'),
        DeclareLaunchArgument('rviz', default_value='true', description='start RViz'),
        amcl,
        nav2,
        rviz,
    ])
