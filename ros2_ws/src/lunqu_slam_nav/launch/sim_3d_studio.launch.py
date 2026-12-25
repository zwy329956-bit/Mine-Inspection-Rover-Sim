"""One-command 3D Visual Studio Launch: Gazebo Harmonic 3D GUI + RViz2 3D (RobotModel, TF, Scan, Map) + Patrol + Safety + Agent."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_share = get_package_share_directory("lunqu_slam_nav")
    rviz_cfg = os.path.join(nav_share, "config", "rviz_mine.rviz")

    scenario = LaunchConfiguration("scenario")
    enable_patrol = LaunchConfiguration("enable_patrol")
    enable_rviz = LaunchConfiguration("enable_rviz")
    headless = LaunchConfiguration("headless")

    full_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_share, "launch", "full_mine_sim.launch.py")),
        launch_arguments={
            "scenario": scenario,
            "headless": headless,
            "slam_mode": "fusion",
            "enable_nav2": "false",
            "enable_agent": "true",
            "enable_http_bridge": "true",
            "enable_safety": "true",
            "enable_patrol": enable_patrol,
        }.items(),
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="lunqu_rviz_3d",
        condition=IfCondition(enable_rviz),
        output="screen",
        arguments=["-d", rviz_cfg],
        parameters=[{"use_sim_time": True}],
    )

    foxglove = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="lunqu_foxglove_bridge",
        output="screen",
        parameters=[{"port": 8765, "use_sim_time": True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="complex_oil_rock"),
        DeclareLaunchArgument("enable_patrol", default_value="true"),
        DeclareLaunchArgument("enable_rviz", default_value="true"),
        DeclareLaunchArgument("headless", default_value="false"),
        full_sim,
        rviz2,
        foxglove,
    ])
