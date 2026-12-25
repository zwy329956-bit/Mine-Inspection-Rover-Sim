"""Launch robot_localization EKF + Nav2 autonomous obstacle & semantic-hazard avoidance."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_share = get_package_share_directory("lunqu_slam_nav")
    nav2_share = get_package_share_directory("nav2_bringup")

    ekf_config = os.path.join(nav_share, "config", "ekf_odom_imu.yaml")
    nav2_params = os.path.join(nav_share, "config", "nav2_params.yaml")
    autostart = LaunchConfiguration("autostart")

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_config, {"use_sim_time": True}],
    )

    nav2_nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_share, "launch", "navigation_launch.py")),
        launch_arguments={
            "use_sim_time": "true",
            "autostart": autostart,
            "params_file": nav2_params,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument("autostart", default_value="true"),
        ekf_node,
        nav2_nav,
    ])
