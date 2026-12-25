"""Launch Cartographer 2D SLAM (pure_lidar baseline vs fusion odom+IMU ablation)."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    nav_share = get_package_share_directory("lunqu_slam_nav")
    config_dir = os.path.join(nav_share, "config")

    slam_mode = LaunchConfiguration("slam_mode")
    resolution = LaunchConfiguration("resolution")

    lua_basename = PythonExpression([
        "'ld14p_sim_2d_fusion.lua' if '", slam_mode, "' == 'fusion' else 'ld14p_sim_2d.lua'"
    ])

    carto_node = Node(
        package="cartographer_ros",
        executable="cartographer_node",
        name="cartographer_node",
        output="screen",
        parameters=[{"use_sim_time": True}],
        arguments=[
            "-configuration_directory", config_dir,
            "-configuration_basename", lua_basename,
        ],
        remappings=[
            ("scan", "/scan"),
            ("odom", "/odometry/filtered"),
            ("imu", "/imu/data"),
        ],
    )

    occ_grid = Node(
        package="cartographer_ros",
        executable="cartographer_occupancy_grid_node",
        name="cartographer_occupancy_grid_node",
        output="screen",
        parameters=[{"use_sim_time": True}],
        arguments=["-resolution", resolution, "-publish_period_sec", "0.5"],
    )

    return LaunchDescription([
        DeclareLaunchArgument("slam_mode", default_value="fusion",
                              description="SLAM mode: pure_lidar (baseline) | fusion (LiDAR+EKF+IMU)"),
        DeclareLaunchArgument("resolution", default_value="0.03"),
        carto_node,
        occ_grid,
    ])
