"""Launch robot_state_publisher for Lunqu Mine Inspection Rover."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("lunqu_description")
    xacro_file = os.path.join(pkg_share, "urdf", "lunqu_rover.urdf.xacro")

    use_sim_time = LaunchConfiguration("use_sim_time")
    enable_imu = LaunchConfiguration("enable_imu")
    enable_rgbd = LaunchConfiguration("enable_rgbd")
    enable_arm = LaunchConfiguration("enable_arm")
    enable_cameras = LaunchConfiguration("enable_cameras")

    robot_description = ParameterValue(
        Command([
            "xacro ", xacro_file,
            " use_sim:=true",
            " enable_imu:=", enable_imu,
            " enable_rgbd:=", enable_rgbd,
            " enable_arm:=", enable_arm,
            " enable_cameras:=", enable_cameras,
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("enable_imu", default_value="true"),
        DeclareLaunchArgument("enable_rgbd", default_value="false"),
        DeclareLaunchArgument("enable_arm", default_value="false"),
        DeclareLaunchArgument("enable_cameras", default_value="true"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{
                "robot_description": robot_description,
                "use_sim_time": use_sim_time,
            }],
        ),
    ])
