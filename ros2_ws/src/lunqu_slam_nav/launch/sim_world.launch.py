"""Launch Gazebo Harmonic mine world, Lunqu rover, robot_state_publisher, and ros_gz_bridge."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    desc_share = get_package_share_directory("lunqu_description")
    world_share = get_package_share_directory("lunqu_mine_world")
    nav_share = get_package_share_directory("lunqu_slam_nav")
    ros_gz_share = get_package_share_directory("ros_gz_sim")

    scenario = LaunchConfiguration("scenario")
    headless = LaunchConfiguration("headless")
    enable_imu = LaunchConfiguration("enable_imu")
    enable_arm = LaunchConfiguration("enable_arm")
    enable_cameras = LaunchConfiguration("enable_cameras")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")

    world_file = PathJoinSubstitution([
        world_share, "worlds", PythonExpression(["'", scenario, "' + '.sdf'"])
    ])
    gz_args = PythonExpression([
        "'-r -s ' + '", world_file, "' if '", headless, "' == 'true' else '-r ' + '", world_file, "'"
    ])

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_share, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args}.items(),
    )

    robot_desc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc_share, "launch", "description.launch.py")),
        launch_arguments={
            "use_sim_time": "true",
            "enable_imu": enable_imu,
            "enable_arm": enable_arm,
            "enable_cameras": enable_cameras,
        }.items(),
    )

    spawn_rover = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-name", "lunqu_rover",
            "-topic", "robot_description",
            "-x", spawn_x,
            "-y", spawn_y,
            "-z", spawn_z,
        ],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="lunqu_gz_bridge",
        output="screen",
        parameters=[{
            "config_file": os.path.join(nav_share, "config", "gz_bridge.yaml"),
            "use_sim_time": True,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="complex_oil_rock",
                              description="Mine scenario: straight_baseline | complex_oil_rock | disaster_multimodal"),
        DeclareLaunchArgument("headless", default_value="false",
                              description="Run Gazebo server headless (-s) without GUI"),
        DeclareLaunchArgument("enable_imu", default_value="true"),
        DeclareLaunchArgument("enable_arm", default_value="false"),
        DeclareLaunchArgument("enable_cameras", default_value="true"),
        DeclareLaunchArgument("spawn_x", default_value="0.8"),
        DeclareLaunchArgument("spawn_y", default_value="0.0"),
        DeclareLaunchArgument("spawn_z", default_value="0.05"),
        gz_sim,
        robot_desc,
        spawn_rover,
        bridge,
    ])
