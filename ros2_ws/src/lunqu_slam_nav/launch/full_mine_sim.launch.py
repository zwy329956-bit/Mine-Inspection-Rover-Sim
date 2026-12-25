"""One-command full mine simulation bringup: Gazebo + EKF + SLAM + Nav2 + Hazards + Agent + HTTP Bridge."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    nav_share = get_package_share_directory("lunqu_slam_nav")
    world_share = get_package_share_directory("lunqu_mine_world")

    scenario = LaunchConfiguration("scenario")
    headless = LaunchConfiguration("headless")
    slam_mode = LaunchConfiguration("slam_mode")
    enable_nav2 = LaunchConfiguration("enable_nav2")
    enable_agent = LaunchConfiguration("enable_agent")
    enable_http_bridge = LaunchConfiguration("enable_http_bridge")
    enable_arm = LaunchConfiguration("enable_arm")
    enable_safety = LaunchConfiguration("enable_safety")
    enable_patrol = LaunchConfiguration("enable_patrol")
    avoid_oil_water = LaunchConfiguration("avoid_oil_water")
    patrol_log = LaunchConfiguration("patrol_log")
    max_patrol_s = LaunchConfiguration("max_patrol_s")

    gt_manifest = PathJoinSubstitution([
        world_share, "worlds", PythonExpression(["'", scenario, "' + '_hazards_gt.json'"])
    ])

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_share, "launch", "sim_world.launch.py")),
        launch_arguments={
            "scenario": scenario,
            "headless": headless,
            "enable_arm": enable_arm,
        }.items(),
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[os.path.join(nav_share, "config", "ekf_odom_imu.yaml"), {"use_sim_time": True}],
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_share, "launch", "slam_cartographer.launch.py")),
        launch_arguments={"slam_mode": slam_mode}.items(),
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("nav2_bringup"), "launch", "navigation_launch.py")
        ),
        condition=IfCondition(enable_nav2),
        launch_arguments={
            "use_sim_time": "true",
            "autostart": "true",
            "params_file": os.path.join(nav_share, "config", "nav2_params.yaml"),
        }.items(),
    )

    hazard_node = Node(
        package="lunqu_hazards",
        executable="hazard_sensor_node",
        name="lunqu_hazard_sensor",
        output="screen",
        parameters=[{"use_sim_time": True, "hazards_gt_path": gt_manifest}],
    )

    http_bridge = Node(
        package="lunqu_hazards",
        executable="rover_http_bridge",
        name="lunqu_http_bridge",
        condition=IfCondition(enable_http_bridge),
        output="screen",
        parameters=[{"use_sim_time": True, "http_port": 8002}],
    )

    agent_node = Node(
        package="lunqu_agent",
        executable="agent_ros_node",
        name="lunqu_disaster_agent",
        condition=IfCondition(enable_agent),
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    safety_node = Node(
        package="lunqu_patrol",
        executable="safety_supervisor_node",
        name="lunqu_safety_supervisor",
        condition=IfCondition(enable_safety),
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    patrol_node = Node(
        package="lunqu_patrol",
        executable="patrol_mission_node",
        name="lunqu_patrol_mission",
        condition=IfCondition(enable_patrol),
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "hazards_gt_path": gt_manifest,
            "log_path": patrol_log,
            "avoid_oil_water": ParameterValue(avoid_oil_water, value_type=bool),
            "max_duration_s": ParameterValue(max_patrol_s, value_type=float),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="complex_oil_rock"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("slam_mode", default_value="fusion"),
        DeclareLaunchArgument("enable_nav2", default_value="true"),
        DeclareLaunchArgument("enable_agent", default_value="true"),
        DeclareLaunchArgument("enable_http_bridge", default_value="true"),
        DeclareLaunchArgument("enable_arm", default_value="false"),
        DeclareLaunchArgument("enable_safety", default_value="false"),
        DeclareLaunchArgument("enable_patrol", default_value="false"),
        DeclareLaunchArgument("avoid_oil_water", default_value="true"),
        DeclareLaunchArgument("patrol_log", default_value="/tmp/patrol_eval.jsonl"),
        DeclareLaunchArgument("max_patrol_s", default_value="110.0"),
        sim,
        ekf_node,
        slam,
        nav2,
        hazard_node,
        http_bridge,
        agent_node,
        safety_node,
        patrol_node,
    ])
