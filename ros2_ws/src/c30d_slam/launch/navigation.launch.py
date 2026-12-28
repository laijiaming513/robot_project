"""Start the existing AMCL stack and the C30D point-to-point Nav2 stack."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("c30d_slam"))
    params = str(share / "config" / "nav2_params.yaml")
    nav2_share = Path(get_package_share_directory("nav2_bt_navigator"))
    tree = nav2_share / "behavior_trees" / "navigate_w_replanning_only_if_path_becomes_invalid.xml"
    return LaunchDescription([
        DeclareLaunchArgument("map"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch" / "localization.launch.py")),
            launch_arguments={"map": LaunchConfiguration("map")}.items(),
        ),
        Node(package="nav2_planner", executable="planner_server", name="planner_server",
             parameters=[params], output="screen"),
        Node(package="nav2_controller", executable="controller_server", name="controller_server",
             parameters=[params], remappings=[("cmd_vel", "/k1_navigation/cmd_vel")], output="screen"),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
             parameters=[params, {"default_nav_to_pose_bt_xml": str(tree),
                                  # Humble loads both trees at startup. Only point-to-point is exposed.
                                  "default_nav_through_poses_bt_xml": str(tree)}],
             remappings=[("goal_pose", "/k1_navigation/bt_goal_pose_unused")], output="screen"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation", output="screen",
             parameters=[{"autostart": True,
                          "node_names": ["planner_server", "controller_server", "bt_navigator"]}]),
    ])
