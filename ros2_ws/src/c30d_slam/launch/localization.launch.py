"""Fixed map and C1 localization only. No planners, controllers or velocity publishers."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = os.path.join(get_package_share_directory("c30d_slam"), "config", "amcl.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("map"),
        Node(package="nav2_map_server", executable="map_server", name="map_server",
             parameters=[{"yaml_filename": ParameterValue(LaunchConfiguration("map"), value_type=str),
                          "frame_id": "map", "use_sim_time": False}], output="screen"),
        Node(package="nav2_amcl", executable="amcl", name="amcl",
             parameters=[params], output="screen"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_localization",
             parameters=[{"autostart": True, "node_names": ["map_server", "amcl"]}],
             output="screen"),
    ])
