"""启动 C30D 底盘和二维 EKF，由 EKF 发布 odom 到 base_link。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('c30d_base')
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='auto',
                              description='串口设备，auto 自动探测'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([share, 'launch', 'c30d_base.launch.py'])
            ),
            launch_arguments={'port': LaunchConfiguration('port'),
                              'publish_tf': 'false'}.items(),
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[PathJoinSubstitution([share, 'config', 'ekf.yaml'])],
        ),
    ])
