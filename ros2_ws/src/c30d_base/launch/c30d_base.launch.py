"""启动 C30D 底盘节点。

用法：
    ros2 launch c30d_base c30d_base.launch.py
    ros2 launch c30d_base c30d_base.launch.py port:=/dev/ttyACM0

启动后需调用 ~/enable 显式使能，确认后先发送零速再发送新的运动指令。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    port = LaunchConfiguration('port')
    publish_tf = LaunchConfiguration('publish_tf')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='auto',
                              description='串口设备，auto 自动探测'),
        DeclareLaunchArgument('publish_tf', default_value='true', choices=['true', 'false'],
                              description='由底盘驱动发布 odom 到 base_link 的动态 TF'),
        Node(
            package='c30d_base',
            executable='base_node',
            name='c30d_base',
            output='screen',
            parameters=[{
                'port': port,
                'baud': 460800,
                'max_linear': 0.50,
                'max_angular': 0.80,
                'cmd_rate_hz': 50.0,
                'watchdog_ms': 250.0,
                'publish_tf': ParameterValue(publish_tf, value_type=bool),
            }]),
    ])
