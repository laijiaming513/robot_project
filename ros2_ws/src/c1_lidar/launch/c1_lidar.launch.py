"""RPLIDAR C1：官方驱动 + 本项目安装位置。

关键参数：
    flip_x_axis := true   官方驱动默认把 ROS 角度算成 π − 雷达角度，
                          打开后变成 −雷达角度，符合 ROS 逆时针约定。
    frame_id    := laser_link

静态 TF：base_link -> laser_link
    xyz = (0.025, 0.000, 0.115)   雷达中心距车头 12.5cm，车长 30cm
    rpy = (0, 0, 0)               0 度朝车头
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port = LaunchConfiguration('port')
    laser_x, laser_y, laser_z = 0.025, 0.0, 0.115

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0',
                              description='思岚 USB 转接板设备节点'),
        Node(
            package='rplidar_ros',
            executable='rplidar_node',
            name='rplidar_node',
            output='screen',
            parameters=[{
                'channel_type': 'serial',
                'serial_port': port,
                'serial_baudrate': 460800,
                'frame_id': 'laser_link',
                'topic_name': '/scan_filtered',
                'filter_chassis': True,
                'laser_x_m': laser_x,
                'laser_y_m': laser_y,
                'inverted': False,
                'angle_compensate': True,
                'flip_x_axis': True,
                'scan_mode': 'Standard',
            }]),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='laser_link_tf',
            arguments=[str(laser_x), str(laser_y), str(laser_z), '0', '0', '0',
                       'base_link', 'laser_link'],
            output='screen'),
    ])
