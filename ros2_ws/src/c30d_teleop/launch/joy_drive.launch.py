"""Start manual driving with the existing C30D base driver."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    linear = ParameterValue(LaunchConfiguration('max_linear'), value_type=float)
    angular = ParameterValue(LaunchConfiguration('max_angular'), value_type=float)
    return LaunchDescription([
        DeclareLaunchArgument('device', default_value=(
            '/dev/input/by-id/usb-2563_USB_WirelessGamepad-event-joystick')),
        DeclareLaunchArgument('max_linear', default_value='0.40'),
        DeclareLaunchArgument('max_angular', default_value='0.80'),
        Node(
            package='c30d_teleop', executable='joy_teleop', name='joy_teleop', output='screen',
            parameters=[{'device': LaunchConfiguration('device'), 'max_linear': linear,
                         'max_lateral': linear, 'max_angular': angular}],
        ),
    ])
