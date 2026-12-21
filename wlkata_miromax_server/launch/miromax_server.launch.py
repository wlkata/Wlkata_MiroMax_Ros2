import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('wlkata_miromax_server'),
        'config',
        'miromax_server.yaml',
    )

    serial_port = LaunchConfiguration('serial_port')
    simulate = LaunchConfiguration('simulate')

    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port',
            default_value='auto',
            description='MiroMax serial device'),
        DeclareLaunchArgument(
            'simulate',
            default_value='false',
            description='If true, do not open the serial port'),
        Node(
            package='wlkata_miromax_server',
            executable='miromax_server',
            name='wlkata_miromax_server',
            output='screen',
            parameters=[
                config,
                {
                    'serial_port': serial_port,
                    'simulate': ParameterValue(simulate, value_type=bool),
                },
            ],
        ),
    ])
