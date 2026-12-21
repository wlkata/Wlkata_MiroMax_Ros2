import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    server_share = get_package_share_directory('wlkata_miromax_server')
    desc_share = get_package_share_directory('wlkata_miromax_description')
    config = os.path.join(server_share, 'config', 'miromax_server.yaml')

    serial_port = LaunchConfiguration('serial_port')
    simulate = LaunchConfiguration('simulate')
    use_rviz = LaunchConfiguration('use_rviz')

    server_node = Node(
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
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port',
            default_value='auto',
            description='MiroMax serial device'),
        DeclareLaunchArgument(
            'simulate',
            default_value='false',
            description='If true, do not open the serial port'),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Whether to start RViz'),
        server_node,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(desc_share, 'launch', 'display_with_gripper.launch.py')),
            launch_arguments={
                'real_robot': 'true',
                'use_rviz': use_rviz,
            }.items(),
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=server_node,
                on_exit=[Shutdown(reason='miromax_server exited')],
            )
        ),
    ])
