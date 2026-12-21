import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value: str) -> bool:
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def _launch_setup(context, *args, **kwargs):
    urdf_file = LaunchConfiguration('urdf_file').perform(context)
    rviz_config_file = LaunchConfiguration('rviz_config_file').perform(context)
    use_robot_state_pub = LaunchConfiguration('use_robot_state_pub')
    use_joint_state_pub = LaunchConfiguration('use_joint_state_pub')
    use_rviz = LaunchConfiguration('use_rviz')
    real_robot = _as_bool(LaunchConfiguration('real_robot').perform(context))

    with open(urdf_file, 'r', encoding='utf-8') as handle:
        robot_description = handle.read()

    nodes = [
        Node(
            condition=IfCondition(use_robot_state_pub),
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
    ]

    if real_robot:
        # Command sliders stay where the user puts them. Feedback is shown as readback.
        nodes.append(
            Node(
                condition=IfCondition(use_joint_state_pub),
                package='wlkata_miromax_server',
                executable='joint_command_gui',
                name='miromax_joint_command_gui',
                output='screen',
            )
        )
    else:
        nodes.append(
            Node(
                condition=IfCondition(use_joint_state_pub),
                package='joint_state_publisher_gui',
                executable='joint_state_publisher_gui',
                name='joint_state_publisher_gui',
                output='screen',
                parameters=[{'robot_description': robot_description}],
            )
        )
    nodes.append(
        Node(
            condition=IfCondition(use_rviz),
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_file],
            output='screen',
        )
    )
    return nodes


def generate_launch_description():
    bringup_dir = get_package_share_directory('wlkata_miromax_description')

    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz_config_file',
            default_value=os.path.join(bringup_dir, 'rviz', 'urdf.rviz'),
            description='Full path to the RViz config file to use'),
        DeclareLaunchArgument(
            'use_robot_state_pub',
            default_value='True',
            description='Whether to start the robot state publisher'),
        DeclareLaunchArgument(
            'use_joint_state_pub',
            default_value='True',
            description='Whether to start the joint state publisher'),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='True',
            description='Whether to start RViz'),
        DeclareLaunchArgument(
            'real_robot',
            default_value='False',
            description='If true, GUI sliders command the real arm through the server'),
        DeclareLaunchArgument(
            'urdf_file',
            default_value=os.path.join(
                bringup_dir, 'urdf', 'wlkata_miromax_with_parallel_gripper.urdf'),
            description='Full path to the arm+gripper URDF file'),
        OpaqueFunction(function=_launch_setup),
    ])
