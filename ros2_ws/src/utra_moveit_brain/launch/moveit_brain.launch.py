"""A dedicated planning scene, without RViz, a controller manager or a hardware driver."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from utra_moveit_config import planning_only_nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('host', default_value='127.0.0.1'),
        DeclareLaunchArgument('port', default_value='8770'),
        DeclareLaunchArgument('domain_id', default_value='91'),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain_id')),
        *planning_only_nodes(),
        Node(package='utra_moveit_brain', executable='utra_moveit_brain_node', output='screen',
             arguments=['--host', LaunchConfiguration('host'), '--port', LaunchConfiguration('port')],
             on_exit=Shutdown()),
    ])
