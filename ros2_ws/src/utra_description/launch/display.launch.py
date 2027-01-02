"""View the URDF with sliders. No controller manager or Ethernet connection."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def display(context):
    share = get_package_share_path('utra_description')
    description = xacro.process_file(
        str(share / 'urdf/utra6_1000.urdf.xacro'),
        mappings={'include_cart': LaunchConfiguration('include_cart').perform(context)},
    ).toxml()
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             on_exit=Shutdown(reason='Joint State Publisher closed')),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'rviz/view_robot.rviz')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('include_cart', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=display),
    ])
