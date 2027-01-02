"""Start a single Ethernet status reader. No position controller runs here."""

from ipaddress import IPv4Address

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def twin(context):
    options = {key: LaunchConfiguration(key).perform(context)
               for key in ('robot_ip', 'read_only', 'read_config')}
    address = IPv4Address(options['robot_ip'])
    if options['read_only'] != 'true' and str(address) != '127.0.0.1':
        raise ValueError('Phase 1 commands require the 127.0.0.1 mock. Use read_only:=true.')
    share = get_package_share_path('utra_description')
    robot = xacro.process_file(str(share / 'urdf/utra6_1000.urdf.xacro'), mappings=options)
    description = ParameterValue(robot.toxml(), value_type=str)
    return [
        # This is a ceiling. A 10 ms gate discards every slightly early 100 Hz sample.
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description, 'publish_frequency': 200.0}]),
        Node(package='controller_manager', executable='ros2_control_node', output='screen',
             parameters=[{'update_rate': 100,
                          'joint_state_broadcaster.type': 'joint_state_broadcaster/JointStateBroadcaster'}]),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['joint_state_broadcaster', '--controller-manager-timeout', '15']),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', str(share / 'rviz/view_robot.rviz')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.1.43'),
        DeclareLaunchArgument('read_only', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('read_config', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=twin),
    ])
