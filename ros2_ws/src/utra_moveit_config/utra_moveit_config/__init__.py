"""Build the same MoveIt model for the demo, read-only monitor and planning-only brain."""

from ipaddress import IPv4Address
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def _model(*, live=False, address='127.0.0.1'):
    model = (MoveItConfigsBuilder('utra6_1000', package_name='utra_moveit_config')
             .robot_description(mappings={'robot_ip': address, 'read_only': 'true',
                                          'use_mock_hardware': 'false' if live else 'true'})
             .planning_pipelines(pipelines=['ompl', 'pilz_industrial_motion_planner'],
                                 default_planning_pipeline='ompl')
             .planning_scene_monitor(publish_robot_description_semantic=True)
             .trajectory_execution(moveit_manage_controllers=False)
             .to_moveit_configs())
    for key, mapping in [('robot_description', model.robot_description),
                         ('robot_description_semantic', model.robot_description_semantic)]:
        mapping[key] = ParameterValue(mapping[key], value_type=str)
    return model


def _state_publisher(model):
    return Node(package='robot_state_publisher', executable='robot_state_publisher',
                parameters=[model.robot_description, {'publish_frequency': 200.0}])


def _move_group(model, *, execute):
    # Jazzy's move_group unloads its capabilities before the executor releases
    # their callbacks (moveit/moveit2#3268). Keep the packaged DSO for its lifetime.
    moveit = Path(get_package_prefix('moveit_ros_move_group'))
    capabilities = moveit / 'lib/libmoveit_move_group_default_capabilities.so.2.12.4'
    return Node(package='moveit_ros_move_group', executable='move_group', output='screen',
                additional_env={'LD_PRELOAD': str(capabilities)} if capabilities.is_file() else {},
                parameters=[model.to_dict(), {'allow_trajectory_execution': execute}])


def planning_only_nodes():
    """No controllers or state source: each request supplies all six joints and its attached tool."""
    model = _model()
    # Keep the geometric path. The spine checks and times each straight joint segment itself.
    ompl = model.planning_pipelines['ompl']
    ompl['response_adapters'] = [a for a in ompl['response_adapters']
                                 if not a.endswith(('/AddTimeOptimalParameterization', '/DisplayMotionPath'))]
    return [_state_publisher(model), _move_group(model, execute=False)]


def _bringup(context, *, live):
    config = get_package_share_path('utra_moveit_config') / 'config'
    address = str(IPv4Address(LaunchConfiguration('robot_ip').perform(context))) if live else '127.0.0.1'
    model = _model(live=live, address=address)

    if live:
        model.planning_scene_monitor['publish_planning_scene_hz'] = 100.0
        twin = get_package_share_path('utra_hardware') / 'launch/live_twin.launch.py'
        # Scope the twin's rviz:=false so it cannot turn off MoveIt's RViz.
        bringup = [GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(twin)),
            launch_arguments={'read_only': 'true', 'robot_ip': address, 'rviz': 'false'}.items())])]
    else:
        controllers = str(config / 'ros2_controllers.yaml')
        bringup = [
            _state_publisher(model),
            Node(package='controller_manager', executable='ros2_control_node', output='screen',
                 parameters=[controllers]),
            Node(package='controller_manager', executable='spawner', output='screen',
                 arguments=['joint_state_broadcaster', 'utra_controller', '--activate-as-group',
                            '--controller-manager-timeout', '15', '--param-file', controllers]),
        ]
    display = 'monitor.rviz' if live else 'moveit.rviz'
    return bringup + [
        _move_group(model, execute=not live),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', str(config / display)],
             parameters=[model.robot_description, model.robot_description_semantic,
                         model.robot_description_kinematics, model.planning_pipelines, model.joint_limits]),
    ]


def launch_description(*, live):
    args = [DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false'])]
    if live:
        args += [DeclareLaunchArgument('robot_ip', default_value='192.168.1.43'),
                 DeclareLaunchArgument('read_only', default_value='true', choices=['true'])]
    else:
        args.append(DeclareLaunchArgument('use_mock_hardware', default_value='true', choices=['true']))
    return LaunchDescription([*args, OpaqueFunction(function=_bringup, kwargs={'live': live})])
