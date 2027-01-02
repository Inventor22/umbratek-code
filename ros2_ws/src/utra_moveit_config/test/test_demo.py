"""Exercise the actual MoveIt action, collision scene and mock ros2_control driver."""

from contextlib import ExitStack
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene, GetStateValidity
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / 'scripts'))
from utra_model import ArmModel  # noqa: E402


NAMES = [f'joint{i}' for i in range(1, 7)]
REST = [-35., -5., -95.4, -90., 90., 135.2]
TARGET = [-30., *REST[1:]]


def degrees(names, radians):
    return [math.degrees(radians[names.index(j)]) for j in NAMES]


def test_plan_and_execute():
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 18)
    with ExitStack() as stack:
        rclpy.init()
        stack.callback(rclpy.shutdown)
        node = rclpy.create_node('verify_offline_moveit')
        stack.callback(node.destroy_node)
        states, controller_status = [], []
        node.create_subscription(JointState, '/joint_states', states.append, qos_profile_sensor_data)
        node.create_subscription(GoalStatusArray, '/utra_controller/follow_joint_trajectory/_action/status',
                                 lambda msg: controller_status.extend(s.status for s in msg.status_list), 10)
        move = ActionClient(node, MoveGroup, '/move_action')
        validity = node.create_client(GetStateValidity, '/check_state_validity')
        scene = node.create_client(GetPlanningScene, '/get_planning_scene')
        hardware = node.create_client(ListHardwareComponents, '/controller_manager/list_hardware_components')
        controllers = node.create_client(ListControllers, '/controller_manager/list_controllers')
        log = stack.enter_context(tempfile.TemporaryFile(mode='w+'))
        proc = subprocess.Popen(['ros2', 'launch', 'utra_moveit_config', 'demo.launch.py', 'rviz:=false'],
                                start_new_session=True, stdout=log, stderr=subprocess.STDOUT)

        def wait(condition, timeout=20):
            deadline = time.monotonic() + timeout
            while not condition():
                assert proc.poll() is None and time.monotonic() < deadline
                rclpy.spin_once(node, timeout_sec=0.05)

        def result(future):
            wait(future.done)
            return future.result()

        def valid(q):
            request = GetStateValidity.Request()
            request.robot_state.joint_state = JointState(name=NAMES, position=list(map(math.radians, q)))
            check = result(validity.call_async(request))
            assert check.valid and not check.contacts, (q, check.contacts)

        try:
            wait(lambda: states and move.server_is_ready() and validity.service_is_ready()
                 and scene.service_is_ready() and controllers.service_is_ready(), timeout=35)
            component, = result(hardware.call_async(ListHardwareComponents.Request())).component
            assert component.plugin_name == 'utra_hardware/UtraMockSystem'
            active = {c.name for c in result(controllers.call_async(ListControllers.Request())).controller
                      if c.state == 'active'}
            assert {'joint_state_broadcaster', 'utra_controller'} <= active
            assert degrees(states[-1].name, states[-1].position) == pytest.approx(REST)

            request = GetPlanningScene.Request()
            request.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
            acm = result(scene.call_async(request)).scene.allowed_collision_matrix
            cart = acm.entry_values[acm.entry_names.index('cart')].enabled
            assert cart[acm.entry_names.index('base_link')]
            assert not any(cart[acm.entry_names.index(f'link_{i}')] for i in range(1, 7))
            valid(REST)
            valid(TARGET)

            goal = MoveGroup.Goal()
            goal.request.group_name = 'manipulator'
            goal.request.pipeline_id = 'ompl'
            goal.request.planner_id = 'RRTConnectkConfigDefault'
            workspace = goal.request.workspace_parameters
            workspace.header.frame_id = 'base_link'
            workspace.min_corner.x = workspace.min_corner.y = workspace.min_corner.z = -1.5
            workspace.max_corner.x = workspace.max_corner.y = workspace.max_corner.z = 1.5
            goal.request.start_state.is_diff = True
            goal.request.num_planning_attempts = 3
            goal.request.allowed_planning_time = 5.
            goal.request.max_velocity_scaling_factor = 0.25
            goal.request.max_acceleration_scaling_factor = 0.25
            goal.request.goal_constraints = [Constraints(joint_constraints=[
                JointConstraint(joint_name=j, position=math.radians(q), weight=1.,
                                tolerance_below=0.0001, tolerance_above=0.0001)
                for j, q in zip(NAMES, TARGET)])]
            goal.planning_options.plan_only = False
            goal.planning_options.planning_scene_diff.is_diff = True
            goal.planning_options.planning_scene_diff.robot_state.is_diff = True
            handle = result(move.send_goal_async(goal))
            assert handle.accepted
            done = result(handle.get_result_async())
            assert done.status == GoalStatus.STATUS_SUCCEEDED, done.result.error_code
            assert done.result.error_code.val == MoveItErrorCodes.SUCCESS
            wait(lambda: GoalStatus.STATUS_SUCCEEDED in controller_status, timeout=3)
            assert degrees(states[-1].name, states[-1].position) == pytest.approx(TARGET, abs=0.01)

            trajectory = done.result.planned_trajectory.joint_trajectory
            assert len(trajectory.points) > 1
            arm = ArmModel()
            limits = arm.start_limits(REST)
            previous = REST
            for point in trajectory.points:
                q = degrees(trajectory.joint_names, point.positions)
                valid(q)
                assert arm.check_path(previous, q, limits=limits) is None
                previous = q
            assert previous == pytest.approx(TARGET, abs=0.01)
            print(f'OMPL and controller succeeded: {len(trajectory.points)} points, '
                  f'no cart/self contact; final degrees: {previous}')
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=15)
            log.seek(0)
            output = log.read()
            print(output)
            assert proc.returncode in (0, -signal.SIGINT, 130)
            assert '[ERROR]' not in output and 'Traceback' not in output
