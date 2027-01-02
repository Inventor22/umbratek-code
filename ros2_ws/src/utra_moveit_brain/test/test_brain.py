"""Real HTTP, move_group and the spine's pointer/post fixture, entirely on loopback."""

from contextlib import closing
from http.client import HTTPConnection
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

from ament_index_python.packages import get_package_prefix
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
import pytest
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
import rclpy
from scipy.spatial.transform import Rotation
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ROOT = Path(__file__).resolve().parents[4]
NODE_DIR = Path(get_package_prefix('utra_moveit_brain')) / 'lib/utra_moveit_brain'
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'tests'), str(NODE_DIR)]
import brain_link  # noqa: E402
import brain_protocol as bp  # noqa: E402
import moveit_planner  # noqa: E402
import planner  # noqa: E402
import runner  # noqa: E402
import safety  # noqa: E402
import spine_tests as spine  # noqa: E402

DOMAIN = 92 + os.getpid() % 8  # separate from both mock controller tests


@pytest.fixture(scope='module')
def brain():
    link = brain_link.BrainLink(spine.BRAIN_URL)
    with tempfile.TemporaryFile(mode='w+') as log:
        proc = subprocess.Popen(['ros2', 'launch', 'utra_moveit_brain', 'moveit_brain.launch.py',
                                 f'port:={link.port}', f'domain_id:={DOMAIN}'],
                                start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 45
            while not link.hello()['ok']:
                assert proc.poll() is None and time.monotonic() < deadline, link.known
                time.sleep(0.1)
            assert link.known['brain'] == 'moveit2-jazzy 1'
            yield link
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=15)
            log.seek(0)
            output = log.read()
            print(output)
            assert proc.returncode in (0, -signal.SIGINT, 130)
            assert 'Traceback' not in output and 'process has died' not in output


@pytest.fixture(scope='module')
def observer(brain):
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init(domain_id=DOMAIN)
    node = rclpy.create_node('observe_planning_only')
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def query(node, service, path, request):
    client = node.create_client(service, path)
    try:
        assert client.wait_for_service(timeout_sec=5)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        assert future.done()
        return future.result()
    finally:
        node.destroy_client(client)


def scene(node):
    req = GetPlanningScene.Request()
    req.components.components = (PlanningSceneComponents.WORLD_OBJECT_GEOMETRY | PlanningSceneComponents.ROBOT_STATE
                                 | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
    return query(node, GetPlanningScene, '/get_planning_scene', req).scene


def fields():
    state = {'seq': 123, 'joints': spine.A, 'ageS': 0.01,
             'tool': spine.kin.matrix_to_pose(spine.KIN.tool_pose(spine.A, spine.TOOL), 4)}
    return dict(state=state, world=spine.world(), goal={'joints': spine.C_UP}, limits=runner.brain_limits(), timeoutS=10)


def test_planning_only(observer):
    request = GetParameters.Request(names=['allow_trajectory_execution'])
    flag, = query(observer, GetParameters, '/move_group/get_parameters', request).values
    assert flag.type == ParameterType.PARAMETER_BOOL and not flag.bool_value
    assert not {'controller_manager', 'rviz2', 'utra_trajectory_bridge'}.intersection(observer.get_node_names())


def test_protocol(brain):
    _, hello = brain.ask('hello', {'versions': [1]})
    assert hello == {'brain': 'moveit2-jazzy 1', 'planner': True, 'skills': {}}
    episode = dict(skill='seek', episode='episode-1')
    _, act = brain.ask('act', dict(fields(), **episode, tick=0, anchor={'xyz': spine.A_MM},
                                  withinMm=60, remainingS=10, limits=runner.brain_limits(burst=True)))
    assert act == {'action': {'kind': 'fail', 'reason': 'moveit2 brain plans paths only; no learned skills'}}
    _, end = brain.ask('end', dict(episode, outcome='failed'))
    assert end == {}


def test_refusals(brain):
    result = subprocess.run([NODE_DIR / 'utra_moveit_brain_node', '--host', '0.0.0.0'],
                            capture_output=True, text=True, timeout=10)
    assert result.returncode == 2 and 'loopback' in result.stderr
    hello = bp.encode(bp.message('hello', 'example'))
    malformed = fields()
    malformed['limits']['joints'][2] = [165, -165]
    for path, body, headers, status in [
            ('/v1/hello', hello, {'Origin': 'null'}, 403),
            ('/v1/hello', hello, {'Host': 'other.invalid'}, 403),
            ('/v1/hello', hello, {'Content-Length': str(bp.MAX_BYTES + 1)}, 400),
            ('/v1/hello', b'{"v":1,"type":"hello","id":"example","bad":1e999}', {}, 400),
            ('/v1/plan', hello, {}, 400),
            ('/v1/plan', bp.encode(bp.message('plan', 'missing-fields')), {}, 400),
            ('/v1/plan', bp.encode(bp.message('plan', 'bad-limits', **malformed)), {}, 400),
            ('/v2/hello', hello, {}, 404)]:
        with closing(HTTPConnection(brain.host, brain.port, timeout=3)) as conn:
            conn.request('POST', path, body, {'Content-Type': 'application/json', **headers})
            reply = conn.getresponse()
            assert reply.version == 11 and reply.status == status
            assert bp.decode(reply.read())['error']


def checked(path, closed):
    model = spine.cell_model(closed)
    if closed:
        model.obstacles[-1].guarded = True
    return safety.check_path(planner.Planner(model), path, spine.A, 30, spine.TOOL, 250, 'C', goal=spine.C_UP)


def test_guard_and_tool_replacement(brain, observer):
    request = fields()
    world = request['world']
    zone, = world['zones']
    zone['guarded'] = True
    direct = [spine.A, spine.C_UP]
    with pytest.raises(safety.Refused, match='post zone'):
        checked(direct, True)
    _, detour = brain.ask('plan', request)
    assert detour['ok'], detour
    path = detour['path']
    assert 3 <= len(path) <= request['limits']['maxWaypoints']
    assert path[0] == spine.A and path[-1] == spine.C_UP
    assert detour['note'] == f'moveit2 OMPL, {len(path) - 1} segments'
    assert len(checked(path, True).segments) == len(path) - 1

    snapshot = scene(observer)
    box, = snapshot.world.collision_objects
    assert box.primitives[0].dimensions == pytest.approx([0.09, 0.09, 0.23])
    p, q = box.pose.position, box.pose.orientation
    assert [p.x, p.y, p.z] == pytest.approx(spine.post_obstacle().centre)
    axes = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix().T
    for got, expected in zip(axes, zone['axes']):
        assert got == pytest.approx(expected)
    state = snapshot.robot_state
    assert list(map(math.degrees, state.joint_state.position)) == pytest.approx(spine.A)
    tool, = state.attached_collision_objects
    assert tool.link_name == 'link_6'
    cylinder, a, b = tool.object.primitives
    assert cylinder.type == SolidPrimitive.CYLINDER and cylinder.dimensions[0] == pytest.approx(0.09)
    assert a.type == b.type == SolidPrimitive.SPHERE and a.dimensions[0] >= 0.012

    # The interlock opened, without a cell edit. A stale scene could still yield
    # a direct shortcut, so inspect MoveIt's actual objects as well as the answer.
    world['zones'].clear()
    request['limits']['maxWaypoints'] = 2
    _, opened = brain.ask('plan', request)
    assert opened['ok'] and opened['path'] == direct
    assert len(checked(opened['path'], False).segments) == 1
    assert not scene(observer).world.collision_objects
    world['tool']['capsules'].clear()
    _, bare = brain.ask('plan', request)
    assert bare['ok'] and bare['path'] == direct
    assert not scene(observer).robot_state.attached_collision_objects


def test_no_unsafe_fallback(brain):
    request = fields()
    request['limits']['maxWaypoints'] = 2
    _, result = brain.ask('plan', request)
    assert not result['ok'] and 'waypoints' in result['reason']
    request = fields()
    request['limits']['joints'][0][1] = 20
    _, result = brain.ask('plan', request)
    assert not result['ok'] and 'joint limits' in result['reason']
    _, result = brain.ask('plan', dict(fields(), timeoutS=0))
    assert not result['ok'] and 'timed out' in result['reason']
    request = fields()
    request['world']['zones'][0]['centre'] = spine.tool_mm(spine.A)
    _, result = brain.ask('plan', request)
    assert not result['ok'] and result['reason']


def test_joint_order_and_invalid_samples():
    start, goal = spine.A, spine.C_UP
    trajectory = JointTrajectory(joint_names=list(reversed(moveit_planner.JOINTS)))
    for q in (start, spine.C, goal):
        trajectory.points.append(JointTrajectoryPoint(positions=list(map(math.radians, reversed(q)))))
    path = moveit_planner.waypoints(trajectory, start, goal, spine.LIMITS)
    assert path[1] == pytest.approx(spine.C)
    for bad in (math.nan, math.radians(190)):
        trajectory.points[1].positions[0] = bad
        with pytest.raises(moveit_planner.NoPath):
            moveit_planner.waypoints(trajectory, start, goal, spine.LIMITS)


def test_planned_program(brain):
    # The rig supplies a loopback controller. Leave its stub off: use the launched MoveIt brain.
    with closing(spine.Rig('moveit', brain=None, server_args=['--sim', '--no-three-download'])) as rig:
        assert rig.enable()['ok']
        spine.setup(rig)
        spine.save(rig, spine.HOP)
        spine.goto(rig, 'A')
        status = rig.status()
        assert status['simulated'] and status['brain']['brain'] == brain.known['brain']
        before = rig.moves()
        for mode in ('dry', 'run'):
            started = rig.post('/api/run/start', {'name': spine.HOP['name'], 'mode': mode})
            assert started['ok'], started
            run = rig.run_state('done', 'faulted', 'stopped', timeout=40)['run']
            assert run['state'] == 'done', run
            events = rig.events()
            plan, = [e for e in events if e['event'] == 'brain.plan']
            assert plan['waypoints'] >= 3 and plan['note'].startswith('moveit2 OMPL')
            sent = sum(e['event'] == 'move.sent' for e in events)
            assert rig.moves() - before == sent == (0 if mode == 'dry' else plan['waypoints'] - 1)
            print(f"{mode}: {plan['note']}, {sent} moves sent")
        assert rig.sim_joints() == pytest.approx(spine.C_UP, abs=0.01)
