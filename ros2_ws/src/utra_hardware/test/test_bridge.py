"""Load the real plugin and ROS action against a loopback-only Stage 7 peer."""

from collections import Counter
from contextlib import ExitStack, contextmanager
import math
import os
import signal
import socket
import socketserver
import struct
import subprocess
import tempfile
import threading
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory as Follow
from controller_manager_msgs.srv import (ConfigureController, ListHardwareComponents, LoadController,
                                         SetHardwareComponentState, SwitchController)
from diagnostic_msgs.msg import DiagnosticArray
from lifecycle_msgs.msg import State
import pytest
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from utra_hardware.srv import SetSensitivity


NAMES = [f'joint{i}' for i in range(1, 7)]
STOP = (0x25, b'\x04')


def crc(data):
    value = 0xffff
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0xa001 if value & 1 else 0)
    return struct.pack('<H', value)


class Server(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


class Peer:
    def __init__(self, stack):
        self.connections = Counter()
        self.commands = []
        self.errors = []
        self.q = [0.0] * 6
        self.hold = self.moving = self.bad_scan = self.cut = self.stall = False
        self.refuse = self.paused = False
        self.error = 0
        self.mode = 0
        self.stop = threading.Event()
        for port in (30002, 30003, 502):
            server = stack.enter_context(Server(('127.0.0.1', port), self.serve))
            thread = threading.Thread(target=server.serve_forever, args=(0.02,), daemon=True)
            thread.start()
            stack.callback(server.shutdown)
        stack.callback(self.stop.set)

    def serve(self, sock, address, server):
        port = server.server_address[1]
        self.connections[port] += 1
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            if port == 502:
                self.command(sock)
                return
            while not self.stop.is_set():
                if port == 30002:
                    if self.stall:
                        self.stop.wait(0.02)
                        continue
                    state = 3 if self.paused else 1 if self.moving else 2
                    values = [math.nan] * 18 if self.bad_scan else self.q + [0.] * 6 + list(range(6))
                    frame = struct.pack('<HBBBIIBBH6f6f6f', 89, 6, state, self.mode, 63, 63,
                                        40 if self.bad_scan else self.error, 0, int(self.moving), *values)
                    if self.cut:
                        self.cut = False
                        sock.sendall(frame[:25])
                        return
                else:
                    config = [100., 200., math.nan, math.nan, 0.35, 1.5] + [0.] * 13
                    frame = struct.pack('<H19fBB', 80, *config, 2, 95)
                sock.sendall(frame[:1])
                time.sleep(0.0005)
                sock.sendall(frame[1:20])
                sock.sendall(frame[20:])
                self.stop.wait(0.009 if port == 30002 else 0.099)
        except ConnectionError:
            return  # TCP reconnect and shutdown both close a reporting socket.

    def command(self, sock):
        with sock.makefile('rb') as rx:
            while head := rx.read(3):
                if len(head) != 3 or head[:2] != b'\xaa\x55':
                    self.errors.append(head)
                    return
                body = rx.read(head[2])
                if not body or not body[0] & 0x80 or rx.read(2) != crc(head + body):
                    self.errors.append(body)
                    return
                op, data = body[0] & 0x7f, body[1:]
                self.commands.append((op, data))
                reply = bytes(4) if op == 0x38 else b''
                refuse = self.refuse
                self.refuse = False
                if not refuse:
                    if op == 0x38:
                        target = struct.unpack('>9f', data)
                        self.moving = self.hold
                        if not self.hold:
                            self.q = list(target[:6])
                    elif op == 0x25:
                        self.paused = data == b'\x03'
                        if data == b'\x04':
                            self.moving = False
                    elif op == 0x20:
                        self.mode = data[0]
                response = bytes([0x55, 0xaa, (0x80 if refuse else 0) | (1 + len(reply)), body[0]]) + reply
                sock.sendall(response[:2])
                sock.sendall(response[2:] + crc(response))


class Client:
    def __init__(self, node):
        self.node = node
        self.joints = []
        self.status = {}
        self.action = ActionClient(node, Follow, '/utra_controller/follow_joint_trajectory')
        node.create_subscription(JointState, '/joint_states', self.joints.append, qos_profile_sensor_data)
        node.create_subscription(DiagnosticArray, '/utra/status', self.update, 5)

    def update(self, message):
        self.status = {kv.key: kv.value for kv in message.status[0].values}
        self.level = message.status[0].level

    def wait(self, condition, timeout=4.0):
        deadline = time.monotonic() + timeout
        while not condition():
            assert time.monotonic() < deadline, (self.status, self.joints[-1:])
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def result(self, future):
        self.wait(future.done)
        return future.result()

    def call(self, endpoint, kind=Trigger, **kwargs):
        service = self.node.create_client(kind, endpoint)
        assert service.wait_for_service(timeout_sec=3)
        return self.result(service.call_async(kind.Request(**kwargs)))

    def send(self, points):
        goal = Follow.Goal()
        goal.trajectory.joint_names = NAMES[::-1]
        for t, q in points:
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=q[::-1], time_from_start=Duration(seconds=t).to_msg()))
        handle = self.result(self.action.send_goal_async(goal))
        assert handle.accepted
        return handle

    def claim_positions(self):
        def set_parameter(node, key, value):
            parameter = Parameter(key, value=value).to_parameter_msg()
            reply = self.call(f'/{node}/set_parameters', SetParameters, parameters=[parameter])
            assert reply.results[0].successful, reply.results[0].reason

        set_parameter('controller_manager', 'probe.type', 'position_controllers/JointGroupPositionController')
        assert self.call('/controller_manager/load_controller', LoadController, name='probe').ok
        set_parameter('probe', 'joints', NAMES)
        assert self.call('/controller_manager/configure_controller', ConfigureController, name='probe').ok
        return self.call('/controller_manager/switch_controller', SwitchController,
                         activate_controllers=['probe'], strictness=SwitchController.Request.STRICT)


@contextmanager
def lab(writable=False, config=False):
    # Exclusive TCP binds must succeed before the write-capable launch starts.
    with ExitStack() as stack:
        peer = Peer(stack)
        domain = 20 + (os.getpid() + int(writable)) % 70
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        os.environ['ROS_DOMAIN_ID'] = str(domain)
        rclpy.init()
        stack.callback(rclpy.shutdown)
        node = rclpy.create_node('utra_integration_test')
        stack.callback(node.destroy_node)
        client = Client(node)
        args = ['ros2', 'launch', 'utra_hardware', 'live_twin.launch.py',
                'rviz:=false', 'robot_ip:=127.0.0.1']
        if writable:
            args.append('read_only:=false')
        if config:
            args.append('read_config:=true')
        log = stack.enter_context(tempfile.TemporaryFile(mode='w+'))
        process = subprocess.Popen(args, start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
        try:
            client.wait(lambda: len(client.joints) >= 3 and client.status and client.level == b'\0', 20)
            # The broadcaster is already publishing while its short-lived spawner exits.
            client.wait(lambda: b'process has finished cleanly' in os.pread(log.fileno(), 65536, 0))
            assert client.action.wait_for_server(timeout_sec=3)
            yield peer, client
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                process.wait(timeout=12)
            log.seek(0)
            output = log.read()
            print(output)
            assert process.returncode in (0, -signal.SIGINT, 130)
            assert 'process has died' not in output and 'Traceback' not in output
            assert not peer.errors


def test_plugin_reports_reconnect_and_read_only():
    with lab(config=True) as (peer, ros):
        component, = ros.call('/controller_manager/list_hardware_components',
                              ListHardwareComponents).component
        assert component.plugin_name == 'utra_hardware/UtraSystemHardware'
        assert component.state.id == State.PRIMARY_STATE_ACTIVE
        assert {i.name for i in component.command_interfaces} == {f'{j}/position' for j in NAMES}
        assert len(component.state_interfaces) == 18
        ros.wait(lambda: ros.status.get('teach_sensitivity') == '95')
        assert ros.status['rotation_acc'] == 'unavailable'
        assert ros.status['read_only'] == 'true'
        peer.q = [0.2] * 6
        ros.wait(lambda: ros.joints[-1].position[0] > 0.1)
        assert ros.joints[-1].name == NAMES
        assert list(ros.joints[-1].effort) == list(range(6))
        assert 0 < ros.joints[-1].velocity[0] < 20
        peer.cut = True
        ros.wait(lambda: peer.connections[30002] >= 2)
        peer.bad_scan = True
        ros.wait(lambda: ros.level == b'\x03' and ros.status['err_code'] == '40')
        peer.q = [-0.1] * 6
        peer.bad_scan = False
        ros.wait(lambda: ros.joints[-1].position[0] < 0 and ros.level == b'\0')
        assert all(math.isfinite(v) for msg in ros.joints for v in msg.position)
        refusal = ros.result(ros.send([(1, [0.] * 6)]).get_result_async())
        assert refusal.status == GoalStatus.STATUS_ABORTED and 'read_only' in refusal.result.error_string
        responses = [ros.call('/utra/' + action) for action in ('stop', 'pause', 'resume')]
        responses.append(ros.call('/utra/set_freedrive', SetBool, data=True))
        for setting in ('collision', 'teach'):
            responses.append(ros.call(f'/utra/set_{setting}_sensitivity', SetSensitivity, level=0))
        assert all(not r.success and 'read_only' in r.message for r in responses)
        assert not ros.claim_positions().ok
    assert peer.connections[502] == 0


def test_one_discrete_position_claim_and_shutdown_stop():
    with lab(writable=True) as (peer, ros):
        assert ros.claim_positions().ok
        command = ros.node.create_publisher(Float64MultiArray, '/probe/commands', 1)
        ros.wait(lambda: command.get_subscription_count() > 0)
        assert not peer.commands
        command.publish(Float64MultiArray(data=[0.025] * 6))
        ros.wait(lambda: list(ros.joints[-1].position) == pytest.approx([0.025] * 6))
        assert peer.commands[0][0] == 0x38
    assert peer.commands[1:] == [STOP]


def test_waypoints_services_cancel_and_deactivate():
    with lab(writable=True, config=True) as (peer, ros):
        assert ros.status['read_only'] == 'false'
        assert not ros.call('/utra/set_collision_sensitivity', SetSensitivity, level=6).success
        assert ros.call('/utra/set_collision_sensitivity', SetSensitivity, level=4).success
        assert ros.call('/utra/set_teach_sensitivity', SetSensitivity, level=100).success
        assert ros.call('/utra/set_freedrive', SetBool, data=True).success
        ros.wait(lambda: ros.status['motion_mode'] == '2')
        assert ros.call('/utra/set_freedrive', SetBool, data=False).success
        ros.wait(lambda: ros.status['motion_mode'] == '0')
        assert peer.commands == [(0x47, b'\x04'), (0x48, b'\x64'), (0x20, b'\x02'), (0x20, b'\x00')]
        for t, value in [(1, math.nan), (10, 7.), (0.01, 0.5)]:
            rejected = ros.result(ros.send([(t, [value] * 6)]).get_result_async())
            assert rejected.status == GoalStatus.STATUS_ABORTED
        assert len(peer.commands) == 4
        start = [0.] * 6
        corner = [0.04] + [0.] * 5
        target = [0.04, -0.03] + [0.] * 4
        goal = ros.send([(0, start), (0.1, [0.02] + [0.] * 5), (0.2, corner), (0.4, target)])
        done = ros.result(goal.get_result_async())
        assert (done.status, done.result.error_code) == (GoalStatus.STATUS_SUCCEEDED, 0)
        moves = [struct.unpack('>9f', data) for op, data in peer.commands if op == 0x38]
        assert len(moves) == 2
        for move, q in zip(moves, (corner, target)):
            assert move[:6] == pytest.approx(q)
            assert 0 < move[6] <= 0.200001 and 0 < move[7] <= 0.35 and move[8] == 0
        peer.hold = True
        goal = ros.send([(1, start)])
        ros.wait(lambda: peer.moving)
        assert ros.call('/utra/pause').success
        assert ros.call('/utra/resume').success
        assert ros.result(goal.cancel_goal_async()).goals_canceling
        assert ros.result(goal.get_result_async()).status == GoalStatus.STATUS_CANCELED
        assert peer.commands[-3:] == [(0x25, b'\x03'), (0x25, b'\0'), STOP]
        before = ros.status
        ros.wait(lambda: ros.status is not before and ros.status['motion_status'] == '2' and not peer.moving)
        goal = ros.send([(1, start)])
        ros.wait(lambda: peer.moving)
        peer.error = 2
        fault = ros.result(goal.get_result_async())
        assert fault.status == GoalStatus.STATUS_ABORTED and peer.commands[-1] == STOP
        assert ros.call('/utra/stop').success
        count = len(peer.commands)
        request = State(id=State.PRIMARY_STATE_INACTIVE)
        assert ros.call('/controller_manager/set_hardware_component_state', SetHardwareComponentState,
                        name='UtraSystem', target_state=request).ok
        assert peer.commands[count:] == [STOP]


def test_refusal_and_watchdog_stop_without_replay():
    with lab(writable=True) as (peer, ros):
        peer.refuse = True
        result = ros.result(ros.send([(1, [0.05] * 6)]).get_result_async())
        assert result.status == GoalStatus.STATUS_ABORTED
        assert 'refused' in result.result.error_string
        assert [op for op, _ in peer.commands] == [0x38, 0x25]
        peer.hold = True
        goal = ros.send([(1, [0.05] * 6)])
        ros.wait(lambda: peer.moving)
        peer.stall = True
        result = ros.result(goal.get_result_async())
        assert result.status == GoalStatus.STATUS_ABORTED and peer.commands[-1] == STOP
        peer.stall = False
        assert not ros.call('/utra/resume').success
        assert peer.connections[30003] == 0
    assert peer.commands[-1] == STOP
    assert [op for op, _ in peer.commands] == [0x38, 0x25, 0x38, 0x25, 0x25]
