"""Convert a spine snapshot to one isolated OMPL query and check its joint-space shortcuts."""

import math
import threading
import time

from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints, JointConstraint,
                             MotionPlanRequest, MoveItErrorCodes, PlanningScene, PlanningSceneComponents,
                             RobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan, GetPlanningScene
import numpy as np
import rclpy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header

import brain_protocol as bp
from utra_model import ArmModel, MARGIN_M, Obstacle


JOINTS = [f'joint{i}' for i in range(1, bp.AXES + 1)]
ZONE_PREFIX = 'utra_brain_zone_'
GOAL_TOLERANCE_RAD = 1e-6


class NoPath(Exception):
    """The planner could not supply a checked path within the request's budget."""


def remaining(deadline):
    seconds = deadline - time.monotonic()
    if seconds <= 0:
        raise NoPath('MoveIt planning timed out')
    return seconds


def plan_limits(limits):
    # v1's envelope checker leaves the planner-specific limits to the brain.
    pairs = limits.get('joints') if isinstance(limits, dict) else None
    if not isinstance(pairs, list) or len(pairs) != bp.AXES:
        raise bp.ProtocolError('limits.joints needs six [min, max] pairs')
    bounds = []
    for pair in pairs:
        if not isinstance(pair, list) or len(pair) != 2:
            raise bp.ProtocolError('expected a [min, max] joint limit')
        low, high = [bp.number(v, 'joint limit', -bp.JOINT_RANGE_DEG, bp.JOINT_RANGE_DEG) for v in pair]
        if low > high:
            raise bp.ProtocolError('joint minimum exceeds maximum')
        bounds.append((low, high))
    maximum = bp.integer(limits.get('maxWaypoints', bp.MAX_PLAN_WAYPOINTS), 'limits.maxWaypoints', low=2)
    return bounds, min(maximum, bp.MAX_PLAN_WAYPOINTS)


def check_joints(q, bounds):
    for name, v, (low, high) in zip(JOINTS, q, bounds):
        if not low <= v <= high:
            raise NoPath(f'{name} is outside the requested joint limits')


def metres(xyz):
    return [v / 1000.0 for v in xyz]


def pose(xyz, rotation=None):
    result = Pose(position=Point(x=xyz[0], y=xyz[1], z=xyz[2]))
    if rotation is not None:
        x, y, z, w = rotation.as_quat().tolist()
        result.orientation = Quaternion(x=x, y=y, z=z, w=w)
    return result


def attached_tool(capsules):
    tool = CollisionObject(header=Header(frame_id='link_6'), id='utra_brain_tool', operation=CollisionObject.ADD)
    for _, a, b, radius, _ in capsules:
        radius += 0.002
        length = math.dist(a, b)
        if length:
            x, y, z = (end - start for start, end in zip(a, b))
            # The cylinder's local Z axis runs from a to b, including for a downward tool.
            rotation = Rotation.from_euler('ZY', [math.atan2(y, x), math.atan2(math.hypot(x, y), z)])
            tool.primitives.append(SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[length, radius]))
            tool.primitive_poses.append(pose([(u + v) / 2 for u, v in zip(a, b)], rotation))
        for centre in (a, b) if length else (a,):
            tool.primitives.append(SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[radius]))
            tool.primitive_poses.append(pose(centre))
    return AttachedCollisionObject(link_name='link_6', object=tool, touch_links=['link_6', 'flange', 'tool0'])


def cell_scene(arm, world, start, margin):
    capsules = [(6, metres(c['a']), metres(c['b']), c['r'] / 1000.0, 'the tool')
                for c in world['tool']['capsules']]
    # Replace the whole robot state, including any previous attachment, even in a scene diff.
    state = RobotState(is_diff=False, joint_state=JointState(name=JOINTS, position=list(map(math.radians, start))),
                       attached_collision_objects=[attached_tool(capsules)] if capsules else [])
    scene = PlanningScene(is_diff=True, robot_state=state)
    obstacles = []
    for i, zone in enumerate(world['zones']):
        centre, size = metres(zone['centre']), metres(zone['size'])
        axes = zone['axes']
        # Each spine axis is a column of base <- box, not a row.
        basis = np.asarray(axes).T
        if not np.allclose(basis.T @ basis, np.eye(3), atol=1e-3) or np.linalg.det(basis) < 0:
            raise bp.ProtocolError(f'zone {i} axes must form a right-handed orthonormal basis')
        obstacle = Obstacle(f"the {zone['name']} zone", 'box', centre, axes, size)
        obstacle.guarded = zone.get('guarded', False)
        obstacles.append(obstacle)
        padded = [d + 2 * (margin + 0.005) for d in size]
        scene.world.collision_objects.append(CollisionObject(
            header=Header(frame_id='base_link'), id=f'{ZONE_PREFIX}{i}', operation=CollisionObject.ADD,
            primitives=[SolidPrimitive(type=SolidPrimitive.BOX, dimensions=padded)],
            primitive_poses=[pose(centre, Rotation.from_matrix(basis))]))
    return scene, arm.with_cell(capsules, obstacles)


def motion_request(state, goal, bounds):
    motion = MotionPlanRequest(group_name='manipulator', pipeline_id='ompl', planner_id='RRTConnectkConfigDefault',
                               start_state=state, num_planning_attempts=1)
    workspace = motion.workspace_parameters
    workspace.header.frame_id = 'base_link'
    workspace.min_corner.x = workspace.min_corner.y = workspace.min_corner.z = -1.5
    workspace.max_corner.x = workspace.max_corner.y = workspace.max_corner.z = 1.5
    target = Constraints()
    for name, q, (low, high) in zip(JOINTS, goal, bounds):
        target.joint_constraints.append(JointConstraint(
            joint_name=name, position=math.radians(q), weight=1.0,
            tolerance_below=min(GOAL_TOLERANCE_RAD, math.radians(q - low)),
            tolerance_above=min(GOAL_TOLERANCE_RAD, math.radians(high - q))))
        half = math.radians((high - low) / 2)
        motion.path_constraints.joint_constraints.append(JointConstraint(
            joint_name=name, position=math.radians((low + high) / 2), weight=1.0,
            tolerance_below=half, tolerance_above=half))
    motion.goal_constraints = [target]
    return motion


def waypoints(trajectory, start, goal, bounds):
    if sorted(trajectory.joint_names) != JOINTS or not trajectory.points:
        raise NoPath('MoveIt did not return a six-joint trajectory')
    indices = [trajectory.joint_names.index(name) for name in JOINTS]
    points = []
    for point in trajectory.points:
        if len(point.positions) != bp.AXES or not all(map(math.isfinite, point.positions)):
            raise NoPath('MoveIt returned invalid joint positions')
        q = [math.degrees(point.positions[i]) for i in indices]
        check_joints(q, bounds)
        points.append(q)
    for actual, requested in ((points[0], start), (points[-1], goal)):
        if max(abs(a - b) for a, b in zip(actual, requested)) > 0.01:
            raise NoPath('MoveIt did not reach the requested endpoints')
    return [start, *points[1:-1], goal]


def shortcuts(model, points, margin, maximum, deadline):
    """Try the longest chords first. Split a blocked chord, never stride across unchecked samples."""
    path = [points[0]]
    limits = model.start_limits(points[0], margin)

    def visit(i, j):
        nonlocal limits
        remaining(deadline)
        if len(path) >= maximum:
            raise NoPath(f'no clear path within {maximum} waypoints')
        # check_path retires close-start allowances in place. Only commit a successful chord's changes.
        trial = (limits[0].copy(), limits[1].copy())
        hit = model.check_path(points[i], points[j], margin=margin, limits=trial)
        if hit is None:
            limits = trial
            path.append(points[j])
        elif j == i + 1:
            raise NoPath(f"MoveIt path brings {hit['part']} too close to {hit['other']}")
        else:
            mid = (i + j) // 2
            visit(i, mid)
            visit(mid, j)

    visit(0, len(points) - 1)
    remaining(deadline)
    return path


def call(client, request, deadline):
    ready = threading.Event()
    try:
        remaining(deadline)
        pending = client.call_async(request)
        pending.add_done_callback(lambda _: ready.set())
        try:
            # Don't strand the worker on shutdown if move_group exits mid-request.
            while rclpy.ok():
                if ready.wait(min(0.1, remaining(deadline))):
                    return pending.result()
            raise NoPath('MoveIt is shutting down')
        finally:
            if not pending.done():
                pending.cancel()
    except (RuntimeError, TimeoutError) as exc:
        raise NoPath(f'{client.srv_name} failed: {exc}') from exc


class MoveItPlanner:
    def __init__(self, node, worker):
        self.arm = ArmModel()
        self.worker = worker
        self.get_scene = node.create_client(GetPlanningScene, '/get_planning_scene')
        self.apply_scene = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.solve = node.create_client(GetMotionPlan, '/plan_kinematic_path')
        for client in (self.get_scene, self.apply_scene, self.solve):
            if not client.wait_for_service(timeout_sec=20):
                raise RuntimeError(f'MoveIt service {client.srv_name} not ready')

    def plan(self, request):
        timeout = request['timeoutS']
        deadline = time.monotonic() + timeout - min(0.4, max(0.1, timeout * 0.2))
        # One worker owns the scene. Bound the HTTP wait even when a single continuous
        # collision check takes longer than the remaining time.
        budget = remaining(deadline)
        job = self.worker.submit(self._plan, request, deadline)
        try:
            return job.result(timeout=budget)
        except TimeoutError as exc:
            job.cancel()
            raise NoPath('MoveIt planning timed out') from exc

    def _plan(self, request, deadline):
        bounds, maximum = plan_limits(request.get('limits'))
        start, goal = bp.joints(request['state']['joints']), bp.joints(request['goal']['joints'])
        check_joints(start, bounds)
        check_joints(goal, bounds)
        world = bp.world(request['world'])
        margin = max(MARGIN_M, world['marginMm'] / 1000.0)
        scene, model = cell_scene(self.arm, world, start, margin)
        motion = motion_request(scene.robot_state, goal, bounds)
        # Reconcile the actual scene, even after an abandoned request or an interlock
        # changing without a cell revision. ADD replaces existing boxes with the same id.
        query = GetPlanningScene.Request()
        query.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
        old = call(self.get_scene, query, deadline).scene.world.collision_objects
        wanted = {obj.id for obj in scene.world.collision_objects}
        scene.world.collision_objects.extend(
            CollisionObject(id=obj.id, operation=CollisionObject.REMOVE)
            for obj in old if obj.id.startswith(ZONE_PREFIX) and obj.id not in wanted)
        if not call(self.apply_scene, ApplyPlanningScene.Request(scene=scene), deadline).success:
            raise NoPath('MoveIt rejected the planning scene')
        motion.allowed_planning_time = remaining(deadline) * 0.7
        query = GetMotionPlan.Request(motion_plan_request=motion)
        result = call(self.solve, query, deadline).motion_plan_response
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            error = result.error_code
            detail = f': {error.message}' if error.message else ''
            raise NoPath(f'MoveIt found no valid path (error {error.val}){detail}')
        points = waypoints(result.trajectory.joint_trajectory, start, goal, bounds)
        return shortcuts(model, points, margin, maximum, deadline)
