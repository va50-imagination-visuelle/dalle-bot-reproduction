#!/usr/bin/env python3
"""Execute a utensil move with MoveIt and a measured workspace."""
import argparse
import json
import copy
import math
import sys
import time
from contextlib import contextmanager

import actionlib
import moveit_commander
import numpy as np
import rospkg
import rospy
import rostopic
import tf
from geometry_msgs.msg import PoseStamped
from actionlib_msgs.msg import GoalStatus
from moveit_msgs.msg import (Constraints, ExecuteTrajectoryAction, ExecuteTrajectoryGoal,
                             MoveItErrorCodes, OrientationConstraint, AllowedCollisionEntry,
                             PlanningScene, PlanningSceneComponents)
from moveit_msgs.srv import (GetPositionFK, GetPositionFKRequest, GetPlanningScene,
                             ApplyPlanningScene)
from tf.transformations import (inverse_matrix, quaternion_from_matrix, quaternion_matrix,
                                quaternion_slerp)
from trajectory_msgs.msg import JointTrajectory

# Also work from the Catkin-generated executable in devel/lib.
sys.path.insert(0, rospkg.RosPack().get_path('va50_robot_control') + '/script')
import plan_fork_pregrasp as fork

GRASP_MAX_SLIP = 0.005  # metres; provisional simulation thresholds
GRASP_MAX_ROTATION = math.radians(10.0)
GRASP_TEST_WAIT = 3.0
GRASP_TEST_STEP = 0.01
# Distance from gripper_grasping_frame to the finger tips in the calibrated
# gripper geometry. Measure this on the fitted gripper before using this setup.
FINGER_TIP_REACH = 0.100
FINGER_TABLE_CLEARANCE = 0.003
TEST_LIFT_DISTANCE = 0.015
DEFAULT_GRASP_ALONG = -0.029
DEFAULT_FINGER_OVERTRAVEL = 0.0015
UTENSIL_SIZES = {'fork': fork.FORK_SIZE, 'knife': (0.0245, 0.208, 0.00777)}
SCENE_SIZES = dict(UTENSIL_SIZES, plate=(0.189, 0.189, 0.0187))
OBJECT_IDS = dict(fork=fork.FORK_OBJECT_ID, knife='perception_obstacle_knife',
                  plate='perception_obstacle_plate')


def read_move(topic, timeout, max_age, object_name):
    deadline = time.monotonic() + timeout
    message_class, resolved = None, None
    while not rospy.is_shutdown() and time.monotonic() < deadline:
        message_class, resolved, _ = rostopic.get_topic_class(topic, blocking=False)
        if message_class is not None:
            break
        time.sleep(0.1)
    if message_class is None or not message_class._type.endswith('/ObjectMove3DArray'):
        raise RuntimeError('Expected an ObjectMove3DArray on {}'.format(topic))
    msg = rospy.wait_for_message(resolved, message_class, timeout=max(0.1, deadline - time.monotonic()))
    matches = [m for m in msg.moves if m.label.lower() == object_name]
    if len(matches) != 1:
        raise RuntimeError('Expected exactly one {} in the message; found {}'.format(object_name, len(matches)))
    rospy.loginfo('Processing %s', object_name)
    move = copy.deepcopy(matches[0])
    for name in ('initial_pose', 'target_pose'):
        stamped = getattr(move, name)
        if stamped.header.frame_id != fork.PLANNING_FRAME:
            raise RuntimeError('{} must use frame {}'.format(name, fork.PLANNING_FRAME))
        fork.normalized_pose(stamped)
        if stamped.header.stamp != rospy.Time(0):
            age = (rospy.Time.now() - stamped.header.stamp).to_sec()
            if age < -0.1 or age > max_age:
                raise RuntimeError('{} timestamp is invalid or stale ({:.2f} s)'.format(name, age))
    return move


def table_edge_clearance(pose, table, size):
    """Minimum signed distance of the footprint corners to the tabletop edge."""
    relative = inverse_matrix(fork.pose_matrix(table)).dot(fork.pose_matrix(pose))
    return min(fork.TABLE_TOP_SIZE[i] / 2 - abs(relative.dot((x, y, 0, 1))[i])
               for x in (-size[0] / 2, size[0] / 2)
               for y in (-size[1] / 2, size[1] / 2) for i in (0, 1))


def support_edge_margin(pose, table, size):
    """Allow an inward recovery of a flat utensil with its centre on the table."""
    relative = inverse_matrix(fork.pose_matrix(table)).dot(fork.pose_matrix(pose))
    if any(abs(relative[i, 3]) >= fork.TABLE_TOP_SIZE[i] / 2 for i in (0, 1)):
        raise RuntimeError('Utensil centre is outside the tabletop')
    return min(.020, table_edge_clearance(pose, table, size))


def validate_target(initial, target, table, size, edge_margin=.020):
    # The existing grasp is top-down on a horizontal table; arbitrary 6D poses
    # require a different grasp and collision model.
    for pose in (initial, target):
        z_axis = fork.pose_matrix(pose)[:3, 2]
        if np.linalg.norm(z_axis - np.array([0., 0., 1.])) > 0.05:
            raise RuntimeError('Utensil must have local +Z aligned with the table normal')
    if abs(target.position.z - initial.position.z) > 0.01:
        raise RuntimeError('Target must be at the same table height as the initial utensil')
    if table_edge_clearance(target, table, size) < edge_margin - 1e-6:
        raise RuntimeError('Target footprint is too close to the table edge')


def matrix_pose(matrix):
    pose = PoseStamped().pose
    pose.position.x, pose.position.y, pose.position.z = matrix[:3, 3]
    q = quaternion_from_matrix(matrix)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
    return pose


def read_tracked_pose(listener, name):
    frame = 'va50_tracked/' + name
    base = fork.PLANNING_FRAME
    try:
        listener.waitForTransform(base, frame, rospy.Time(0), rospy.Duration(1.0))
        stamp = listener.getLatestCommonTime(base, frame)
        age = (rospy.Time.now() - stamp).to_sec()
        if (name != 'table_dining' or stamp != rospy.Time(0)) and (
                stamp == rospy.Time(0) or not -0.1 <= age <= 0.25):
            raise RuntimeError('Tracked pose for {} is stale ({:.3f} s)'.format(name, age))
        translation, rotation = listener.lookupTransform(base, frame, stamp)
    except tf.Exception as error:
        raise RuntimeError('Tracking unavailable for {}: {}'.format(name, error)) from error
    pose = PoseStamped()
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = translation
    (pose.pose.orientation.x, pose.pose.orientation.y,
     pose.pose.orientation.z, pose.pose.orientation.w) = rotation
    return fork.normalized_pose(pose).pose


def verify_object_stayed_put(read_object, reference):
    position, angle = fork.pose_error(read_object(), reference)
    if position > 0.005 or angle > 0.020:
        raise RuntimeError('Utensil moved ({:.3f} m, {:.3f} rad); discard this plan'
                           .format(position, angle))


def model_poses(initial, target, observed, directed=False):
    """Map perception's local X onto the fork model's +Y."""
    axes = []
    for pose in (initial, target):
        rotation = fork.pose_matrix(pose)[:3, :3]
        if abs(rotation[2, 2]) < 0.95:
            raise RuntimeError('Perception optical Z is not approximately vertical')
        axis = rotation[:2, 0]
        norm = np.linalg.norm(axis)
        if norm < 0.95:
            raise RuntimeError('Perceived utensil axis is not approximately horizontal')
        axes.append(axis / norm)
    model_y = fork.pose_matrix(observed)[:2, 1]
    model_y = model_y / np.linalg.norm(model_y)
    alignment = float(np.dot(axes[0], model_y))
    if abs(alignment) < math.cos(0.20):
        raise RuntimeError('Perceived utensil axis differs from the observed pose by more than 0.20 rad')
    if directed:
        if alignment < 0:
            raise RuntimeError('Perceived handle direction is reversed relative to the tracked object')
    else:
        if alignment < 0:
            axes[0] = -axes[0]
        if np.dot(axes[0], axes[1]) < 0:
            axes[1] = -axes[1]

    result = []
    for source, axis in zip((initial, target), axes):
        matrix = np.eye(4)
        matrix[:3, 0] = (axis[1], -axis[0], 0.)
        matrix[:3, 1] = (axis[0], axis[1], 0.)
        matrix[:3, 3] = (source.position.x, source.position.y, source.position.z)
        result.append(matrix_pose(matrix))
    return result


def add_other_obstacles(scene, read_pose, selected, padding=0.0):
    obstacles = []
    for name, size in SCENE_SIZES.items():
        if name == selected:
            continue
        obstacle = PoseStamped()
        obstacle.header.frame_id = fork.PLANNING_FRAME
        obstacle.pose = read_pose(name)
        object_id = OBJECT_IDS[name]
        collision = copy.deepcopy(obstacle)
        collision.pose.position.z += padding
        scene.add_box(object_id, collision, size=tuple(value + 2 * padding for value in size))
        fork.wait_for_scene_objects(scene, (object_id,))
        obstacles.append((name, obstacle.pose, size))
    return obstacles


def rectangle_clearance(pose_a, size_a, pose_b, size_b):
    """Signed separation of two tabletop boxes along their best separating axis."""
    a, b = fork.pose_matrix(pose_a), fork.pose_matrix(pose_b)
    axes_a = [a[:2, i] / np.linalg.norm(a[:2, i]) for i in (0, 1)]
    axes_b = [b[:2, i] / np.linalg.norm(b[:2, i]) for i in (0, 1)]
    delta = b[:2, 3] - a[:2, 3]
    separation = -float('inf')
    for axis in axes_a + axes_b:
        ra = sum((size_a[i] / 2.0) * abs(np.dot(axis, axes_a[i])) for i in (0, 1))
        rb = sum((size_b[i] / 2.0) * abs(np.dot(axis, axes_b[i])) for i in (0, 1))
        separation = max(separation, abs(np.dot(delta, axis)) - ra - rb)
    return separation


def rectangles_overlap(pose_a, size_a, pose_b, size_b, margin=0.01):
    """Conservative 2D separating-axis test for tabletop collision boxes."""
    return rectangle_clearance(pose_a, size_a, pose_b, size_b) <= margin


def closing_pose(pregrasp, tool_to_grasp, surface_z, extra_descent):
    """Set the closing height from the table and the fitted finger geometry."""
    grasp = fork.pose_matrix(pregrasp.pose).dot(tool_to_grasp)
    grasp[2, 3] = surface_z + FINGER_TIP_REACH + FINGER_TABLE_CLEARANCE - extra_descent
    return matrix_pose(grasp.dot(inverse_matrix(tool_to_grasp)))


def choose_target(initial, requested, table, closing, obstacles, size, max_offset=0.03,
                  slide_release_state=None, require_ik=True):
    """Try bounded displacements and reject unsafe/unreachable place poses.

    IK is a necessary endpoint check, not a guarantee of a complete trajectory.
    The actual transfer and descent remain collision-checked after grasping.
    """
    surface_z = table.position.z + fork.TABLE_TOP_CENTER_Z + fork.TABLE_TOP_SIZE[2] / 2.0
    object_z = surface_z + size[2] / 2.0
    if abs(requested.position.z - object_z) > 0.03:
        raise RuntimeError('Requested target height differs from the table by more than 3 cm')
    grasp_tool = fork.pose_matrix(closing)
    object_to_tool = inverse_matrix(fork.pose_matrix(initial)).dot(grasp_tool)
    offsets = [(0., 0.)]
    for radius in (0.01, 0.02, 0.03):
        for i in range(8):
            offsets.append((radius * math.cos(i * math.pi / 4),
                            radius * math.sin(i * math.pi / 4)))
    if max_offset > 0.03:
        grid_radius = int(math.floor(max_offset / 0.01 + 1e-9))
        extra = []
        for ix in range(-grid_radius, grid_radius + 1):
            for iy in range(-grid_radius, grid_radius + 1):
                dx, dy = ix * 0.01, iy * 0.01
                radius = math.hypot(dx, dy)
                if 0.03 < radius <= max_offset + 1e-9:
                    extra.append((radius, dx, dy))
        offsets.extend((dx, dy) for _, dx, dy in sorted(extra))
    blockers = set()
    for dx, dy in offsets:
        candidate = copy.deepcopy(requested)
        candidate.position.x += dx
        candidate.position.y += dy
        candidate.position.z = object_z
        try:
            validate_target(initial, candidate, table, size)
        except RuntimeError:
            continue
        overlaps = {name for name, pose, obstacle_size in obstacles
                    if rectangles_overlap(candidate, size, pose, obstacle_size)}
        if overlaps:
            blockers.update(overlaps)
            continue
        if slide_release_state is not None and next(
                table_slide_routes(initial, candidate, table, obstacles, size), None) is None:
            continue
        tool_target = fork.pose_matrix(candidate).dot(object_to_tool)
        if slide_release_state is None:
            tool_target[2, 3] += fork.PLACE_RELEASE_CLEARANCE
        stamped = PoseStamped()
        stamped.header.frame_id = fork.PLANNING_FRAME
        stamped.pose = matrix_pose(tool_target)
        if require_ik and fork.validate_ik(stamped, True, robot_state=slide_release_state,
                                           timeout=.8 if slide_release_state is not None else 3.0) != 1:
            continue
        rospy.loginfo('Place candidate: delta=(%.3f, %.3f, %.3f) m; %s',
                      dx, dy, object_z - requested.position.z,
                      'endpoint IK valid' if require_ik else 'checking the measured slide trajectories')
        return candidate
    detail = ': nearby obstacles include ' + ', '.join(sorted(blockers)) if blockers else ''
    raise RuntimeError('No collision-free reachable place endpoint within {:.0f} mm of target{}'
                       .format(1000 * max_offset, detail))


def relative_object_pose(group, read_object):
    """Measured object pose in the tool frame."""
    return object_in_tool(group.get_current_pose(fork.EEF_LINK).pose, read_object())


def object_in_tool(tool, object_pose):
    return matrix_pose(inverse_matrix(fork.pose_matrix(tool)).dot(fork.pose_matrix(object_pose)))


class GraspUnstable(RuntimeError):
    """The object has moved outside the allowable grip tolerance."""


def check_grasp(reference, group, read_object, label):
    current = relative_object_pose(group, read_object)
    slip, rotation = fork.pose_error(current, reference)
    rospy.loginfo('%s: relative slip %.4f m; rotation %.2f deg',
                  label, slip, math.degrees(rotation))
    if slip > GRASP_MAX_SLIP or rotation > GRASP_MAX_ROTATION:
        raise GraspUnstable('{}: unstable grasp (slip {:.4f} m, rotation {:.2f} deg); '
                           'gripper remains closed'.format(label, slip, math.degrees(rotation)))


class CartesianPathUnavailable(RuntimeError):
    """A complete collision-checked Cartesian path was not found."""


def execute_slow_cartesian(group, robot, end, label, alternate_transfer=False,
                           monitor_grasp=None):
    candidates = [('direct', [end])]
    if alternate_transfer:
        start = group.get_current_pose(fork.EEF_LINK).pose
        translated = copy.deepcopy(start)
        translated.position = copy.deepcopy(end.position)
        rotated = copy.deepcopy(start)
        rotated.orientation = copy.deepcopy(end.orientation)
        candidates.extend((('translate then rotate', [translated, end]),
                           ('rotate then translate', [rotated, end])))
    best_fraction = 0.
    best_trajectory = None
    best_duration = float('inf')
    best_description = None
    current_state = robot.get_current_state()
    for description, waypoints in candidates:
        trajectory, fraction = group.compute_cartesian_path(
            waypoints, 0.002, 0.0, avoid_collisions=True)
        best_fraction = max(best_fraction, fraction)
        if fraction < 0.999 or not trajectory.joint_trajectory.points:
            rospy.loginfo('%s: %s path covered %.1f%%', label, description, 100 * fraction)
            continue
        timed = group.retime_trajectory(current_state, trajectory,
                                        velocity_scaling_factor=0.05,
                                        acceleration_scaling_factor=0.05)
        if not timed.joint_trajectory.points:
            rospy.logwarn('%s: retiming failed for %s', label, description)
            continue
        duration = timed.joint_trajectory.points[-1].time_from_start.to_sec()
        rospy.loginfo('%s: %s complete path duration %.1f s', label, description, duration)
        if duration < best_duration:
            best_trajectory = timed
            best_duration = duration
            best_description = description
        if not alternate_transfer:
            break
    if best_trajectory is None:
        raise CartesianPathUnavailable('{} cannot be planned ({:.1f}%)'.format(
            label, 100 * best_fraction))
    rospy.loginfo('%s planned (%s)', label, best_description)
    if monitor_grasp is None:
        if not group.execute(best_trajectory, wait=True):
            group.stop()
            raise RuntimeError('{} execution failed'.format(label))
        group.stop()
        return

    execute_monitored_trajectory(group, best_trajectory, label, monitor_grasp)


def execute_monitored_trajectory(group, trajectory, label, monitor_grasp):
    client = actionlib.SimpleActionClient('/execute_trajectory', ExecuteTrajectoryAction)
    if not client.wait_for_server(rospy.Duration(5)):
        raise RuntimeError('MoveIt trajectory action unavailable')
    monitor_grasp()
    client.send_goal(ExecuteTrajectoryGoal(trajectory=trajectory))
    try:
        while not client.wait_for_result(rospy.Duration(0.2)):
            if rospy.is_shutdown():
                raise RuntimeError('Shutdown during {}'.format(label))
            monitor_grasp()
        result = client.get_result()
        if (client.get_state() != GoalStatus.SUCCEEDED or result is None
                or result.error_code.val != MoveItErrorCodes.SUCCESS):
            raise RuntimeError('{} execution failed'.format(label))
        monitor_grasp()
    except Exception:
        client.cancel_goal()
        group.stop()
        client.wait_for_result(rospy.Duration(2))
        raise
    finally:
        group.stop()


@contextmanager
def allow_table_support(object_id):
    """Permit the held utensil to remain supported by the tabletop."""
    get = rospy.ServiceProxy('/get_planning_scene', GetPlanningScene)
    apply = rospy.ServiceProxy('/apply_planning_scene', ApplyPlanningScene)
    original = get(PlanningSceneComponents(
        components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)).scene.allowed_collision_matrix
    matrix = copy.deepcopy(original)
    for name in (object_id, fork.TABLE_OBJECT_ID):
        if name not in matrix.entry_names:
            matrix.entry_names.append(name)
            for row in matrix.entry_values:
                row.enabled.append(False)
            matrix.entry_values.append(AllowedCollisionEntry(
                enabled=[False] * len(matrix.entry_names)))
    i = matrix.entry_names.index(object_id)
    j = matrix.entry_names.index(fork.TABLE_OBJECT_ID)
    matrix.entry_values[i].enabled[j] = True
    matrix.entry_values[j].enabled[i] = True
    if not apply(PlanningScene(is_diff=True, allowed_collision_matrix=matrix)).success:
        raise RuntimeError('Cannot enable utensil contact with the tabletop')
    try:
        yield
    finally:
        if not apply(PlanningScene(is_diff=True, allowed_collision_matrix=original)).success:
            raise RuntimeError('Cannot restore the collision matrix')


def interpolate_planar(start, end):
    """Sample the swept footprint, including orientation during turns."""
    translation, angle = fork.pose_error(start, end)
    count = max(1, int(math.ceil(max(translation / .005, angle / .035))))
    a = start.orientation
    b = end.orientation
    for index in range(1, count + 1):
        t = index / float(count)
        pose = copy.deepcopy(start)
        pose.position.x += t * (end.position.x - start.position.x)
        pose.position.y += t * (end.position.y - start.position.y)
        pose.position.z += t * (end.position.z - start.position.z)
        q = quaternion_slerp((a.x, a.y, a.z, a.w), (b.x, b.y, b.z, b.w), t)
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
        yield pose


def table_slide_routes(initial, target, table, obstacles, size):
    """Find tabletop routes with the knife still within the table footprint."""
    def at(x, y, orientation):
        pose = copy.deepcopy(orientation)
        pose.position.x, pose.position.y = x, y
        pose.position.z = initial.position.z
        return pose

    start = copy.deepcopy(initial)
    # A resting object can begin inside the desired margin. Permit a route
    # that does not reduce its measured edge clearance and ends at the target.
    route_margin = support_edge_margin(start, table, size)
    end = at(target.position.x, target.position.y, target)
    translated = at(end.position.x, end.position.y, start)
    rotated = at(start.position.x, start.position.y, end)
    translated_y = at(start.position.x, end.position.y, start)
    candidates = [[rotated, end], [end], [translated, end],
                  [translated_y, translated, end], [translated_y,
                   at(start.position.x, end.position.y, end), end]]
    for y in (start.position.y + .025, start.position.y - .025,
              start.position.y + .050, start.position.y - .050):
        a = at(start.position.x, y, start)
        b = at(end.position.x, y, start)
        candidates.append([a, b, translated, end])
        candidates.append([a, at(start.position.x, y, end), at(end.position.x, y, end), end])
    # The table is almost aligned with base_footprint. Sample both lanes in
    # XY; the footprint and every MoveIt trajectory are checked below.
    for lane in np.arange(table.position.x - .20, table.position.x + .21, .02):
        a = at(lane, start.position.y, start)
        b = at(lane, end.position.y, start)
        candidates.append([a, b, translated, end])
        candidates.append([a, b, at(lane, end.position.y, end), end])
        for y in (end.position.y - .06, end.position.y + .06, end.position.y - .10):
            c = at(lane, y, start)
            d = at(lane, y, end)
            candidates.append([a, c, d, at(end.position.x, y, end), end])
    for path in candidates:
        previous = start
        valid = True
        for waypoint in path:
            for sample in interpolate_planar(previous, waypoint):
                try:
                    validate_target(start, sample, table, size, edge_margin=route_margin)
                except RuntimeError:
                    valid = False
                    break
                if any(rectangles_overlap(sample, size, pose, box)
                       for _, pose, box in obstacles):
                    valid = False
                    break
            if not valid:
                break
            previous = waypoint
        if valid:
            yield path


def update_slide_attachment(scene, object_id, pose, size):
    """Refresh the collision geometry after a measured contact motion."""
    scene.remove_attached_object(fork.EEF_LINK, name=object_id)
    scene.remove_world_object(object_id)
    fork.wait_for_scene_object_removed(scene, object_id)
    collision = PoseStamped()
    collision.header.frame_id = fork.PLANNING_FRAME
    collision.pose = pose
    scene.add_box(object_id, collision, size=size)
    fork.wait_for_scene_objects(scene, (object_id,))
    scene.attach_box(fork.EEF_LINK, object_id, touch_links=list(fork.GRIPPER_TOUCH_LINKS))
    fork.wait_for_attached_object(scene, object_id)


class SlideInterrupted(RuntimeError):
    """The monitored slide was stopped before the next contact motion."""


def execute_table_slide(group, robot, read_object, table, obstacles, target, size,
                        object_id, scene, read_pose):
    """Use small measured contact motions with refreshed collision geometry."""
    surface = table.position.z + fork.TABLE_TOP_CENTER_Z + fork.TABLE_TOP_SIZE[2] / 2
    initial_margin = min(0., support_edge_margin(read_object(), table, size))

    def planar_pose(pose):
        rotation = fork.pose_matrix(pose)
        yaw = math.atan2(rotation[1, 0], rotation[0, 0])
        matrix = np.eye(4)
        matrix[:2, :2] = ((math.cos(yaw), -math.sin(yaw)),
                           (math.sin(yaw), math.cos(yaw)))
        matrix[:3, 3] = rotation[:3, 3]
        return matrix_pose(matrix)

    def check_support(pose):
        for name, previous, _ in obstacles:
            verify_object_stayed_put(lambda: read_pose(name), previous)
        rotation = fork.pose_matrix(pose)
        bottom = pose.position.z - np.abs(rotation[2, :3]).dot(np.array(size) / 2)
        if abs(bottom - surface) > .004 or rotation[2, 2] < math.cos(math.radians(8)):
            raise SlideInterrupted('Utensil is no longer supported by the table')
        planar = planar_pose(pose)
        planar.position.z = target.position.z
        support_edge_margin(planar, table, size)
        validate_target(target, planar, table, size, edge_margin=initial_margin)
        if any(rectangles_overlap(planar, size, other, box, margin=.005)
               for _, other, box in obstacles):
            raise RuntimeError('Utensil approached another object during slide')

    commanded_clearance = .007

    def clearance():
        grasp = fork.pose_matrix(group.get_current_pose(fork.GRASP_FRAME).pose)
        return grasp[2, 3] + FINGER_TIP_REACH * grasp[2, 0] - surface

    def perform_step(step):
        # The arm has a small downward tracking error. Correct the absolute
        # commanded height on each step instead of accumulating that error.
        if clearance() < .0015:
            with allow_table_support(object_id):
                raised = group.get_current_pose(fork.EEF_LINK).pose
                raised.position.z += commanded_clearance - clearance()
                trajectory, fraction = group.compute_cartesian_path(
                    [raised], .006, 0.0, avoid_collisions=True)
                if fraction < .999:
                    raise RuntimeError('Cannot recover finger clearance above table')
                timed = group.retime_trajectory(robot.get_current_state(), trajectory,
                                                velocity_scaling_factor=.05,
                                                acceleration_scaling_factor=.05)
                execute_monitored_trajectory(group, timed, 'Recover slide clearance',
                                             lambda: check_support(read_object()))
        initial = read_object()
        check_support(initial)
        planar = planar_pose(initial)
        planar_goal = copy.deepcopy(target)
        planar_goal.position.z = planar.position.z
        pos_error, angle_error = fork.pose_error(planar, planar_goal)
        rospy.loginfo('Table slide step %d: remaining %.1f mm / %.1f deg',
                      step, 1000 * pos_error, math.degrees(angle_error))
        if pos_error <= .012 and angle_error <= .10:
            return group.get_current_pose(fork.EEF_LINK).pose
        tool = group.get_current_pose(fork.EEF_LINK).pose
        grasp = group.get_current_pose(fork.GRASP_FRAME).pose
        tool_to_grasp = inverse_matrix(fork.pose_matrix(tool)).dot(fork.pose_matrix(grasp))
        grasp_to_tool = inverse_matrix(tool_to_grasp)
        object_to_grasp = inverse_matrix(fork.pose_matrix(planar)).dot(fork.pose_matrix(grasp))
        contact = inverse_matrix(fork.pose_matrix(initial)).dot(fork.pose_matrix(grasp))
        if abs(contact[1, 3]) > size[1] / 2 - .030 or abs(contact[0, 3]) > .006:
            raise RuntimeError('Utensil has moved beyond the usable gripping region')
        reference = object_in_tool(tool, initial)
        def monitor():
            current = read_object()
            check_support(current)
            if clearance() < .001:
                raise SlideInterrupted('Finger clearance is too small during slide')
            relative = object_in_tool(group.get_current_pose(fork.EEF_LINK).pose, current)
            delta = inverse_matrix(fork.pose_matrix(reference)).dot(fork.pose_matrix(relative))
            _, angle = fork.pose_error(reference, relative)
            if abs(delta[0, 3]) > .005 or abs(delta[1, 3]) > .012 or angle > GRASP_MAX_ROTATION:
                raise SlideInterrupted('Slide contact lost: lateral %.1f mm, axial %.1f mm, angle %.1f deg'
                                   % (1000*delta[0, 3], 1000*delta[1, 3], math.degrees(angle)))
        update_slide_attachment(scene, object_id, initial, size)
        best = None
        with allow_table_support(object_id):
            for path in table_slide_routes(planar, planar_goal, table, obstacles, size):
                # Choose a short motion from the first nontrivial waypoint.
                waypoint = next((pose for pose in path if
                                 fork.pose_error(planar, pose)[0] > .003 or
                                 fork.pose_error(planar, pose)[1] > .10), None)
                if waypoint is None:
                    continue
                distance, angle = fork.pose_error(planar, waypoint)
                count = max(1, int(math.ceil(max(distance / .012, angle / .14))))
                samples = list(interpolate_planar(planar, waypoint))
                waypoint = samples[max(0, math.ceil(len(samples) / count) - 1)]
                desired_grasp = fork.pose_matrix(waypoint).dot(object_to_grasp)
                # Maintain an absolute vertical grasp orientation and height
                # instead of carrying the previous wrist tracking error forward.
                desired_grasp[:3, 0] = (0., 0., -1.)
                desired_grasp[2, 2] = 0.
                desired_grasp[:3, 2] /= np.linalg.norm(desired_grasp[:3, 2])
                desired_grasp[:3, 1] = np.cross(desired_grasp[:3, 2], desired_grasp[:3, 0])
                desired_grasp[2, 3] = surface + FINGER_TIP_REACH + commanded_clearance
                tool_goal = matrix_pose(desired_grasp.dot(grasp_to_tool))
                trajectory, fraction = group.compute_cartesian_path(
                    [tool_goal], .002, 0.0, avoid_collisions=True)
                if fraction < .999 or not trajectory.joint_trajectory.points:
                    continue
                points = trajectory.joint_trajectory.points
                joint_positions = np.array([point.positions for point in points])
                if (len(points) > 1 and
                        (np.max(np.abs(np.diff(joint_positions, axis=0))) > .15
                         or np.max(np.ptp(joint_positions, axis=0)) > .45)):
                    rospy.logwarn('Rejecting a large joint displacement during a short slide')
                    continue
                best = group.retime_trajectory(robot.get_current_state(), trajectory,
                                               velocity_scaling_factor=.05,
                                               acceleration_scaling_factor=.05)
                if best.joint_trajectory.points:
                    break
                best = None
            if best is None:
                raise RuntimeError('No collision-free tabletop slide step found')
            execute_monitored_trajectory(group, best, 'Table slide', monitor)
        rospy.sleep(.2)
        after = read_object()
        movement, rotation = fork.pose_error(initial, after)
        if movement < .001 and rotation < .015:
            raise SlideInterrupted('Utensil did not advance during the slide step')
    consecutive_interruptions = 0
    for step in range(90):
        try:
            release = perform_step(step)
            if release is not None:
                return release
            consecutive_interruptions = 0
        except SlideInterrupted as error:
            consecutive_interruptions += 1
            if consecutive_interruptions > 3:
                raise
            rospy.logwarn('Slide interrupted: %s. Waiting for the utensil to settle.', error)
            deadline = time.monotonic() + 3.
            while True:
                try:
                    check_support(read_object())
                    break
                except SlideInterrupted:
                    if time.monotonic() >= deadline:
                        raise
                    rospy.sleep(.10)
            # Update the tool reference and attached collision box on the
            # next step. Correct small downward tracking errors as well.
            if clearance() < .0025:
                commanded_clearance = min(.009, commanded_clearance + .001)
            rospy.loginfo('Supported utensil settled; replanning the slide')
    raise RuntimeError('Table slide step limit reached')


def execute_level_transfer(group, robot, target, read_object, grasp_reference):
    """Plan a collision-checked joint-space transfer with the utensil level."""
    monitor = lambda: check_grasp(grasp_reference, group, read_object, 'Transfer')
    monitor()
    object_pose = read_object()
    tool_pose = group.get_current_pose(fork.EEF_LINK).pose
    object_to_tool = inverse_matrix(fork.pose_matrix(object_pose)).dot(fork.pose_matrix(tool_pose))
    tool_to_object = inverse_matrix(object_to_tool)
    if fork.pose_matrix(object_pose)[2, 2] < math.cos(math.radians(15)):
        raise RuntimeError('Utensil is not sufficiently level for transfer')

    grasp_frame = group.get_current_pose(fork.GRASP_FRAME).pose
    orientation = OrientationConstraint()
    orientation.header.frame_id = fork.PLANNING_FRAME
    orientation.link_name = fork.GRASP_FRAME
    orientation.orientation = grasp_frame.orientation
    # Local +X of the grasp frame points down. Rotation about it changes yaw.
    orientation.absolute_x_axis_tolerance = math.pi
    orientation.absolute_y_axis_tolerance = 0.2
    orientation.absolute_z_axis_tolerance = 0.2
    orientation.weight = 1.0
    constraints = Constraints()
    constraints.orientation_constraints = [orientation]
    group.set_path_constraints(constraints)
    fk = rospy.ServiceProxy('/compute_fk', GetPositionFK)
    try:
        for height in (0.03, 0.06):
            monitor()
            above = fork.pose_matrix(target)
            above[2, 3] += height
            goal = PoseStamped()
            goal.header.frame_id = fork.PLANNING_FRAME
            goal.pose = matrix_pose(above.dot(object_to_tool))
            group.set_pose_target(goal, fork.EEF_LINK)
            planned, trajectory, _, _ = group.plan()
            group.clear_pose_targets()
            monitor()
            if not planned or not trajectory.joint_trajectory.points:
                continue
            start_state = robot.get_current_state()
            for waypoint in trajectory.joint_trajectory.points:
                state = copy.deepcopy(start_state)
                positions = dict(zip(state.joint_state.name, state.joint_state.position))
                positions.update(zip(trajectory.joint_trajectory.joint_names, waypoint.positions))
                state.joint_state.position = [positions[name] for name in state.joint_state.name]
                request = GetPositionFKRequest()
                request.header.frame_id = fork.PLANNING_FRAME
                request.fk_link_names = [fork.EEF_LINK]
                request.robot_state = state
                result = fk(request)
                if result.error_code.val != MoveItErrorCodes.SUCCESS or not result.pose_stamped:
                    raise RuntimeError('Cannot verify utensil orientation along transfer')
                predicted = fork.pose_matrix(result.pose_stamped[0].pose).dot(tool_to_object)
                if predicted[2, 2] < math.cos(math.radians(15)):
                    break
                monitor()
            else:
                fork.verify_plan_endpoint(robot, trajectory, goal)
                timed = group.retime_trajectory(
                    start_state, trajectory, velocity_scaling_factor=0.05,
                    acceleration_scaling_factor=0.05)
                if not timed.joint_trajectory.points:
                    continue
                rospy.loginfo('Level transfer planned at %.0f mm clearance', 1000 * height)
                execute_monitored_trajectory(group, timed, 'Level transfer', monitor)
                return goal.pose, above, object_to_tool
    finally:
        group.clear_pose_targets()
        group.clear_path_constraints()
    raise RuntimeError('No collision-free level transfer found')


def verify_grasp_stability(group, robot, read_object, before_lift, target):
    # Compare to immediately after closing so that motion during the lift is
    # also detected. Sampling catches transient slipping during the hold.
    check_grasp(before_lift, group, read_object, 'After lift')
    deadline = rospy.Time.now() + rospy.Duration(GRASP_TEST_WAIT)
    while not rospy.is_shutdown() and rospy.Time.now() < deadline:
        rospy.sleep(0.2)
        check_grasp(before_lift, group, read_object, 'Hold test')
    if rospy.is_shutdown():
        raise RuntimeError('Shutdown during grasp stability test')

    start = group.get_current_pose(fork.EEF_LINK).pose
    current_object = read_object()
    dx = target.position.x - current_object.position.x
    dy = target.position.y - current_object.position.y
    length = math.hypot(dx, dy)
    if length < 1e-6:
        raise RuntimeError('Cannot choose a direction for the grasp translation test')
    end = copy.deepcopy(start)
    end.position.x += GRASP_TEST_STEP * dx / length
    end.position.y += GRASP_TEST_STEP * dy / length
    execute_slow_cartesian(
        group, robot, end, 'Grasp translation test',
        monitor_grasp=lambda: check_grasp(before_lift, group, read_object, 'Translation'))
    rospy.sleep(0.5)
    check_grasp(before_lift, group, read_object, 'Translation test')
    rospy.loginfo('Grasp stability test passed')


def check_transfer(group, robot, read_object, tool_goal, object_goal, grasp_reference):
    for attempt in range(2):
        tool = group.get_current_pose(fork.EEF_LINK).pose
        carried = read_object()
        tool_error, tool_angle = fork.pose_error(tool, tool_goal)
        slip, slip_angle = fork.pose_error(object_in_tool(tool, carried), grasp_reference)
        position, angle = fork.pose_error(carried, object_goal)
        rospy.loginfo('Transfer check: tool error %.1f mm / %.1f deg; '
                      'grasp change %.1f mm / %.1f deg; object error %.1f mm / %.1f deg',
                      1000 * tool_error, math.degrees(tool_angle),
                      1000 * slip, math.degrees(slip_angle),
                      1000 * position, math.degrees(angle))
        if slip > GRASP_MAX_SLIP or slip_angle > GRASP_MAX_ROTATION:
            raise RuntimeError('Grasp changed during transfer; gripper remains closed')
        if position <= fork.PLACE_POSITION_TOLERANCE and angle <= fork.PLACE_ORIENTATION_TOLERANCE:
            return
        if (attempt == 0 and 0.003 < tool_error <= 0.030
                and tool_angle <= GRASP_MAX_ROTATION):
            execute_slow_cartesian(
                group, robot, tool_goal, 'Correct transfer endpoint',
                monitor_grasp=lambda: check_grasp(
                    grasp_reference, group, read_object, 'Transfer correction'))
        else:
            raise RuntimeError('Object outside transfer tolerance; gripper remains closed')


def raise_fingers_for_release(group, robot, object_id, read_object, verify_neighbours, surface):
    """Create vertical finger clearance before opening a supported grasp."""
    reference = read_object()

    def monitor():
        verify_neighbours()
        current = read_object()
        planar = math.hypot(current.position.x - reference.position.x,
                            current.position.y - reference.position.y)
        if planar > .005 or abs(current.position.z - reference.position.z) > .025:
            raise RuntimeError('Utensil shifted while raising the fingers for release')

    for _ in range(2):
        grasp = fork.pose_matrix(group.get_current_pose(fork.GRASP_FRAME).pose)
        clearance = grasp[2, 3] + FINGER_TIP_REACH * grasp[2, 0] - surface
        if clearance >= .012:
            return
        raised = group.get_current_pose(fork.EEF_LINK).pose
        raised.position.z += .017 - clearance
        with allow_table_support(object_id):
            trajectory, fraction = group.compute_cartesian_path([raised], .004, 0.,
                                                                 avoid_collisions=True)
            if fraction < .999 or not trajectory.joint_trajectory.points:
                trajectory, fraction = group.compute_cartesian_path([raised], .008, 0.,
                                                                     avoid_collisions=True)
            if fraction < .999 or not trajectory.joint_trajectory.points:
                raise RuntimeError('Cannot raise the fingers before releasing the utensil')
            timed = group.retime_trajectory(robot.get_current_state(), trajectory,
                                            velocity_scaling_factor=.05,
                                            acceleration_scaling_factor=.05)
            rospy.loginfo('Raising fingers before release')
            execute_monitored_trajectory(group, timed, 'Raise fingers before release', monitor)
    grasp = fork.pose_matrix(group.get_current_pose(fork.GRASP_FRAME).pose)
    if grasp[2, 3] + FINGER_TIP_REACH * grasp[2, 0] - surface < .012:
        raise RuntimeError('Insufficient finger clearance for release')


def recover_supported_grip(read, verify_neighbours, object_name):
    """Release an interrupted tabletop grasp and retreat before regrasping."""
    tools = fork
    size = UTENSIL_SIZES[object_name]
    object_id = OBJECT_IDS[object_name]
    scene = moveit_commander.PlanningSceneInterface(synchronous=True)
    attached = scene.get_attached_objects(list(OBJECT_IDS.values()))
    if set(attached) - {object_id}:
        raise RuntimeError('Another utensil is still held by the gripper')
    group = moveit_commander.MoveGroupCommander(tools.PLANNING_GROUP)
    group.set_pose_reference_frame(tools.PLANNING_FRAME)
    robot = moveit_commander.RobotCommander()
    table = read('table_dining')
    surface = table.position.z + tools.TABLE_TOP_CENTER_Z + tools.TABLE_TOP_SIZE[2] / 2
    gripper = rospy.Publisher('/gripper_controller/command', JointTrajectory, queue_size=1)
    if object_id in attached:
        verify_neighbours()
        measured = read(object_name)
        rotation = tools.pose_matrix(measured)
        bottom = measured.position.z - np.abs(rotation[2, :3]).dot(np.array(size) / 2)
        if abs(bottom - surface) > .025:
            raise RuntimeError('The utensil must be supported before releasing an interrupted grasp')
        rospy.loginfo('Releasing the interrupted utensil grasp')
        # A slip may have already freed the object. Confirm the measured
        # longitudinal separation before removing a stale attachment.
        grasp = tools.pose_matrix(group.get_current_pose(tools.GRASP_FRAME).pose)
        local = inverse_matrix(rotation).dot(grasp)
        separated = (abs(bottom - surface) <= .004 and
                     rotation[2, 2] >= math.cos(math.radians(8)) and
                     abs(local[1, 3]) > size[1] / 2 + .010)
        if not separated:
            # The fingers can be trapped against the tabletop after a lost
            # grasp. Lift away from the table before commanding the jaws open.
            update_slide_attachment(scene, object_id, measured, size)
            raise_fingers_for_release(group, robot, object_id, lambda: read(object_name),
                                      verify_neighbours, surface)
            positions, _ = tools.command_gripper(gripper, size[0] / 2 + .00675)
            if sum(positions) < size[0] + .003:
                raise RuntimeError('Utensil could not be freed from the jaws')
        rospy.sleep(.5)
        scene.remove_attached_object(tools.EEF_LINK, name=object_id)
        scene.remove_world_object(object_id)
        tools.wait_for_scene_object_removed(scene, object_id)
        collision = PoseStamped()
        collision.header.frame_id = tools.PLANNING_FRAME
        collision.pose = read(object_name)
        scene.add_box(object_id, collision, size=size)
        tools.wait_for_scene_objects(scene, (object_id,))

    measured = read(object_name)
    deadline = time.monotonic() + 3.
    while True:
        verify_neighbours()
        measured = read(object_name)
        try:
            validate_target(measured, measured, table, size,
                            edge_margin=support_edge_margin(measured, table, size))
            if abs(measured.position.z - surface - size[2] / 2) > .003:
                raise RuntimeError('Utensil has not settled on the table')
            break
        except RuntimeError:
            if time.monotonic() >= deadline:
                raise
            rospy.sleep(.1)
    pose = PoseStamped()
    pose.header.frame_id = tools.PLANNING_FRAME
    pose.pose = measured
    scene.add_box(object_id, pose, size=size)
    add_other_obstacles(scene, read, object_name)
    grasp = tools.pose_matrix(group.get_current_pose(tools.GRASP_FRAME).pose)
    height = grasp[2, 3] + FINGER_TIP_REACH * grasp[2, 0] - surface
    if height < .045:
        retreat = group.get_current_pose(tools.EEF_LINK).pose
        retreat.position.z += .060 - height

        def monitor_retreat():
            verify_neighbours()
            verify_object_stayed_put(lambda: read(object_name), measured)

        from push_plate_gazebo import allow_finger_contact
        with allow_finger_contact(object_id):
            trajectory, fraction = group.compute_cartesian_path([retreat], .006, 0., avoid_collisions=True)
            if fraction < .999 or not trajectory.joint_trajectory.points:
                # A supported release may start in contact. The first vertical
                # move must end in free space while moving away from the table.
                trajectory, fraction = group.compute_cartesian_path(
                    [retreat], .012, 0., avoid_collisions=True)
            if fraction < .999 or not trajectory.joint_trajectory.points:
                raise RuntimeError('Cannot retreat from the released utensil')
            timed = group.retime_trajectory(robot.get_current_state(), trajectory,
                                            velocity_scaling_factor=.05, acceleration_scaling_factor=.05)
            execute_monitored_trajectory(group, timed, 'Retreat from released utensil',
                                                     monitor_retreat)
    positions, _ = tools.command_gripper(gripper, tools.GRIPPER_OPEN_POSITION)
    if any(abs(value - tools.GRIPPER_OPEN_POSITION) > .003 for value in positions):
        raise RuntimeError('The gripper did not open after retreat')
    verify_neighbours()


def finish_placement(group, scene, gripper, object_id, size, read_object, read_pose,
                     obstacles, target, release, table_slide):
    if table_slide:
        # A few millimetres of tracking error or wrist inclination can trap
        # one finger against the table during opening. Raise both fingers
        # vertically before releasing the measured, supported utensil.
        table = read_pose('table_dining')
        surface = table.position.z + fork.TABLE_TOP_CENTER_Z + fork.TABLE_TOP_SIZE[2] / 2
        def verify_neighbours():
            for name, previous, _ in obstacles:
                verify_object_stayed_put(lambda: read_pose(name), previous)

        raise_fingers_for_release(group, moveit_commander.RobotCommander(), object_id,
                                  read_object, verify_neighbours, surface)
        release = group.get_current_pose(fork.EEF_LINK).pose
    # On a crowded table, opening the jaws fully can hit a neighbouring
    # object. Release with only the clearance needed to free the knife.
    release_opening = size[0] / 2 + .00675 if table_slide else fork.GRIPPER_OPEN_POSITION
    positions, _ = fork.command_gripper(gripper, release_opening)
    if any(abs(value - release_opening) > .003 for value in positions):
        raise RuntimeError('Gripper did not open to the release width')
    scene.remove_attached_object(fork.EEF_LINK, name=object_id)
    scene.remove_world_object(object_id)
    fork.wait_for_scene_object_removed(scene, object_id)
    rospy.sleep(0.5)
    collision = PoseStamped()
    collision.header.frame_id = fork.PLANNING_FRAME
    collision.pose = read_object()
    scene.add_box(object_id, collision, size=size)
    fork.wait_for_scene_objects(scene, (object_id,))
    retreat = copy.deepcopy(release)
    retreat.position.z += fork.LIFT_DISTANCE
    fork.execute_cartesian(group, retreat, 'Place retreat')
    if table_slide:
        positions, _ = fork.command_gripper(gripper, fork.GRIPPER_OPEN_POSITION)
        if any(abs(value - fork.GRIPPER_OPEN_POSITION) > .003 for value in positions):
            raise RuntimeError('Gripper did not fully open after retreat')
    for name, previous, _ in obstacles:
        verify_object_stayed_put(lambda: read_pose(name), previous)
    settled = read_object()
    rospy.sleep(2)
    verify_object_stayed_put(read_object, settled)
    final = read_object()
    p, a = fork.pose_error(final, target)
    if p > fork.PLACE_POSITION_TOLERANCE or a > fork.PLACE_ORIENTATION_TOLERANCE:
        raise RuntimeError('Final pose outside tolerances: {:.3f} m / {:.3f} rad'.format(p, a))
    rospy.loginfo('Pick and place succeeded: error %.4f m / %.4f rad', p, a)
    print('VA50_TARGET ' + json.dumps({
        'object': next(name for name, value in OBJECT_IDS.items() if value == object_id),
        'position': [target.position.x, target.position.y, target.position.z],
        'orientation': [target.orientation.x, target.orientation.y,
                        target.orientation.z, target.orientation.w],
        'position_tolerance': fork.PLACE_POSITION_TOLERANCE,
        'orientation_tolerance': fork.PLACE_ORIENTATION_TOLERANCE,
    }), flush=True)



def run(move, execute, directed=False, extra_descent=0.0, grasp_along=DEFAULT_GRASP_ALONG,
        finger_overtravel=DEFAULT_FINGER_OVERTRAVEL, tracked_scene=False,
        lift_distance=TEST_LIFT_DISTANCE, reverse_grasp=False, max_target_offset=0.03,
        table_slide=False, resume_supported=False, release_supported=False):
    fork.verify_robot_description_resources()
    listener = tf.TransformListener()
    if tracked_scene:
        read_pose = lambda name: read_tracked_pose(listener, name)
    else:
        from gazebo_msgs.srv import GetModelState

        rospy.wait_for_service('/gazebo/get_model_state', timeout=15)
        service = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
        read_pose = lambda name: fork.get_gazebo_model(service, name)
    object_name = move.label.lower()
    size = UTENSIL_SIZES[object_name]
    object_id = OBJECT_IDS[object_name]

    def read_object():
        return read_pose(object_name)

    if release_supported:
        previous = {name: read_pose(name) for name in SCENE_SIZES if name != object_name}
        def verify_neighbours():
            for name, pose in previous.items():
                verify_object_stayed_put(lambda: read_pose(name), pose)
        if not execute:
            raise RuntimeError('Releasing a supported grasp requires --execute')
        recover_supported_grip(read_pose, verify_neighbours, object_name)
        return

    table = read_pose('table_dining')
    observed = read_object()
    perceived_initial, perceived_target = move.initial_pose.pose, move.target_pose.pose
    initial, target = model_poses(perceived_initial, perceived_target, observed, directed)
    position, _ = fork.pose_error(observed, initial)
    if position > 0.015:
        raise RuntimeError('Initial {} centre differs from the observed pose by {:.3f} m; '
                           'refresh the perception poses'.format(object_name, position))

    listener.waitForTransform(fork.EEF_LINK, fork.GRASP_FRAME, rospy.Time(0), rospy.Duration(5))
    translation, rotation = listener.lookupTransform(fork.EEF_LINK, fork.GRASP_FRAME, rospy.Time(0))
    tool_to_grasp = quaternion_matrix(rotation)
    tool_to_grasp[:3, 3] = translation
    scene = moveit_commander.PlanningSceneInterface(synchronous=True)
    attached = scene.get_attached_objects(list(OBJECT_IDS.values()))
    if attached and (set(attached) != {object_id} or not resume_supported):
        raise RuntimeError('A utensil is still attached in MoveIt; reconcile the held object before a new move')
    if not attached:
        fork.add_collision_objects(scene, table, initial, object_id=object_id, object_size=size)
    obstacles = add_other_obstacles(scene, read_pose, object_name)

    def verify_neighbours():
        for name, previous, _ in obstacles:
            verify_object_stayed_put(lambda: read_pose(name), previous)

    group = moveit_commander.MoveGroupCommander(fork.PLANNING_GROUP)
    robot = moveit_commander.RobotCommander()
    group.set_pose_reference_frame(fork.PLANNING_FRAME)
    group.set_planning_time(fork.PLANNING_TIME)
    group.set_num_planning_attempts(10)
    group.set_goal_position_tolerance(fork.MOVEIT_POSITION_TOLERANCE)
    group.set_goal_orientation_tolerance(fork.MOVEIT_ORIENTATION_COMPONENT_TOLERANCE)
    group.set_max_velocity_scaling_factor(fork.VELOCITY_SCALING)
    group.set_max_acceleration_scaling_factor(fork.ACCELERATION_SCALING)
    if attached:
        if not execute:
            raise RuntimeError('An attached utensil requires a monitored recovery')
        rospy.loginfo('Resuming the supported %s with measured poses', object_name)
        state = robot.get_current_state()
        current_tool = group.get_current_pose(fork.EEF_LINK).pose
        # The grip transform has changed. Select a geometrically valid target;
        # every actual recovery step is planned with the measured attachment.
        target = choose_target(initial, target, table, current_tool, obstacles, size,
                               max_target_offset, state, require_ik=False)
        gripper = rospy.Publisher('/gripper_controller/command', JointTrajectory, queue_size=1)
        release = execute_table_slide(group, robot, read_object, table, obstacles, target, size,
                                      object_id, scene, read_pose)
        finish_placement(group, scene, gripper, object_id, size, read_object, read_pose,
                         obstacles, target, release, True)
        return
    grasp_pose = initial
    grasp_offset = grasp_along
    if reverse_grasp:
        grasp_matrix = fork.pose_matrix(initial)
        grasp_matrix[:3, :2] *= -1
        grasp_pose = matrix_pose(grasp_matrix)
        # Keep the contact point in the same object coordinates.
        grasp_offset = -grasp_along
    pregrasp, _ = fork.make_pregrasp_target(
        grasp_pose, tool_to_grasp, object_size=size, grasp_offset=(0., grasp_offset, 0.))
    rospy.loginfo('%s grasp offset from centre: %.1f mm', object_name, 1000 * grasp_along)
    surface_z = table.position.z + fork.TABLE_TOP_CENTER_Z + fork.TABLE_TOP_SIZE[2] / 2
    # The depth of a foreground pixel describes a surface, not the box origin.
    # With the fork resting flat, recover its centre height from the table.
    initial.position.z = surface_z + size[2] / 2
    # Leave additional clearance for the fingers during a supported slide.
    clearance_adjustment = extra_descent - .004 if table_slide else extra_descent
    closing = closing_pose(pregrasp, tool_to_grasp, surface_z, clearance_adjustment)
    def monitor_pregrasp():
        verify_object_stayed_put(read_object, observed)
        verify_neighbours()

    gripper = None
    if execute:
        # Plan using the actual jaw configuration that will execute the
        # approach. A wide, open gripper near the plate can prevent descent.
        opening = size[0] / 2 + .010 if table_slide else fork.GRIPPER_OPEN_POSITION
        gripper = rospy.Publisher('/gripper_controller/command', JointTrajectory, queue_size=1)
        positions, _ = fork.command_gripper(gripper, opening)
        if any(abs(value - opening) > .003 for value in positions):
            raise RuntimeError('Gripper did not reach its pregrasp opening')
        monitor_pregrasp()
    slide_release_state = None
    if table_slide:
        slide_release_state = robot.get_current_state()
        joints = slide_release_state.joint_state
        positions = list(joints.position)
        for name in fork.GRIPPER_JOINTS:
            positions[joints.name.index(name)] = size[0] / 2 + .00675
        joints.position = positions
    # Endpoint IK uses the future utensil pose. Its original world collision
    # box must not block a nearby placement after a partial move. Geometry of
    # the proposed object and the other obstacles is checked by choose_target;
    # each executed motion then uses the actual attached collision geometry.
    scene.remove_world_object(object_id)
    fork.wait_for_scene_object_removed(scene, object_id)
    try:
        target = choose_target(initial, target, table, closing, obstacles, size, max_target_offset,
                               slide_release_state)
    finally:
        collision = PoseStamped()
        collision.header.frame_id = fork.PLANNING_FRAME
        collision.pose = observed
        scene.add_box(object_id, collision, size=size)
        fork.wait_for_scene_objects(scene, (object_id,))
    if fork.validate_ik(pregrasp, False) != 1 or fork.validate_ik(pregrasp, True) != 1:
        raise RuntimeError('Pregrasp is unreachable or in collision')
    group.set_pose_target(pregrasp, fork.EEF_LINK)
    planned, trajectory, _, _ = group.plan()
    group.clear_pose_targets()
    if not planned or not trajectory.joint_trajectory.points:
        raise RuntimeError('No pregrasp trajectory found')
    fork.verify_plan_endpoint(robot, trajectory, pregrasp)
    verify_object_stayed_put(read_object, observed)
    verify_neighbours()
    if not execute:
        rospy.loginfo('Input and pregrasp validated. Pass --execute to run the full sequence.')
        return

    execute_monitored_trajectory(group, trajectory, 'Pregrasp', monitor_pregrasp)
    actual = group.get_current_pose(fork.EEF_LINK).pose
    p, a = fork.pose_error(actual, pregrasp.pose)
    if p > fork.POSITION_TOLERANCE or a > fork.ORIENTATION_TOLERANCE:
        raise RuntimeError('Pregrasp endpoint outside tolerances')
    verify_object_stayed_put(read_object, observed)
    verify_neighbours()
    scene.remove_world_object(object_id)
    fork.wait_for_scene_object_removed(scene, object_id)
    rospy.loginfo('Grasp descent: %.1f mm; nominal finger clearance %.1f mm',
                  1000 * (actual.position.z - closing.position.z),
                  1000 * (FINGER_TABLE_CLEARANCE - clearance_adjustment))
    trajectory, fraction = group.compute_cartesian_path([closing], .005, 0., avoid_collisions=True)
    rospy.loginfo('Grasp descent Cartesian path fraction: %.3f', fraction)
    if fraction < .999 or not trajectory.joint_trajectory.points:
        raise RuntimeError('Grasp descent Cartesian path is incomplete ({:.1f}%)'.format(100 * fraction))
    execute_monitored_trajectory(group, trajectory, 'Grasp descent', monitor_pregrasp)
    actual_tool = fork.pose_matrix(group.get_current_pose(fork.EEF_LINK).pose)
    actual_grasp = actual_tool.dot(tool_to_grasp)
    perceived_centre = np.array([initial.position.x, initial.position.y, initial.position.z, 1.0])
    lateral_offset = inverse_matrix(actual_grasp).dot(perceived_centre)[1]
    rospy.loginfo('At closure: perceived utensil centre %.1f mm from jaw midplane; '
                  'finger-tip clearance %.1f mm from the calibrated table',
                  1000 * lateral_offset,
                  1000 * (actual_grasp[2, 3] + FINGER_TIP_REACH * actual_grasp[2, 0] - surface_z))
    before_close = read_object()
    centering_position = size[0] / 2 - 0.004
    hold_position = size[0] / 2 - finger_overtravel
    positions, _ = fork.command_gripper(gripper, max(centering_position, hold_position))
    measured_gap = sum(positions)
    if (abs(measured_gap - size[0]) > 0.005
            or abs(positions[0] - positions[1]) > 0.005):
        raise RuntimeError('Finger positions do not indicate a centred utensil grasp')
    if hold_position < centering_position:
        fork.command_gripper(gripper, hold_position)
    before = read_object()
    close_shift, close_rotation = fork.pose_error(before, before_close)
    rospy.loginfo('Observed motion during closure: utensil moved %.1f mm and %.1f deg',
                  1000 * close_shift, math.degrees(close_rotation))
    relative_before_lift = relative_object_pose(group, read_object)
    verify_neighbours()

    def monitor_grasp(reference, phase):
        verify_neighbours()
        check_grasp(reference, group, read_object, phase)

    collision = PoseStamped()
    collision.header.frame_id = fork.PLANNING_FRAME
    collision.pose = before
    scene.add_box(object_id, collision, size=size)
    fork.wait_for_scene_objects(scene, (object_id,))
    scene.attach_box(fork.EEF_LINK, object_id, touch_links=list(fork.GRIPPER_TOUCH_LINKS))
    fork.wait_for_attached_object(scene, object_id)
    if table_slide:
        release = execute_table_slide(group, robot, read_object, table, obstacles, target, size,
                                      object_id, scene, read_pose)
    else:
        try:
            lift = group.get_current_pose(fork.EEF_LINK).pose
            lift.position.z += TEST_LIFT_DISTANCE
            execute_slow_cartesian(
                group, robot, lift, 'Initial grasp lift',
                monitor_grasp=lambda: monitor_grasp(relative_before_lift, 'Lift'))
            check_grasp(relative_before_lift, group, read_object, 'After initial 15 mm lift')
            if lift_distance > TEST_LIFT_DISTANCE:
                lift.position.z += lift_distance - TEST_LIFT_DISTANCE
                execute_slow_cartesian(
                    group, robot, lift, 'Grasp lift',
                    monitor_grasp=lambda: monitor_grasp(relative_before_lift, 'Lift'))
            lifted = read_object()
            if lifted.position.z - before.position.z < lift_distance * 0.5:
                raise RuntimeError('Physical utensil lift failed')
            verify_grasp_stability(group, robot, read_object, relative_before_lift, target)
            # Use the perceived resting pose and measured tool pose at closure.
            # The stability check must pass before assuming this transform holds.
            object_to_tool = inverse_matrix(fork.pose_matrix(initial)).dot(actual_tool)
            above = fork.pose_matrix(target).copy()
            above[2, 3] += lift_distance
            tool_goal = matrix_pose(above.dot(object_to_tool))
            transfer_reference = relative_object_pose(group, read_object)
            try:
                execute_slow_cartesian(group, robot, tool_goal,
                                       'Place transfer', alternate_transfer=True,
                                       monitor_grasp=lambda: monitor_grasp(transfer_reference, 'Transfer'))
            except CartesianPathUnavailable:
                if object_name != 'knife':
                    raise
                tool_goal, above, object_to_tool = execute_level_transfer(
                    group, robot, target, read_object, transfer_reference)
            check_transfer(group, robot, read_object, tool_goal, matrix_pose(above), transfer_reference)
            release_object = fork.pose_matrix(target)
            release_object[2, 3] += fork.PLACE_RELEASE_CLEARANCE
            release = matrix_pose(release_object.dot(object_to_tool))
            execute_slow_cartesian(
                group, robot, release, 'Place descent',
                monitor_grasp=lambda: monitor_grasp(transfer_reference, 'Place descent'))
        except GraspUnstable:
            if not resume_supported:
                raise
            rospy.logwarn('The monitored grasp became unstable; checking tabletop support')
            deadline = time.monotonic() + 3.
            while True:
                resting = read_object()
                rotation = fork.pose_matrix(resting)
                bottom = resting.position.z - np.abs(rotation[2, :3]).dot(np.array(size) / 2)
                for name, previous, _ in obstacles:
                    verify_object_stayed_put(lambda: read_pose(name), previous)
                if abs(bottom - surface_z) <= .004 and rotation[2, 2] >= math.cos(math.radians(8)):
                    break
                if time.monotonic() >= deadline:
                    raise RuntimeError('The unstable utensil is not supported on the table')
                rospy.sleep(.1)
            rospy.loginfo('Utensil is supported; switching to measured tabletop slide')
            release = execute_table_slide(group, robot, read_object, table, obstacles, target, size,
                                          object_id, scene, read_pose)
            table_slide = True
    finish_placement(group, scene, gripper, object_id, size, read_object, read_pose,
                     obstacles, target, release, table_slide)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--topic', default='/perception_va50/poses_3d')
    parser.add_argument('--timeout', type=float, default=30.0)
    parser.add_argument('--max-age', type=float, default=60.0)
    parser.add_argument('--tracked-scene', action='store_true',
                        help='read calibrated table and tracked object poses from TF')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--object', choices=UTENSIL_SIZES, default='fork',
                        help='object to select from the perception move array')
    parser.add_argument('--directed-fork', action='store_true',
                        help='use poses from red-handle detection for grasp and placement')
    parser.add_argument('--extra-descent-mm', type=float, default=0.0,
                        help='lower the calibrated closing height by 0 to 2 mm in Gazebo')
    parser.add_argument('--grasp-along-mm', type=float,
                        help='grasp offset from the utensil centre along its model +Y axis')
    parser.add_argument('--reverse-grasp', action='store_true',
                        help='approach with the jaws rotated 180 degrees about the table normal')
    parser.add_argument('--finger-overtravel-mm', type=float, default=1000.0 * DEFAULT_FINGER_OVERTRAVEL,
                        help='per-finger closure past nominal contact, from 1 to 8 mm')
    parser.add_argument('--lift-mm', type=float, default=1000.0 * TEST_LIFT_DISTANCE,
                        help='height above the table during transfer')
    parser.add_argument('--max-target-offset-mm', type=float, default=30.0,
                        help='maximum XY correction to the requested place position')
    parser.add_argument('--table-slide', action='store_true',
                        help='slide the utensil while it remains supported by the table')
    parser.add_argument('--resume-supported', action='store_true',
                        help='recover a monitored grasp if the utensil rests on the table')
    parser.add_argument('--release-supported', action='store_true',
                        help='release an interrupted supported grasp and retreat')
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])
    if not 0 <= args.extra_descent_mm <= 2:
        parser.error('--extra-descent-mm must be between 0 and 2')
    if args.directed_fork and args.object != 'fork':
        parser.error('--directed-fork applies only to the fork')
    if args.grasp_along_mm is None:
        args.grasp_along_mm = 1000.0 * DEFAULT_GRASP_ALONG if args.object == 'fork' else 0.0
    max_grasp_offset = 65 if args.object == 'knife' else 35
    if abs(args.grasp_along_mm) > max_grasp_offset:
        parser.error('--grasp-along-mm must be between -{0} and {0}'.format(max_grasp_offset))
    if not 1 <= args.finger_overtravel_mm <= 8:
        parser.error('--finger-overtravel-mm must be between 1 and 8')
    if not 1000 * TEST_LIFT_DISTANCE <= args.lift_mm <= 1000 * fork.LIFT_DISTANCE:
        parser.error('--lift-mm must be between 15 and {:.0f}'.format(1000 * fork.LIFT_DISTANCE))
    if not 30 <= args.max_target_offset_mm <= 150:
        parser.error('--max-target-offset-mm must be between 30 and 150')
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node('pick_place_perception')
    try:
        run(read_move(args.topic, args.timeout, args.max_age, args.object), args.execute,
            args.directed_fork, args.extra_descent_mm / 1000.0,
            args.grasp_along_mm / 1000.0, args.finger_overtravel_mm / 1000.0,
            args.tracked_scene, args.lift_mm / 1000.0, args.reverse_grasp,
            args.max_target_offset_mm / 1000.0, args.table_slide, args.resume_supported,
            args.release_supported)
    except (Exception, rospy.ROSException) as error:
        rospy.logerr('Pick and place stopped: %s', error)
        return 1
    finally:
        moveit_commander.roscpp_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
