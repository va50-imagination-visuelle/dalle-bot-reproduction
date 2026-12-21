#!/usr/bin/env python3
"""Measure a short, controlled plate push in Gazebo."""
import argparse
import copy
import json
import math
import sys
from contextlib import contextmanager

import moveit_commander
import numpy as np
import rospkg
import rospy
import tf
from gazebo_msgs.srv import GetModelState
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import AllowedCollisionEntry, PlanningScene, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from tf.transformations import inverse_matrix, quaternion_matrix
from trajectory_msgs.msg import JointTrajectory

sys.path.insert(0, rospkg.RosPack().get_path('va50_robot_control') + '/script')
import pick_place_perception as perception
import motion_utils as tools
# Geometry shared by the plate and knife pushers (metres).
FINGER_TIP_REACH = 0.220
GRIPPER_LINK = 'gripper_link'
PLATE_ID = perception.OBJECT_IDS['plate']
PLATE_SIZE = perception.SCENE_SIZES['plate']

PUSH_DISTANCE = 0.020
GOAL_TOLERANCE = 0.010
START_GAP = 0.035
APPROACH_HEIGHT = 0.040
TIP_HEIGHT = 0.015
VERTICAL_TIP_HEIGHT = 0.010
CLOSED_FINGER_HALF_WIDTH = 0.010
OBSTACLE_PADDING = 0.008
FINGERS = ('gripper_left_finger_link', 'gripper_right_finger_link')
# Open jaw footprint at the centre of the knife. The finger collision boxes
# span 50 mm along the utensil and add 10 mm on each side of the jaw aperture.
KNIFE_GRASP_FOOTPRINT = (2 * tools.GRIPPER_OPEN_POSITION + .020, .050, .010)


def footprint_blockers(plate, plate_size, obstacles, reserve_knife_grasp, margin=.010):
    blockers = []
    for name, pose, size in obstacles:
        if perception.rectangles_overlap(plate, plate_size, pose, size, margin=margin):
            blockers.append(name)
        elif reserve_knife_grasp and name == 'knife' and perception.rectangles_overlap(
                plate, plate_size, pose, KNIFE_GRASP_FOOTPRINT, margin=margin):
            blockers.append(name + ' grasp')
    return blockers


def nearest_clear_goal(plate, requested, table, obstacles, reserve_knife_grasp=False):
    """Stop along the requested straight line before the first obstruction."""
    start = copy.deepcopy(plate)
    dx = requested.x - start.position.x
    dy = requested.y - start.position.y
    distance = math.hypot(dx, dy)

    def is_clear(fraction):
        pose = copy.deepcopy(start)
        pose.position.x += fraction * dx
        pose.position.y += fraction * dy
        try:
            perception.validate_target(start, pose, table, PLATE_SIZE)
        except RuntimeError:
            return False
        return not footprint_blockers(pose, PLATE_SIZE, obstacles, reserve_knife_grasp)


    if not is_clear(0.0):
        raise RuntimeError('Plate initial footprint is already inside an obstacle clearance')
    if distance < 1e-9:
        return copy.deepcopy(start.position)
    count = max(1, int(math.ceil(distance / 0.001)))
    last_clear = 0.0
    for step in range(1, count + 1):
        fraction = step / float(count)
        if not is_clear(fraction):
            blocked = fraction
            for _ in range(10):
                midpoint = (last_clear + blocked) / 2.0
                if is_clear(midpoint):
                    last_clear = midpoint
                else:
                    blocked = midpoint
            break
        last_clear = fraction
    goal = copy.deepcopy(start.position)
    goal.x += last_clear * dx
    goal.y += last_clear * dy
    rospy.loginfo('Plate goal along requested line: x=%.4f y=%.4f; remaining to requested %.1f mm',
                  goal.x, goal.y, 1000 * distance * (1.0 - last_clear))
    return goal


@contextmanager
def allow_finger_contact(object_id=PLATE_ID):
    rospy.wait_for_service('/get_planning_scene', timeout=5)
    rospy.wait_for_service('/apply_planning_scene', timeout=5)
    get = rospy.ServiceProxy('/get_planning_scene', GetPlanningScene)
    apply = rospy.ServiceProxy('/apply_planning_scene', ApplyPlanningScene)
    original = get(PlanningSceneComponents(
        components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)).scene.allowed_collision_matrix
    matrix = copy.deepcopy(original)
    for name in (object_id,) + FINGERS:
        if name not in matrix.entry_names:
            matrix.entry_names.append(name)
            for row in matrix.entry_values:
                row.enabled.append(False)
            matrix.entry_values.append(AllowedCollisionEntry(
                enabled=[False] * len(matrix.entry_names)))
    object_index = matrix.entry_names.index(object_id)
    for name in FINGERS:
        finger = matrix.entry_names.index(name)
        matrix.entry_values[object_index].enabled[finger] = True
        matrix.entry_values[finger].enabled[object_index] = True
    if not apply(PlanningScene(is_diff=True, allowed_collision_matrix=matrix)).success:
        raise RuntimeError('Cannot allow finger contact with the selected object')
    try:
        yield
    finally:
        if not apply(PlanningScene(is_diff=True, allowed_collision_matrix=original)).success:
            raise RuntimeError('Cannot restore the collision matrix')


def tool_pose(origin, direction, roll, gripper_to_tool):
    gripper = np.identity(4)
    if roll == 0:
        gripper[:3, 0] = (*direction, 0.)
        gripper[:3, 2] = (0., 0., 1.)
    else:
        gripper[:3, 0] = (0., 0., roll)
        gripper[:3, 2] = (-direction[0], -direction[1], 0.)
    gripper[:3, 1] = np.cross(gripper[:3, 2], gripper[:3, 0])
    gripper[:3, 3] = origin + FINGER_TIP_REACH * gripper[:3, 2]
    return PoseStamped(header=rospy.Header(frame_id=tools.PLANNING_FRAME),
                       pose=perception.matrix_pose(gripper.dot(gripper_to_tool)))


def candidates(group, plate, table, obstacles, goal, surface, gripper_to_tool, max_step,
               axis_bias, reserve_knife_grasp=False):
    rotation = tools.pose_matrix(plate)[:2, :2]
    centre = np.array([plate.position.x, plate.position.y, surface + TIP_HEIGHT])
    preferred = np.array([goal.x, goal.y]) - centre[:2]
    axes = list(enumerate(rotation.T)) + list(enumerate(-rotation.T))
    if axis_bias is not None:
        axes = [(index, axis) for index, axis in axes if index == axis_bias]
    for axis_index, axis in sorted(axes, key=lambda a: -a[1].dot(preferred)):
        direction = axis / np.linalg.norm(axis)
        distance = min(max_step, float(direction.dot(preferred)))
        if distance < 0.005:
            continue
        endpoint = copy.deepcopy(plate)
        endpoint.position.x += distance * direction[0]
        endpoint.position.y += distance * direction[1]
        try:
            perception.validate_target(plate, endpoint, table, PLATE_SIZE)
        except RuntimeError as error:
            rospy.loginfo('Push %s rejected: %s', direction, error)
            continue
        swept = copy.deepcopy(plate)
        swept.position.x += distance / 2 * direction[0]
        swept.position.y += distance / 2 * direction[1]
        swept_size = list(PLATE_SIZE)
        swept_size[axis_index] += distance
        blockers = footprint_blockers(swept, swept_size, obstacles, reserve_knife_grasp)
        if blockers:
            rospy.loginfo('Push %s rejected by footprint clearance: %s', direction, blockers)
            continue
        shift = np.array([*direction, 0.])
        rim = centre - PLATE_SIZE[0] / 2 * shift
        for roll in (0., -1., 1.):
            contact = rim.copy()
            if roll == 0:
                contact -= CLOSED_FINGER_HALF_WIDTH * shift
                contact[2] = surface + VERTICAL_TIP_HEIGHT
            start = tool_pose(contact - START_GAP * shift, direction, roll, gripper_to_tool)
            end = tool_pose(contact + distance * shift, direction, roll, gripper_to_tool)
            approach = copy.deepcopy(start)
            approach.pose.position.z += APPROACH_HEIGHT
            # After a push the tool is already raised. Prefer a short direct
            # repositioning rather than a new unconstrained joint-space path.
            trajectory, fraction = group.compute_cartesian_path(
                [approach.pose], .003, 0.0, avoid_collisions=True)
            if fraction >= .999 and trajectory.joint_trajectory.points:
                trajectory = group.retime_trajectory(group.get_current_state(), trajectory,
                                                     velocity_scaling_factor=.10,
                                                     acceleration_scaling_factor=.10)
                if trajectory.joint_trajectory.points:
                    rospy.loginfo('Pre-contact %s, roll %+.0f: complete Cartesian path',
                                  direction, roll)
                    yield axis_index, direction, distance, approach, start, end, trajectory
                    continue
            group.set_pose_target(approach, tools.EEF_LINK)
            planned, trajectory, _, code = group.plan()
            group.clear_pose_targets()
            rospy.loginfo('Pre-contact %s, roll %+.0f: MoveIt code %d', direction, roll, code.val)
            if planned and trajectory.joint_trajectory.points:
                yield axis_index, direction, distance, approach, start, end, trajectory


def run(topic, execute, max_step, axis_bias=None, reserve_knife_grasp=False):
    move = perception.read_move(topic, 15., 60., 'plate')
    rospy.wait_for_service('/gazebo/get_model_state', timeout=5)
    service = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)

    def read(name):
        return tools.get_gazebo_model(service, name)

    def read_world(name):
        response = service(name, 'world')
        if not response.success:
            raise RuntimeError(response.status_message)
        return response.pose

    def verify_base(log=True):
        position, angle = tools.pose_error(read_world('tiago'), base_start)
        if log:
            rospy.loginfo('Base drift in world: %.2f mm / %.3f deg',
                          1000 * position, math.degrees(angle))
        if position > 0.005 or angle > math.radians(0.5):
            raise RuntimeError('Mobile base moved during plate push')

    plate, table = read('plate'), read('table_dining')
    requested = move.target_pose.pose.position
    plate_world_start = read_world('plate')
    base_start = read_world('tiago')
    if tools.pose_matrix(plate)[2, 2] < 0.999:
        raise RuntimeError('Plate must be lying flat and upright')
    surface = table.position.z + tools.TABLE_TOP_CENTER_Z + tools.TABLE_TOP_SIZE[2] / 2
    if abs(plate.position.z - surface - PLATE_SIZE[2] / 2) > 0.003:
        raise RuntimeError('Plate is not resting on the calibrated tabletop')
    rospy.loginfo('Using live Gazebo plate position and the recorded perception destination')
    scene = moveit_commander.PlanningSceneInterface(synchronous=True)
    if scene.get_attached_objects(list(perception.OBJECT_IDS.values())):
        raise RuntimeError('A utensil remains attached to the tool')
    tools.add_collision_objects(scene, table, plate, PLATE_ID, PLATE_SIZE)
    obstacles = perception.add_other_obstacles(scene, read, 'plate', padding=OBSTACLE_PADDING)
    for name, pose, size in obstacles:
        perception.validate_target(pose, pose, table, size, edge_margin=0.)
        if abs(pose.position.z - surface - size[2] / 2) > .003:
            raise RuntimeError('{} is not resting on the tabletop'.format(name))
    goal = nearest_clear_goal(plate, requested, table, obstacles, reserve_knife_grasp)
    def report_target(error):
        rospy.loginfo('Plate target reached: XY error %.1f mm', error * 1000)
        if execute:
            print('VA50_TARGET ' + json.dumps({
                'object': 'plate', 'position': [goal.x, goal.y],
                'position_tolerance': GOAL_TOLERANCE,
            }), flush=True)

    initial_error = math.hypot(goal.x - plate.position.x, goal.y - plate.position.y)
    if initial_error <= GOAL_TOLERANCE and not execute:
        report_target(initial_error)
        return
    group = moveit_commander.MoveGroupCommander(tools.PLANNING_GROUP)
    group.set_pose_reference_frame(tools.PLANNING_FRAME)
    group.set_planning_time(3.)
    group.set_max_velocity_scaling_factor(0.10)
    group.set_max_acceleration_scaling_factor(0.10)
    robot = moveit_commander.RobotCommander()
    listener = tf.TransformListener()
    listener.waitForTransform(tools.EEF_LINK, GRIPPER_LINK, rospy.Time(0), rospy.Duration(5))
    p, q = listener.lookupTransform(tools.EEF_LINK, GRIPPER_LINK, rospy.Time(0))
    transform = quaternion_matrix(q)
    transform[:3, 3] = p

    def monitor_approach():
        verify_base(log=False)
        perception.verify_object_stayed_put(lambda: read('plate'), plate)
        for name, original, _ in obstacles:
            perception.verify_object_stayed_put(lambda: read(name), original)

    if execute:
        # A previous interrupted push can leave the fingers at the rim.
        # Raise vertically while monitoring the refreshed scene before replanning.
        gripper_pose = tools.pose_matrix(group.get_current_pose(GRIPPER_LINK).pose)
        height = gripper_pose[2, 3] - FINGER_TIP_REACH * gripper_pose[2, 2] - surface
        if height < .045:
            raised = group.get_current_pose(tools.EEF_LINK).pose
            raised.position.z += .060 - height
            with allow_finger_contact():
                trajectory, fraction = group.compute_cartesian_path(
                    [raised], .006, 0., avoid_collisions=True)
                if fraction < .999 or not trajectory.joint_trajectory.points:
                    trajectory, fraction = group.compute_cartesian_path(
                        [raised], .012, 0., avoid_collisions=True)
                if fraction < .999 or not trajectory.joint_trajectory.points:
                    raise RuntimeError('Cannot safely raise the interrupted plate pusher')
                timed = group.retime_trajectory(robot.get_current_state(), trajectory,
                                                velocity_scaling_factor=.05,
                                                acceleration_scaling_factor=.05)
                rospy.loginfo('Raising the interrupted plate pusher before replanning')
                perception.execute_monitored_trajectory(group, timed, 'Recover plate pusher',
                                                         monitor_approach)

    if initial_error <= GOAL_TOLERANCE:
        report_target(initial_error)
        return

    if execute:
        gripper = rospy.Publisher('/gripper_controller/command', JointTrajectory, queue_size=1)
        positions, _ = tools.command_gripper(gripper, tools.GRIPPER_CLOSED_POSITION)
        if any(abs(position) > 0.003 for position in positions):
            raise RuntimeError('Close the gripper before pushing')
        monitor_approach()
    options = candidates(group, plate, table, obstacles, goal,
                         surface, inverse_matrix(transform), max_step, axis_bias,
                         reserve_knife_grasp)
    option = next(options, None)
    if option is None:
        raise RuntimeError('No collision-free pre-contact pose toward the target')
    axis_index, direction, distance, approach, start, end, trajectory = option
    rospy.loginfo('Plate push axis: %s', 'xy'[axis_index])
    rospy.loginfo('Planned advance %.1f mm; current XY goal error %.1f mm',
                  distance * 1000, initial_error * 1000)
    tools.verify_plan_endpoint(robot, trajectory, approach)
    if not execute:
        rospy.loginfo('Pre-contact plan found; use --execute for the Gazebo push')
        return
    perception.execute_monitored_trajectory(group, trajectory, 'Pre-contact', monitor_approach)
    try:
        verify_base()
        perception.verify_object_stayed_put(lambda: read('plate'), plate)
        perception.execute_slow_cartesian(group, robot, start.pose, 'Lower to push height',
                                          monitor_grasp=monitor_approach)
        verify_base()
        perception.verify_object_stayed_put(lambda: read('plate'), plate)
        def monitor_push():
            verify_base(log=False)
            observed = read('plate')
            perception.validate_target(plate, observed, table, PLATE_SIZE)
            if footprint_blockers(observed, PLATE_SIZE, obstacles, False, margin=.003):
                raise RuntimeError('Plate has approached an obstacle during the push')
            for name, original, _ in obstacles:
                perception.verify_object_stayed_put(lambda: read(name), original)

        with allow_finger_contact():
            perception.execute_slow_cartesian(group, robot, end.pose, 'Plate push',
                                              monitor_grasp=monitor_push)
            perception.execute_slow_cartesian(group, robot, start.pose, 'Plate retreat',
                                              monitor_grasp=monitor_push)
        perception.execute_slow_cartesian(group, robot, approach.pose, 'Raise after push',
                                          monitor_grasp=monitor_push)
    finally:
        rospy.sleep(0.5)
        after = read('plate')
        plate_box = PoseStamped()
        plate_box.header.frame_id = tools.PLANNING_FRAME
        plate_box.pose = after
        scene.add_box(PLATE_ID, plate_box, size=PLATE_SIZE)
        movement = report_displacement(plate_world_start, read_world('plate'))
    verify_base()
    for name, original, _ in obstacles:
        perception.verify_object_stayed_put(lambda: read(name), original)
    world_direction = tools.pose_matrix(base_start)[:2, :2].dot(direction)
    remaining = math.hypot(goal.x - after.position.x, goal.y - after.position.y)
    if remaining <= GOAL_TOLERANCE:
        report_target(remaining)
        return
    rospy.loginfo('Remaining XY goal error %.1f mm', remaining * 1000)
    if world_direction.dot(movement) < min(0.005, distance / 3):
        raise RuntimeError('Plate did not advance enough along the push direction')


def report_displacement(before, after):
    dx = after.position.x - before.position.x
    dy = after.position.y - before.position.y
    rospy.loginfo('Plate displacement in world: dx=%+.1f mm, dy=%+.1f mm, total=%.1f mm',
                  1000 * dx, 1000 * dy, 1000 * math.hypot(dx, dy))
    return dx, dy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', default='/perception_va50/poses_3d')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--step-mm', type=float, default=PUSH_DISTANCE * 1000)
    parser.add_argument('--plate-axis', choices=('x', 'y'),
                        help='limit this push to one axis of the plate collision box')
    parser.add_argument('--reserve-knife-grasp', action='store_true',
                        help='reserve space for the open gripper near the knife')
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])
    if not 5 <= args.step_mm <= 40:
        parser.error('--step-mm must be between 5 and 40')
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node('push_plate_gazebo')
    try:
        axis_bias = 'xy'.index(args.plate_axis) if args.plate_axis is not None else None
        run(args.topic, args.execute, args.step_mm / 1000, axis_bias,
            args.reserve_knife_grasp)
    except (RuntimeError, rospy.ROSException, tf.Exception) as error:
        rospy.logerr('Plate push stopped: %s', error)
        return 1
    finally:
        moveit_commander.roscpp_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
