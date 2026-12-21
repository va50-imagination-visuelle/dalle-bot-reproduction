#!/usr/bin/env python3
"""Perform one monitored, planar knife push with the closed gripper."""
import argparse
import copy
import math
import sys
import time

import moveit_commander
import numpy as np
import rospkg
import rospy
import tf
from gazebo_msgs.srv import GetModelState
from geometry_msgs.msg import PoseStamped
from trajectory_msgs.msg import JointTrajectory

sys.path.insert(0, rospkg.RosPack().get_path('va50_robot_control') + '/script')
import pick_place_perception as perception
import push_plate_gazebo as pusher


class RetryablePush(RuntimeError):
    """The object remains safely supported and the pusher is clear."""


def run(direction, distance, gap, offset, tip_clearance, execute, reverse_tool=False,
        tilt_deg=0.):
    tools = perception.fork
    service = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)

    def read(name):
        return tools.get_gazebo_model(service, name)

    knife, table = read('knife'), read('table_dining')
    base_start = service('tiago', 'world').pose
    size = perception.UTENSIL_SIZES['knife']
    object_id = perception.OBJECT_IDS['knife']
    surface = table.position.z + tools.TABLE_TOP_CENTER_Z + tools.TABLE_TOP_SIZE[2] / 2
    scene = moveit_commander.PlanningSceneInterface(synchronous=True)
    if scene.get_attached_objects(list(perception.OBJECT_IDS.values())):
        raise RuntimeError('A held utensil must be released before pushing')
    tools.add_collision_objects(scene, table, knife, object_id, size)
    obstacles = perception.add_other_obstacles(scene, read, 'knife')
    group = moveit_commander.MoveGroupCommander(tools.PLANNING_GROUP)
    group.set_pose_reference_frame(tools.PLANNING_FRAME)
    group.set_planning_time(3.)
    group.set_max_velocity_scaling_factor(.10)
    group.set_max_acceleration_scaling_factor(.10)
    robot = moveit_commander.RobotCommander()
    rotation = tools.pose_matrix(knife)[:2, :2]
    local_direction = rotation.T.dot(direction)
    # Ray from the chosen contact line to the boundary of the knife box.
    centre_offset = np.array([0., offset])
    distances = [(size[i] / 2 + np.sign(local_direction[i]) * centre_offset[i])
                 / abs(local_direction[i]) for i in range(2)
                 if abs(local_direction[i]) > 1e-8]
    radius = min(distances)
    centre = np.array([knife.position.x, knife.position.y, surface + tip_clearance])
    centre[:2] += offset * rotation[:, 1]
    shift = np.array([*direction, 0.])
    contact = centre - (radius + pusher.CLOSED_FINGER_HALF_WIDTH) * shift
    # A previous off-centre push can leave a utensil slightly inside the
    # nominal 10 mm clearance. Permit a recovery only from a physically
    # separated, supported pose and only if the projected translation does
    # not reduce that measured clearance.
    margins = {}
    for name, pose, box in obstacles:
        separation = perception.rectangle_clearance(knife, size, pose, box)
        if separation < .003:
            raise RuntimeError('Knife is too close to {} for a safe push'.format(name))
        margins[name] = min(.010, separation)
    for fraction in np.linspace(0, 1, max(2, int(np.ceil(distance / .003)))):
        projected = copy.deepcopy(knife)
        projected.position.x += fraction * distance * direction[0]
        projected.position.y += fraction * distance * direction[1]
        perception.validate_target(knife, projected, table, size)
        for name, pose, box in obstacles:
            separation = perception.rectangle_clearance(projected, size, pose, box)
            if separation < margins[name] - 1e-6:
                raise RetryablePush('Requested knife push crosses {} clearance'.format(name))

    listener = tf.TransformListener()
    listener.waitForTransform(tools.EEF_LINK, pusher.GRIPPER_LINK, rospy.Time(0), rospy.Duration(5))
    translation, quaternion = listener.lookupTransform(tools.EEF_LINK, pusher.GRIPPER_LINK, rospy.Time(0))
    transform = tf.transformations.quaternion_matrix(quaternion)
    transform[:3, 3] = translation
    gripper_to_tool = np.linalg.inv(transform)
    tool_direction = -direction if reverse_tool else direction

    def contact_pose(origin):
        if not tilt_deg:
            return pusher.tool_pose(origin, tool_direction, 0., gripper_to_tool)
        tilt = math.radians(tilt_deg)
        up = np.array([direction[0] * math.sin(tilt), direction[1] * math.sin(tilt),
                       math.cos(tilt)])
        across = np.array([*tool_direction, 0.])
        across -= across.dot(up) * up
        across /= np.linalg.norm(across)
        gripper = np.eye(4)
        gripper[:3, 0] = across
        gripper[:3, 1] = np.cross(up, across)
        gripper[:3, 2] = up
        gripper[:3, 3] = origin + pusher.FINGER_TIP_REACH * up
        pose = PoseStamped()
        pose.header.frame_id = tools.PLANNING_FRAME
        pose.pose = perception.matrix_pose(gripper.dot(gripper_to_tool))
        return pose

    start = contact_pose(contact - gap * shift)
    end = contact_pose(contact + distance * shift)
    approach = copy.deepcopy(start)
    approach.pose.position.z += .050
    rospy.loginfo('Knife push %.1f mm along %s, contact offset %.1f mm',
                  1000 * distance, direction, 1000 * offset)

    def verify_neighbours():
        position, angle = tools.pose_error(service('tiago', 'world').pose, base_start)
        if position > .005 or angle > math.radians(.5):
            raise RuntimeError('Mobile base moved during knife push')
        for name, pose, _ in obstacles:
            perception.verify_object_stayed_put(lambda: read(name), pose)

    def before_contact():
        verify_neighbours()
        perception.verify_object_stayed_put(lambda: read('knife'), knife)

    def during_contact():
        verify_neighbours()
        actual = read('knife')
        matrix = tools.pose_matrix(actual)
        bottom = actual.position.z - np.abs(matrix[2, :3]).dot(np.array(size) / 2)
        if abs(bottom - surface) > .006 or matrix[2, 2] < .99:
            raise RuntimeError('Knife is no longer flat and supported on the table')
        perception.validate_target(knife, actual, table, size)
        if pusher.footprint_blockers(actual, size, obstacles, False, margin=.003):
            raise RuntimeError('Knife approached a neighbouring object')

    def refresh_knife():
        measured = read('knife')
        collision = PoseStamped()
        collision.header.frame_id = tools.PLANNING_FRAME
        collision.pose = measured
        scene.add_box(object_id, collision, size=size)
        tools.wait_for_scene_objects(scene, (object_id,))
        return measured

    def tip_height():
        gripper_pose = tools.pose_matrix(group.get_current_pose(pusher.GRIPPER_LINK).pose)
        return gripper_pose[2, 3] - pusher.FINGER_TIP_REACH * gripper_pose[2, 2] - surface

    def clearance_retreat():
        # A stopped contact can briefly tip a light utensil. Wait for it to
        # settle while verifying that the neighbouring objects have stayed put.
        deadline = time.monotonic() + 3.
        while True:
            verify_neighbours()
            try:
                during_contact()
                break
            except RuntimeError:
                if time.monotonic() >= deadline:
                    raise
                rospy.sleep(.10)
        measured = refresh_knife()
        height = tip_height()
        if height >= .040:
            return
        raised = group.get_current_pose(tools.EEF_LINK).pose
        raised.position.z += .050 - height

        def monitor_retreat():
            verify_neighbours()
            perception.verify_object_stayed_put(lambda: read('knife'), measured)

        with pusher.allow_finger_contact(object_id):
            perception.execute_slow_cartesian(group, robot, raised, 'Recover knife pusher',
                                               monitor_grasp=monitor_retreat)

    def monitor_push():
        during_contact()
        if not tilt_deg and tip_height() < .0008:
            raise RuntimeError('Pusher fingertip clearance is too small')

    if not execute:
        rospy.loginfo('Swept footprint validated. Pass --execute for the physical push.')
        return
    if tip_height() < .035:
        clearance_retreat()
        before_contact()
    gripper = rospy.Publisher('/gripper_controller/command', JointTrajectory, queue_size=1)
    positions, _ = tools.command_gripper(gripper, tools.GRIPPER_CLOSED_POSITION)
    if any(abs(position) > .003 for position in positions):
        raise RuntimeError('The gripper did not close')
    trajectory, fraction = group.compute_cartesian_path([approach.pose], .003, 0., avoid_collisions=True)
    if fraction >= .999 and trajectory.joint_trajectory.points:
        trajectory = group.retime_trajectory(robot.get_current_state(), trajectory,
                                            velocity_scaling_factor=.10, acceleration_scaling_factor=.10)
    else:
        group.set_pose_target(approach, tools.EEF_LINK)
        planned, trajectory, _, _ = group.plan()
        group.clear_pose_targets()
        if not planned or not trajectory.joint_trajectory.points:
            raise RetryablePush('No collision-free knife approach')
    try:
        perception.execute_monitored_trajectory(group, trajectory, 'Knife push approach', before_contact)
        perception.execute_slow_cartesian(group, robot, start.pose, 'Lower knife pusher',
                                           monitor_grasp=before_contact)
        if not tilt_deg:
            measured_clearance = tip_height()
            rospy.loginfo('Measured pusher clearance %.1f mm', 1000 * measured_clearance)
            if not .0015 <= measured_clearance <= size[2] - .0005:
                raise RuntimeError('Pusher clearance outside the contact range')
        with pusher.allow_finger_contact(object_id):
            perception.execute_slow_cartesian(group, robot, end.pose, 'Knife push',
                                               monitor_grasp=monitor_push)
            # Release the contact with a short backoff, then lift. Avoid
            # traversing the entire push path again close to the tabletop.
            retreat = copy.deepcopy(end.pose)
            retreat.position.x -= .020 * direction[0]
            retreat.position.y -= .020 * direction[1]
            perception.execute_slow_cartesian(group, robot, retreat, 'Knife push retreat',
                                               monitor_grasp=during_contact)
        refresh_knife()
        raised = group.get_current_pose(tools.EEF_LINK).pose
        raised.position.z += .050
        perception.execute_slow_cartesian(group, robot, raised, 'Raise knife pusher',
                                           monitor_grasp=during_contact)
    except RuntimeError as error:
        clearance_retreat()
        raise RetryablePush(str(error)) from error
    finally:
        after = refresh_knife()
        displacement, rotation_error = tools.pose_error(knife, after)
        rospy.loginfo('Measured knife displacement %.1f mm, rotation %.3f rad',
                      1000 * displacement, rotation_error)

    verify_neighbours()
    return after


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--direction', type=float, nargs=2, required=True, metavar=('DX', 'DY'))
    parser.add_argument('--distance-mm', type=float, required=True)
    parser.add_argument('--gap-mm', type=float, default=12.)
    parser.add_argument('--offset-along-mm', type=float, default=0.)
    parser.add_argument('--tip-clearance-mm', type=float, default=7.)
    parser.add_argument('--tilt-deg', type=float, default=0.,
                        help='tilt the wrist towards the push direction to extend reach')
    parser.add_argument('--reverse-tool', action='store_true',
                        help='rotate the closed pusher by 180 degrees about the table normal')
    parser.add_argument('--execute', action='store_true')
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])
    direction = np.asarray(args.direction)
    if np.linalg.norm(direction) < 1e-6:
        parser.error('Direction must be nonzero')
    if not 5 <= args.distance_mm <= 120 or not 5 <= args.gap_mm <= 50:
        parser.error('Distance must be 5–120 mm and gap 5–50 mm')
    if not 0 <= args.tilt_deg <= 35:
        parser.error('Tilt must be between 0 and 35 degrees')
    if not -85 <= args.offset_along_mm <= 85 or not 6 <= args.tip_clearance_mm <= (15 if args.tilt_deg else 9):
        parser.error('Offset or tip clearance outside its supported range')
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node('push_knife_gazebo')
    try:
        run(direction / np.linalg.norm(direction), args.distance_mm / 1000, args.gap_mm / 1000,
            args.offset_along_mm / 1000, args.tip_clearance_mm / 1000, args.execute,
            args.reverse_tool, args.tilt_deg)
    except (RuntimeError, rospy.ROSException, tf.Exception) as error:
        rospy.logerr('Knife push stopped: %s', error)
        return 1
    finally:
        moveit_commander.roscpp_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
