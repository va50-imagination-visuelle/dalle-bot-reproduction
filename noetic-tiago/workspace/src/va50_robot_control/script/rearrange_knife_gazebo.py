#!/usr/bin/env python3
"""Rearrange a knife around a blocking plate using measured tabletop pushes."""
import argparse
import math
import sys

import moveit_commander
import numpy as np
import rospkg
import rospy
from gazebo_msgs.srv import GetModelState

sys.path.insert(0, rospkg.RosPack().get_path('va50_robot_control') + '/script')
import pick_place_perception as perception
import push_knife_gazebo as pusher


def footprint_bounds(pose, size):
    matrix = perception.fork.pose_matrix(pose)
    corners = [matrix.dot((x, y, 0, 1))[:2]
               for x in (-size[0] / 2, size[0] / 2)
               for y in (-size[1] / 2, size[1] / 2)]
    return np.min(corners, axis=0), np.max(corners, axis=0)


def upper_axis(pose):
    """Return the longitudinal direction pointing towards positive base Y."""
    axis = perception.fork.pose_matrix(pose)[:2, 1].copy()
    axis /= np.linalg.norm(axis)
    return axis if axis[1] >= 0 else -axis



def run(topic, execute, max_target_offset, finger_overtravel):
    tools = perception.fork
    size = perception.UTENSIL_SIZES['knife']
    rospy.wait_for_service('/gazebo/get_model_state', timeout=10)
    service = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)

    def read(name):
        return tools.get_gazebo_model(service, name)

    def measured_move():
        move = perception.read_move(topic, 15., 60., 'knife')
        measured = read('knife')
        initial, target = perception.model_poses(move.initial_pose.pose, move.target_pose.pose, measured)
        if tools.pose_error(initial, measured)[0] > .015:
            raise RuntimeError('Refresh the knife perception pose before continuing')
        return move, measured, target

    scene = moveit_commander.PlanningSceneInterface(synchronous=True)
    attached = scene.get_attached_objects(list(perception.OBJECT_IDS.values()))
    neighbours = {name: read(name) for name in ('fork', 'plate')}

    def verify_neighbours():
        for name, pose in neighbours.items():
            perception.verify_object_stayed_put(lambda: read(name), pose)

    if attached:
        if not execute:
            raise RuntimeError('Release the interrupted grasp before planning a new detour')
        perception.recover_supported_grip(read, verify_neighbours, 'knife')
    _, initial, target = measured_move()
    table = read('table_dining')
    table_min, table_max = footprint_bounds(table, tools.TABLE_TOP_SIZE)
    plate_min, plate_max = footprint_bounds(neighbours['plate'], perception.SCENE_SIZES['plate'])
    _, fork_max = footprint_bounds(neighbours['fork'], perception.SCENE_SIZES['fork'])
    # The right-hand lane leaves space for the knife and its closed pusher.
    lane = max(table_max[0] - .085, plate_max[0] + .070, fork_max[0] + .035)
    if lane > table_max[0] - .055:
        raise RuntimeError('No sufficient right-hand passage around the plate')
    # Leave room to translate and rotate the entire knife beyond the plate.
    detour_y = min(target.position.y - .060, plate_min[1] - size[1] / 2 - .020)
    if detour_y - size[1] / 2 < table_min[1] + .020:
        raise RuntimeError('No room to rotate the knife beyond the plate')
    # Keep the final grasp close to the requested centre so that the wrist
    # can rotate the knife without reaching the outer limit of the arm.
    grasp_x = min(lane - .035, table_max[0] - size[1] / 2 - .025,
                  target.position.x + .030)
    rospy.loginfo('Knife passage x=%.3f, turn y=%.3f, grasp area x=%.3f', lane, detour_y, grasp_x)
    if not execute:
        return

    preferred_direction = None
    preferred_reverse = False
    preferred_height = None

    def push(direction, distance, offset=0., tilt=0., gap=.012):
        """Try the intended contact, with bounded recoveries of safe failures."""
        nonlocal preferred_direction, preferred_reverse, preferred_height
        direction = np.asarray(direction, dtype=float)
        direction /= np.linalg.norm(direction)
        _, start, _ = measured_move()
        verify_neighbours()
        same_direction = preferred_direction is not None and direction.dot(preferred_direction) > .9
        tip = .009 if abs(direction[1]) > .94 and abs(offset) < .001 else .007
        if same_direction and preferred_height is not None:
            tip = max(tip, preferred_height)
        reverse_first = preferred_reverse if same_direction else False
        attempts = [(distance, gap, tilt, reverse_first, tip),
                    (distance, gap, tilt, reverse_first, min(.010, tip + .0015)),
                    (distance, gap + .008, tilt, not reverse_first, min(.010, tip + .001)),
                    (max(.006, distance * .6), gap, tilt or (20. if abs(direction[1]) > .94 else 15.),
                     reverse_first, tip)]
        last_error = None
        for length, separation, inclination, reverse, height in attempts:
            interrupted = None
            try:
                pusher.run(direction, length, separation, offset,
                           height if not inclination else .007 + .004 * inclination / 30,
                           True, reverse_tool=reverse, tilt_deg=inclination)
            except pusher.RetryablePush as error:
                interrupted = error
                last_error = error
                rospy.logwarn('Safe knife push retry: %s', error)
            verify_neighbours()
            _, after, _ = measured_move()
            translation, rotation = tools.pose_error(start, after)
            if translation >= .003 or rotation >= math.radians(2):
                preferred_direction = direction.copy()
                preferred_reverse = reverse
                preferred_height = height
                if interrupted is not None and 'clearance is too small' in str(interrupted):
                    preferred_height = min(.010, height + .0015)
                return after
        raise RuntimeError('Knife push made no measured progress: {}'.format(last_error or 'no contact'))

    current = initial
    _, knife_max = footprint_bounds(current, size)
    if current.position.y > detour_y + .015 and knife_max[1] > plate_min[1] - .005:
        # Align the long axis with the passage. Off-centre pushes supply a
        # turning moment while moving the knife towards the clear lane.
        for _ in range(12):
            axis = upper_axis(current)
            alignment = math.atan2(-axis[0], axis[1])
            if abs(alignment) <= math.radians(5) and current.position.x >= lane - .012:
                break
            local_axis = tools.pose_matrix(current)[:2, 1]
            upper_sign = 1 if local_axis[1] >= 0 else -1
            if abs(alignment) > math.radians(5):
                sign = 1 if alignment > 0 else -1
                direction = 1 if current.position.x < lane + .005 else -1
                offset = .075 * sign * upper_sign * direction
                distance = min(.035, max(.012, abs(alignment) * .10))
                current = push((direction, 0.), distance, offset,
                               tilt=30. if direction < 0 else 0.)
            else:
                current = push((1., 0.), min(.035, max(.008, lane - current.position.x)))
        else:
            raise RuntimeError('Knife could not be aligned in the right-hand passage')

        # Push from the end of the blade rather than dragging it along the
        # table in the jaws. Recompute the axis and distance after every push.
        for _ in range(8):
            remaining = current.position.y - detour_y
            if remaining <= .006:
                break
            direction = -upper_axis(current)
            if direction[1] >= -.94:
                raise RuntimeError('Knife lost its longitudinal alignment in the passage')
            distance = min(.120, remaining / -direction[1])
            if direction[0] > 0:
                _, right = footprint_bounds(current, size)
                distance = min(distance, (table_max[0] - .020 - right[0]) / direction[0])
            if distance < .006:
                raise RuntimeError('Knife has reached the edge before clearing the plate')
            current = push(direction, distance)
        else:
            raise RuntimeError('Knife did not clear the plate')

    # Bring the knife close to the target's X coordinate before attempting
    # the final grasp. This also makes recovery possible after a sliding grip.
    def bring_into_reach(current):
        for _ in range(6):
            if current.position.x <= grasp_x + .015:
                return current
            distance = min(.080, max(.010, current.position.x - grasp_x + .005))
            local_axis = tools.pose_matrix(current)[:2, 1]
            offset = .060 if local_axis[1] >= 0 else -.060
            current = push((-1., 0.), distance, offset, tilt=30., gap=.005)
        raise RuntimeError('Knife is still beyond the reachable grasp area')

    current = bring_into_reach(current)

    verify_neighbours()
    rospy.loginfo('Knife has cleared the plate; starting final measured slide')
    attempts = ((.025, True), (0., True), (.045, True), (.025, False),
                (0., False), (-.025, True))
    for index, (offset, reverse) in enumerate(attempts):
        move, current, _ = measured_move()
        upper_sign = 1 if tools.pose_matrix(current)[1, 1] >= 0 else -1
        try:
            perception.run(move, True, grasp_along=offset * upper_sign,
                           finger_overtravel=finger_overtravel, reverse_grasp=reverse,
                           max_target_offset=max_target_offset, table_slide=True)
        except RuntimeError as error:
            if index == len(attempts) - 1:
                raise
            rospy.logwarn('Final knife placement interrupted: %s', error)
            perception.recover_supported_grip(read, verify_neighbours, 'knife')
            _, recovered, _ = measured_move()
            bring_into_reach(recovered)
            continue
        verify_neighbours()
        rospy.loginfo('Knife detour and placement succeeded')
        return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', default='/perception_va50/poses_3d')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--max-target-offset-mm', type=float, default=150.)
    parser.add_argument('--finger-overtravel-mm', type=float, default=4.)
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])
    if not 30 <= args.max_target_offset_mm <= 150 or not 1 <= args.finger_overtravel_mm <= 8:
        parser.error('Invalid target correction or gripper overtravel')
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node('rearrange_knife_gazebo')
    try:
        run(args.topic, args.execute, args.max_target_offset_mm / 1000,
            args.finger_overtravel_mm / 1000)
    except (RuntimeError, rospy.ROSException) as error:
        rospy.logerr('Knife detour stopped: %s', error)
        return 1
    finally:
        moveit_commander.roscpp_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
