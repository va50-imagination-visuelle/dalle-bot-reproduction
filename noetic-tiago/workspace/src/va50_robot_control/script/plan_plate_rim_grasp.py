#!/usr/bin/env python3
"""Check a side-entry pinch on the plate in the Gazebo scene."""
import argparse
import copy
import math
import sys

import moveit_commander
import numpy as np
import rospkg
import rospy
import tf
from gazebo_msgs.srv import GetModelState
from geometry_msgs.msg import PoseStamped
from tf.transformations import inverse_matrix, quaternion_matrix

sys.path.insert(0, rospkg.RosPack().get_path('va50_robot_control') + '/script')
import pick_place_perception as perception
import plan_fork_pregrasp as scene_tools

PLATE_SIZE = perception.SCENE_SIZES['plate']
PLATE_ID = perception.OBJECT_IDS['plate']
GRIPPER_LINK = 'gripper_link'
# The finger collision boxes in gripper.urdf.xacro extend 10 mm out
# from each inner face and reach 220 mm along local -Z.
FINGER_THICKNESS = 0.010
FINGER_TIP_REACH = 0.220
ENTRY_MARGIN = 0.002
RIM_BITE = 0.006
PREGRASP_STANDOFF = 0.050


def check_deposit(requested, initial, table, obstacles):
    target = copy.deepcopy(initial)
    target.position.x = requested.position.x
    target.position.y = requested.position.y
    for radius in (0.0, 0.01, 0.02, 0.03):
        angles = (0,) if radius == 0 else range(0, 360, 45)
        for angle in angles:
            dx = radius * math.cos(math.radians(angle))
            dy = radius * math.sin(math.radians(angle))
            target.position.x = requested.position.x + dx
            target.position.y = requested.position.y + dy
            try:
                perception.validate_target(initial, target, table, PLATE_SIZE)
            except RuntimeError:
                if radius == 0:
                    rospy.logwarn('Requested deposit footprint is too close to the table edge')
                continue
            blockers = [name for name, pose, size in obstacles
                        if perception.rectangles_overlap(target, PLATE_SIZE, pose, size)]
            if not blockers:
                rospy.loginfo('Deposit footprint clear at dx=%+.0f mm, dy=%+.0f mm',
                              1000 * dx, 1000 * dy)
                return True
            if radius == 0:
                rospy.logwarn('Requested deposit footprint overlaps the clearance of: %s',
                              ', '.join(blockers))
    rospy.logwarn('No clear deposit footprint within 30 mm of the target')
    return False


def rim_tool_pose(plate, angle, standoff, gripper_to_tool):
    # Sample the exposed faces of the current Gazebo collision box. Local
    # gripper X is vertical, and -Z points inwards towards the plate centre.
    plate_transform = scene_tools.pose_matrix(plate)
    outward = plate_transform[:3, :3].dot((math.cos(angle), math.sin(angle), 0.))
    up = np.array([0., 0., 1.])
    gripper = np.identity(4)
    gripper[:3, 0] = up
    gripper[:3, 1] = np.cross(outward, up)
    gripper[:3, 2] = outward
    gripper[:3, 3] = plate_transform[:3, 3] + outward * (
        PLATE_SIZE[0] / 2 + FINGER_TIP_REACH - RIM_BITE + standoff)
    target = PoseStamped()
    target.header.frame_id = scene_tools.PLANNING_FRAME
    target.pose = perception.matrix_pose(gripper.dot(gripper_to_tool))
    return target


def check_rim(plan_scene, initial, table_surface):
    bottom_gap = initial.position.z - PLATE_SIZE[2] / 2 - table_surface
    needed_gap = FINGER_THICKNESS + ENTRY_MARGIN
    rospy.loginfo('Clearance under the collision rim: %.1f mm; lower finger requires %.1f mm',
                  1000 * bottom_gap, 1000 * needed_gap)
    if bottom_gap < needed_gap:
        rospy.logwarn('Side-entry pinch blocked by the tabletop at all four rim faces')
        return False

    listener = tf.TransformListener()
    listener.waitForTransform(scene_tools.EEF_LINK, GRIPPER_LINK, rospy.Time(0),
                              rospy.Duration(5))
    translation, rotation = listener.lookupTransform(scene_tools.EEF_LINK, GRIPPER_LINK,
                                                      rospy.Time(0))
    tool_to_gripper = quaternion_matrix(rotation)
    tool_to_gripper[:3, 3] = translation
    gripper_to_tool = inverse_matrix(tool_to_gripper)
    scene_tools.wait_for_scene_objects(plan_scene, (PLATE_ID, scene_tools.TABLE_OBJECT_ID))
    for angle in (0, 90, 180, 270):
        pregrasp = rim_tool_pose(initial, math.radians(angle), PREGRASP_STANDOFF, gripper_to_tool)
        contact = rim_tool_pose(initial, math.radians(angle), 0., gripper_to_tool)
        pregrasp_code = scene_tools.validate_ik(pregrasp, True)
        contact_code = scene_tools.validate_ik(contact, True)
        rospy.loginfo('Rim face %d deg: pregrasp IK=%d, insertion IK=%d',
                      angle, pregrasp_code, contact_code)
        if pregrasp_code == contact_code == 1:
            return True
    return False


def run(topic):
    move = perception.read_move(topic, 15., 60., 'plate')
    rospy.wait_for_service('/gazebo/get_model_state', timeout=10)
    service = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)

    def read_model(name):
        return scene_tools.get_gazebo_model(service, name)

    table = read_model('table_dining')
    observed = read_model('plate')
    observed_transform = scene_tools.pose_matrix(observed)
    if observed_transform[2, 2] < 0.99:
        raise RuntimeError('The Gazebo plate is tilted or upside down')
    perceived = move.initial_pose.pose.position
    xy_error = math.hypot(observed.position.x - perceived.x, observed.position.y - perceived.y)
    rospy.loginfo('Perceived plate centre versus Gazebo (XY): %.1f mm', 1000 * xy_error)
    if xy_error > 0.015:
        raise RuntimeError('Initial plate centre differs from Gazebo by more than 15 mm')

    table_surface = (table.position.z + scene_tools.TABLE_TOP_CENTER_Z
                     + scene_tools.TABLE_TOP_SIZE[2] / 2)
    rospy.loginfo('Table surface Z=%.4f m, observed plate centre Z=%.4f m',
                  table_surface, observed.position.z)
    # Use the perception centre for planning and the Gazebo orientation to
    # align its square collision proxy. Plate yaw is free at deposit.
    initial = copy.deepcopy(observed)
    initial.position.x, initial.position.y = perceived.x, perceived.y
    initial.position.z = table_surface + PLATE_SIZE[2] / 2
    plan_scene = moveit_commander.PlanningSceneInterface(synchronous=True)
    if plan_scene.get_attached_objects(list(perception.OBJECT_IDS.values())):
        raise RuntimeError('MoveIt still has a utensil attached')
    scene_tools.add_collision_objects(plan_scene, table, initial, PLATE_ID, PLATE_SIZE)
    obstacles = perception.add_other_obstacles(plan_scene, read_model, 'plate')

    deposit_ok = check_deposit(move.target_pose.pose, initial, table, obstacles)
    grasp_ok = check_rim(plan_scene, observed, table_surface)
    if not grasp_ok or not deposit_ok:
        rospy.logwarn('Plate preflight blocked (rim=%s, deposit footprint=%s)', grasp_ok, deposit_ok)
        return 2
    rospy.loginfo('Rim IK and deposit footprint passed; run ended at preflight')
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', default='/perception_va50/poses_3d')
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node('plan_plate_rim_grasp')
    try:
        return run(args.topic)
    except (RuntimeError, rospy.ROSException, tf.Exception) as error:
        rospy.logerr('Plate preflight stopped: %s', error)
        return 1
    finally:
        moveit_commander.roscpp_shutdown()


if __name__ == '__main__':
    sys.exit(main())
