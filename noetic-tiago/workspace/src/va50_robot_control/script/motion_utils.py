"""Shared MoveIt, collision scene and gripper utilities for the VA50 pipeline."""

import math
import os
import time

import rospy
import rospkg
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import (GetPositionFK, GetPositionFKRequest,
                             GetPositionIK, GetPositionIKRequest)
from sensor_msgs.msg import JointState
from tf.transformations import inverse_matrix, quaternion_from_matrix, quaternion_matrix
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


PLANNING_GROUP = "arm_torso"
PLANNING_FRAME = "base_footprint"
EEF_LINK = "arm_tool_link"
GRASP_FRAME = "gripper_grasping_frame"

# Fork collision box dimensions from models/fork/model.sdf (metres).
FORK_SIZE = (0.0197, 0.190, 0.0117)
# Bounding boxes measured from table_dining/meshes/table2.dae. They approximate
# the tabletop and four legs while keeping the scene lightweight for OMPL.
TABLE_TOP_SIZE = (0.942, 0.471, 0.020)
TABLE_TOP_CENTER_Z = 0.329
TABLE_LEG_SIZE = (0.050, 0.050, 0.652)
TABLE_LEG_CENTER_Z = -0.007
TABLE_LEG_CENTERS_XY = ((-0.435, -0.205), (-0.435, 0.215),
                        (0.455, -0.205), (0.455, 0.215))

# In the fork mesh, the four tines are on local +Y; grasp the handle at -Y.
HANDLE_OFFSET_LOCAL = (0.0, -0.060, 0.0)
# Approach high enough for the long finger boxes to clear the table during
# lateral motion, then descend vertically until their tips surround the handle.
PREGRASP_CLEARANCE = 0.130
LIFT_DISTANCE = 0.080
PLACE_RELEASE_CLEARANCE = 0.010
PLACE_POSITION_TOLERANCE = 0.020  # m
PLACE_ORIENTATION_TOLERANCE = 0.15  # rad

GRIPPER_JOINTS = ("gripper_left_finger_joint",
                  "gripper_right_finger_joint")
GRIPPER_OPEN_POSITION = 0.045
GRIPPER_CLOSED_POSITION = 0.0
GRIPPER_COMMAND_TIME = 2.0
GRIPPER_TOUCH_LINKS = ("arm_tool_link", "gripper_link",
                       "gripper_left_finger_link",
                       "gripper_right_finger_link")

POSITION_TOLERANCE = 0.015  # m
MOVEIT_POSITION_TOLERANCE = 0.005  # m
ORIENTATION_TOLERANCE = 0.050  # rad
MOVEIT_ORIENTATION_COMPONENT_TOLERANCE = 0.020  # rad per constrained axis
PLANNING_TIME = 10.0
VELOCITY_SCALING = 0.15
ACCELERATION_SCALING = 0.15

TABLE_OBJECT_ID = "tiago_pregrasp_table_top"
FORK_OBJECT_ID = "tiago_pregrasp_fork"
TABLE_LEG_OBJECT_IDS = tuple("tiago_pregrasp_table_leg_{}".format(i)
                             for i in range(1, 5))
LEGACY_OBJECT_IDS = ("table_top_pregrasp", "fork_collision_pregrasp")


def pose_error(actual, target):
    dx = actual.position.x - target.position.x
    dy = actual.position.y - target.position.y
    dz = actual.position.z - target.position.z
    position = math.sqrt(dx * dx + dy * dy + dz * dz)
    actual_q = (actual.orientation.x, actual.orientation.y,
                actual.orientation.z, actual.orientation.w)
    target_q = (target.orientation.x, target.orientation.y,
                target.orientation.z, target.orientation.w)
    dot = min(1.0, abs(sum(a * b for a, b in zip(actual_q, target_q))))
    return position, 2.0 * math.acos(dot)


def validate_ik(target, avoid_collisions, robot_state=None, timeout=3.0):
    rospy.wait_for_service("/compute_ik", timeout=10.0)
    request = GetPositionIKRequest()
    request.ik_request.group_name = PLANNING_GROUP
    request.ik_request.ik_link_name = EEF_LINK
    request.ik_request.pose_stamped = target
    request.ik_request.avoid_collisions = avoid_collisions
    request.ik_request.timeout = rospy.Duration(timeout)
    if robot_state is not None:
        request.ik_request.robot_state = robot_state
    response = rospy.ServiceProxy("/compute_ik", GetPositionIK)(request)
    return response.error_code.val


def get_gazebo_model(service, name):
    result = service(name, PLANNING_FRAME)
    if not result.success:
        raise RuntimeError("Gazebo could not return pose for model '{}': {}".format(
            name, result.status_message))
    return result.pose


def normalized_pose(pose_stamped):
    position = pose_stamped.pose.position
    quaternion = pose_stamped.pose.orientation
    values = (position.x, position.y, position.z,
              quaternion.x, quaternion.y, quaternion.z, quaternion.w)
    if not all(math.isfinite(value) for value in values):
        raise RuntimeError("Perception pose contains a non-finite value")

    norm = math.sqrt(quaternion.x * quaternion.x +
                     quaternion.y * quaternion.y +
                     quaternion.z * quaternion.z +
                     quaternion.w * quaternion.w)
    if norm < 1e-6:
        raise RuntimeError("Perception pose contains a null quaternion")
    quaternion.x /= norm
    quaternion.y /= norm
    quaternion.z /= norm
    quaternion.w /= norm
    return pose_stamped


def wait_for_scene_objects(scene, expected, timeout=5.0):
    deadline = time.time() + timeout
    while time.time() < deadline and not rospy.is_shutdown():
        known = set(scene.get_known_object_names())
        if set(expected).issubset(known):
            return
        rospy.sleep(0.1)
    raise RuntimeError("MoveIt did not register collision objects: {}".format(
        ", ".join(expected)))


def wait_for_scene_object_removed(scene, object_id, timeout=5.0):
    deadline = time.time() + timeout
    while time.time() < deadline and not rospy.is_shutdown():
        if object_id not in scene.get_known_object_names():
            return
        rospy.sleep(0.1)
    raise RuntimeError("MoveIt did not remove collision object: {}".format(
        object_id))


def wait_for_attached_object(scene, object_id, timeout=5.0):
    deadline = time.time() + timeout
    while time.time() < deadline and not rospy.is_shutdown():
        if object_id in scene.get_attached_objects([object_id]):
            return
        rospy.sleep(0.1)
    raise RuntimeError("MoveIt did not attach collision object: {}".format(
        object_id))


def command_gripper(publisher, position):
    deadline = time.time() + 5.0
    while publisher.get_num_connections() == 0 and time.time() < deadline:
        rospy.sleep(0.1)
    if publisher.get_num_connections() == 0:
        raise RuntimeError("No subscriber on /gripper_controller/command")

    command = JointTrajectory()
    command.header.stamp = rospy.Time.now()
    command.joint_names = list(GRIPPER_JOINTS)
    point = JointTrajectoryPoint()
    point.positions = [position, position]
    point.time_from_start = rospy.Duration(GRIPPER_COMMAND_TIME)
    command.points = [point]
    publisher.publish(command)
    rospy.sleep(GRIPPER_COMMAND_TIME + 0.5)

    state = rospy.wait_for_message("/joint_states", JointState, timeout=5.0)
    positions = []
    efforts = []
    for joint in GRIPPER_JOINTS:
        index = state.name.index(joint)
        positions.append(state.position[index])
        efforts.append(state.effort[index])
    rospy.loginfo(
        "Gripper command %.3f m; measured positions=(%.4f, %.4f) m; "
        "efforts=(%.3f, %.3f)", position, positions[0], positions[1],
        efforts[0], efforts[1])
    return positions, efforts


def execute_cartesian(group, target_pose, label):
    trajectory, fraction = group.compute_cartesian_path(
        [target_pose], 0.005, 0.0, avoid_collisions=True)
    rospy.loginfo("%s Cartesian path fraction: %.3f", label, fraction)
    if fraction < 0.999 or not trajectory.joint_trajectory.points:
        raise RuntimeError(
            "{} Cartesian path is incomplete ({:.1f}%)".format(
                label, 100.0 * fraction))
    if not group.execute(trajectory, wait=True):
        group.stop()
        raise RuntimeError("MoveIt failed to execute {} path".format(label))
    group.stop()
    return trajectory


def pose_matrix(pose):
    matrix = quaternion_matrix((pose.orientation.x, pose.orientation.y,
                                pose.orientation.z, pose.orientation.w))
    matrix[:3, 3] = (pose.position.x, pose.position.y, pose.position.z)
    return matrix


def add_collision_objects(scene, table_pose, fork_pose, object_id=FORK_OBJECT_ID,
                          object_size=FORK_SIZE):
    # Remove only this script's own IDs so rerunning it refreshes live poses.
    scene.remove_attached_object(EEF_LINK, name=object_id)
    rospy.sleep(0.2)
    for old_id in ((TABLE_OBJECT_ID, object_id) + TABLE_LEG_OBJECT_IDS + LEGACY_OBJECT_IDS):
        scene.remove_world_object(old_id)

    table = PoseStamped()
    table.header.frame_id = PLANNING_FRAME
    table.pose.position.x = table_pose.position.x
    table.pose.position.y = table_pose.position.y
    table.pose.position.z = table_pose.position.z + TABLE_TOP_CENTER_Z
    table.pose.orientation = table_pose.orientation
    scene.add_box(TABLE_OBJECT_ID, table, size=TABLE_TOP_SIZE)

    table_q = (table_pose.orientation.x, table_pose.orientation.y,
               table_pose.orientation.z, table_pose.orientation.w)
    table_rotation = quaternion_matrix(table_q)[:3, :3]
    for leg_id, (local_x, local_y) in zip(TABLE_LEG_OBJECT_IDS,
                                          TABLE_LEG_CENTERS_XY):
        offset = table_rotation.dot((local_x, local_y, TABLE_LEG_CENTER_Z))
        leg = PoseStamped()
        leg.header.frame_id = PLANNING_FRAME
        leg.pose.position.x = table_pose.position.x + offset[0]
        leg.pose.position.y = table_pose.position.y + offset[1]
        leg.pose.position.z = table_pose.position.z + offset[2]
        leg.pose.orientation = table_pose.orientation
        scene.add_box(leg_id, leg, size=TABLE_LEG_SIZE)

    fork = PoseStamped()
    fork.header.frame_id = PLANNING_FRAME
    fork.pose = fork_pose
    scene.add_box(object_id, fork, size=object_size)
    wait_for_scene_objects(
        scene, (TABLE_OBJECT_ID, object_id) + TABLE_LEG_OBJECT_IDS)


def make_pregrasp_target(fork_pose, tool_to_grasp, object_size=FORK_SIZE,
                         grasp_offset=HANDLE_OFFSET_LOCAL):
    fork_q = (fork_pose.orientation.x, fork_pose.orientation.y,
              fork_pose.orientation.z, fork_pose.orientation.w)
    fork_rotation = quaternion_matrix(fork_q)[:3, :3]

    # Locate the grasp point along the fork's local handle axis.
    handle_offset = fork_rotation.dot(grasp_offset)
    target_position = (
        fork_pose.position.x + handle_offset[0],
        fork_pose.position.y + handle_offset[1],
        fork_pose.position.z + object_size[2] / 2.0 + PREGRASP_CLEARANCE,
    )

    # grasp_frame +X follows the fingers toward the object (downward for a
    # top-down approach); +Y is the jaw-closing direction across the fork.
    closing_axis = fork_rotation.dot((1.0, 0.0, 0.0))
    approach_axis = (0.0, 0.0, -1.0)
    closing_axis = (closing_axis[0], closing_axis[1], 0.0)
    third_axis = (
        approach_axis[1] * closing_axis[2] - approach_axis[2] * closing_axis[1],
        approach_axis[2] * closing_axis[0] - approach_axis[0] * closing_axis[2],
        approach_axis[0] * closing_axis[1] - approach_axis[1] * closing_axis[0],
    )
    grasp_rotation = [
        [approach_axis[0], closing_axis[0], third_axis[0]],
        [approach_axis[1], closing_axis[1], third_axis[1]],
        [approach_axis[2], closing_axis[2], third_axis[2]],
    ]

    base_to_grasp = quaternion_matrix(quaternion_from_matrix(
        _homogeneous(grasp_rotation, target_position)))
    base_to_grasp[:3, 3] = target_position
    base_to_tool = base_to_grasp.dot(inverse_matrix(tool_to_grasp))

    target = PoseStamped()
    target.header.frame_id = PLANNING_FRAME
    target.header.stamp = rospy.Time.now()
    target.pose.position.x = base_to_tool[0, 3]
    target.pose.position.y = base_to_tool[1, 3]
    target.pose.position.z = base_to_tool[2, 3]
    q = quaternion_from_matrix(base_to_tool)
    (target.pose.orientation.x, target.pose.orientation.y,
     target.pose.orientation.z, target.pose.orientation.w) = q
    return target, target_position


def _homogeneous(rotation, translation):
    matrix = [[rotation[row][column] for column in range(3)] + [translation[row]]
              for row in range(3)]
    matrix.append([0.0, 0.0, 0.0, 1.0])
    return matrix


def verify_robot_description_resources():
    # MoveIt can start even when package:// collision meshes cannot be resolved.
    # In that case collision checking silently loses important robot geometry.
    resources = {
        "tiago_description": ("meshes/arm/arm_3_collision.dae",),
        "pal_gripper_description": (
            "meshes/gripper_link_collision.stl",
            "meshes/gripper_finger_link.stl",
        ),
    }
    package_index = rospkg.RosPack()
    missing = []
    for package_name, files in resources.items():
        try:
            package_path = package_index.get_path(package_name)
        except rospkg.ResourceNotFound:
            missing.append(package_name)
            continue
        missing.extend(os.path.join(package_name, relative)
                       for relative in files
                       if not os.path.isfile(os.path.join(package_path, relative)))
    if missing:
        raise RuntimeError(
            "Robot collision description is incomplete; missing ROS resources: {}. "
            "Source /opt/pal/gallium/setup.bash before planning.".format(
                ", ".join(missing)))


def verify_plan_endpoint(robot, trajectory, target):
    if not trajectory.joint_trajectory.points:
        raise RuntimeError("MoveIt returned an empty joint trajectory")

    final_state = robot.get_current_state()
    positions_by_name = dict(zip(final_state.joint_state.name,
                                 final_state.joint_state.position))
    final_point = trajectory.joint_trajectory.points[-1]
    positions_by_name.update(zip(trajectory.joint_trajectory.joint_names,
                                 final_point.positions))
    final_state.joint_state.position = [
        positions_by_name[name] for name in final_state.joint_state.name
    ]

    request = GetPositionFKRequest()
    request.header.frame_id = PLANNING_FRAME
    request.fk_link_names = [EEF_LINK]
    request.robot_state = final_state
    rospy.wait_for_service("/compute_fk", timeout=10.0)
    response = rospy.ServiceProxy("/compute_fk", GetPositionFK)(request)
    if response.error_code.val != 1 or not response.pose_stamped:
        raise RuntimeError("MoveIt FK could not verify the final planned pose "
                           "(error {})".format(response.error_code.val))

    position, orientation = pose_error(response.pose_stamped[0].pose, target.pose)
    rospy.loginfo("Planned endpoint error: position %.4f m, orientation %.4f rad",
                  position, orientation)
    if position > POSITION_TOLERANCE or orientation > ORIENTATION_TOLERANCE:
        raise RuntimeError("Planned endpoint exceeds the configured tolerances")
