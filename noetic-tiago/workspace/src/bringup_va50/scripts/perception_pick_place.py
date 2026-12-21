#!/usr/bin/env python3
"""Relie la perception VA50 a la sequence de deplacement Gazebo.

1. Attend le message unique de /perception_va50/poses_3d.
2. Compare les poses initiales percues a Gazebo et affiche l'erreur.
3. Republie a 5 Hz sur ~live_topic : cibles de la perception (reestampillees)
   et poses initiales actualisees depuis Gazebo, car les scripts robotiques
   refusent les poses de plus de 60 s et relisent la pose du couteau apres
   chaque poussee.
4. Lance run_three_moves_gazebo.py sur ce topic.
"""
import copy
import math
import os
import subprocess
import sys
import threading

import rospy
from gazebo_msgs.srv import GetModelState
from geometry_msgs.msg import PoseStamped
from perception_va50.msg import ObjectMove3D, ObjectMove3DArray
from tf.transformations import quaternion_from_euler

FRAME = 'base_footprint'
LABELS = ('fork', 'plate', 'knife')


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def axis_of(q):
    """Axe X local projete sur la table (convention de la perception)."""
    x = 1 - 2 * (q.y * q.y + q.z * q.z)
    y = 2 * (q.x * q.y + q.w * q.z)
    norm = math.hypot(x, y)
    return (x / norm, y / norm) if norm > 1e-6 else None


def gazebo_initial(service, name, stamp):
    """Pose Gazebo dans la convention de la perception (comme publish_simulated_scene_poses)."""
    result = service(name, FRAME)
    if not result.success:
        raise RuntimeError(result.status_message)
    pose = PoseStamped()
    pose.header.frame_id = FRAME
    pose.header.stamp = stamp
    pose.pose.position = result.pose.position
    q = quaternion_from_euler(math.pi, 0, yaw_of(result.pose.orientation) + math.pi / 2)
    (pose.pose.orientation.x, pose.pose.orientation.y,
     pose.pose.orientation.z, pose.pose.orientation.w) = q
    return pose


def main():
    rospy.init_node('perception_pick_place')
    input_topic = rospy.get_param('~input_topic', '/perception_va50/poses_3d')
    live_topic = rospy.get_param('~live_topic', '/perception_va50/poses_3d_live')
    execute = rospy.get_param('~execute', True)
    timeout = rospy.get_param('~timeout', 300.0)
    max_initial_error = rospy.get_param('~max_initial_error', 0.03)

    rospy.loginfo('En attente des poses 3D sur %s ...', input_topic)
    perceived = rospy.wait_for_message(input_topic, ObjectMove3DArray, timeout=timeout)

    by_label = {}
    for move in perceived.moves:
        by_label.setdefault(move.label.lower(), []).append(move)
    for label in LABELS:
        if len(by_label.get(label, [])) != 1:
            rospy.logerr('Perception : %d detection(s) pour %s, 1 attendue',
                         len(by_label.get(label, [])), label)
            return 1
        for name in ('initial_pose', 'target_pose'):
            if getattr(by_label[label][0], name).header.frame_id != FRAME:
                rospy.logerr('%s de %s doit etre dans %s', name, label, FRAME)
                return 1

    rospy.wait_for_service('/gazebo/get_model_state', timeout=30)
    service = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)

    # Controle de la perception par rapport a la verite terrain Gazebo.
    now = rospy.Time.now()
    for label in LABELS:
        move = by_label[label][0]
        truth = gazebo_initial(service, label, now).pose
        p = move.initial_pose.pose.position
        error = math.hypot(p.x - truth.position.x, p.y - truth.position.y)
        text = '{} : erreur XY de la pose initiale percue = {:.1f} mm'.format(label, error * 1000)
        if label != 'plate':
            a, b = axis_of(move.initial_pose.pose.orientation), axis_of(truth.orientation)
            if a and b:
                angle = math.degrees(math.acos(min(1.0, abs(a[0] * b[0] + a[1] * b[1]))))
                text += ', erreur d\'axe = {:.1f} deg'.format(angle)
        t = move.target_pose.pose.position
        text += ' | cible : x={:.3f} y={:.3f} z={:.3f}'.format(t.x, t.y, t.z)
        rospy.loginfo(text)
        if error > max_initial_error:
            rospy.logerr('%s : la perception s\'ecarte de plus de %.0f mm de Gazebo, arret',
                         label, max_initial_error * 1000)
            return 1

    publisher = rospy.Publisher(live_topic, ObjectMove3DArray, queue_size=1, latch=True)
    stop = threading.Event()

    def republish():
        rate = rospy.Rate(5)
        while not stop.is_set() and not rospy.is_shutdown():
            stamp = rospy.Time.now()
            moves = []
            for label in LABELS:
                initial = gazebo_initial(service, label, stamp)
                target = PoseStamped()
                target.header.frame_id = FRAME
                target.header.stamp = stamp
                target.pose = copy.deepcopy(by_label[label][0].target_pose.pose)
                # Table plane: the target stays at the measured resting height of the object.
                target.pose.position.z = initial.pose.position.z
                moves.append(ObjectMove3D(label=label, initial_pose=initial, target_pose=target))
            publisher.publish(ObjectMove3DArray(moves=moves))
            rate.sleep()

    thread = threading.Thread(target=republish, daemon=True)
    thread.start()
    rospy.sleep(1.0)

    command = ['rosrun', 'va50_robot_control', 'run_three_moves_gazebo.py', '--topic', live_topic]
    if execute:
        command.append('--execute')
    rospy.loginfo('Lancement : %s', ' '.join(command))
    try:
        result = subprocess.call(command, env=dict(os.environ, PYTHONUNBUFFERED='1'))
    finally:
        stop.set()
    if result:
        rospy.logerr('Sequence pick & place terminee avec le code %d', result)
    else:
        rospy.loginfo('Sequence pick & place terminee avec succes')
    return result


if __name__ == '__main__':
    sys.exit(main())
