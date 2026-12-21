#!/usr/bin/env python3

import rospy
import moveit_commander
import tf
import math
import sys
import yaml
import os
import rospkg

from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Bool


def main():

    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("init_robot")

    arm = moveit_commander.MoveGroupCommander("arm_torso")
    listener = tf.TransformListener()

    # Publisher : robot prêt
    publisher = rospy.Publisher(
        "/robot_init_va50/ready", Bool, queue_size=1, latch=True
    )

    # 1. Charger les positions sauvegardées
    package_path = rospkg.RosPack().get_path("robot_init_va50")
    path = os.path.join(package_path, "config", "initial_pose.yaml")

    with open(path, "r") as file:
        joints = yaml.safe_load(file)

    # 2. Déplacement du robot
    arm.set_joint_value_target(joints)

    if not arm.go(wait=True):
        rospy.logerr("Déplacement échoué")
        return

    arm.stop()

    # 3. Récupération du repère caméra
    camera_info = rospy.wait_for_message(
        "/gripper_eef_xtion/depth_registered/camera_info", CameraInfo
    )

    camera_frame = camera_info.header.frame_id

    # 4. Récupération de la rotation
    listener.waitForTransform(
        "base_footprint", camera_frame, rospy.Time(0), rospy.Duration(5)
    )

    _, quaternion = listener.lookupTransform(
        "base_footprint", camera_frame, rospy.Time(0)
    )

    R = tf.transformations.quaternion_matrix(quaternion)

    # 5. Vérification de l'orientation
    error = math.degrees(math.acos(max(-1.0, min(1.0, -R[2, 2]))))

    rospy.loginfo(f"Angle avec la table : {90 - error:.2f} deg")

    if error <= 10.0:
        rospy.loginfo("Camera correctement orientee")

        # 6. Signaler que le robot est prêt
        publisher.publish(Bool(data=True))
        rospy.loginfo("Robot pret pour la perception")

        rospy.spin()

    else:
        rospy.logwarn("Camera mal orientee")


if __name__ == "__main__":
    main()
