#!/usr/bin/env python3

import rospy
import tf
import math
import yaml
import os
import rospkg

from sensor_msgs.msg import JointState, CameraInfo


def main():

    rospy.init_node("save_pose")

    listener = tf.TransformListener()

    # 1. Recuperer le repere de la camera
    camera_info = rospy.wait_for_message(
        "/gripper_eef_xtion/depth_registered/camera_info", CameraInfo
    )

    camera_frame = camera_info.header.frame_id

    # 2. Verifier l'orientation de la camera
    listener.waitForTransform(
        "base_footprint", camera_frame, rospy.Time(0), rospy.Duration(5)
    )

    _, quaternion = listener.lookupTransform(
        "base_footprint", camera_frame, rospy.Time(0)
    )

    R = tf.transformations.quaternion_matrix(quaternion)

    error = math.degrees(math.acos(max(-1.0, min(1.0, -R[2, 2]))))

    rospy.loginfo(f"Angle avec la table : {90 - error:.2f} deg")

    if error > 2.0:
        rospy.logwarn("Camera mal orientee")
        return

    # 3. Recuperer les positions articulaires
    msg = rospy.wait_for_message("/joint_states", JointState)

    joints = dict(zip(msg.name, msg.position))

    names = ["torso_lift_joint"] + [f"arm_{i}_joint" for i in range(1, 8)]

    positions = {name: joints[name] for name in names}

    # 4. Enregistrer dans le fichier YAML
    package_path = rospkg.RosPack().get_path("robot_init_va50")

    path = os.path.join(package_path, "config", "initial_pose.yaml")

    with open(path, "w") as file:
        yaml.safe_dump(positions, file)

    rospy.loginfo("Camera correctement orientee")
    rospy.loginfo(f"Configuration enregistree : {path}")


if __name__ == "__main__":
    main()
