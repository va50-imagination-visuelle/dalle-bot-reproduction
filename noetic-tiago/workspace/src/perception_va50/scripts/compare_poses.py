#!/usr/bin/env python3

import rospy
import rospkg
import os

from perception_va50.srv import PerceiveScene
from perception_va50.msg import ObjectMove2D
from perception_va50.msg import ObjectMove2DArray
from std_msgs.msg import Bool


class ComparePosesNode:

    def __init__(self):

        rospy.init_node("compare_poses")

        package_path = rospkg.RosPack().get_path("perception_va50")
        self.target_path = os.path.join(package_path, "images", "target.png")

        # Client du service de perception
        rospy.wait_for_service("/perception_va50/perceive_scene")

        self.perceive = rospy.ServiceProxy(
            "/perception_va50/perceive_scene", PerceiveScene
        )

        # Publisher des poses 2D
        self.publisher = rospy.Publisher(
            "/perception_va50/poses_2d", ObjectMove2DArray, queue_size=10, latch=True
        )

    def compare_poses(self):

        # 1. Extraction des poses réelles et cibles
        real = self.perceive("").objects
        target = self.perceive(self.target_path).objects

        moves = []

        # 2. Matching des objets
        for a in real:
            for b in target:

                if a.label == b.label:

                    move = ObjectMove2D(initial_pose=a, target_pose=b)

                    moves.append(move)

                    break

        # 3. Publication de tous les objets
        message = ObjectMove2DArray(moves=moves)

        self.publisher.publish(message)


if __name__ == "__main__":

    node = ComparePosesNode()

    # Attendre que le robot soit prêt
    rospy.loginfo("En attente du robot...")

    msg = rospy.wait_for_message("/robot_init_va50/ready", Bool)

    if msg.data:
        rospy.loginfo("Robot pret, lancement de la perception")
        node.compare_poses()

    rospy.spin()
