#!/usr/bin/env python3

import rospy

from perception_va50.msg import ObjectMove2D, ObjectMove3D
from perception_va50.srv import Convert_2d_to_3d

import tf2_ros
import tf2_geometry_msgs

from perception_va50.msg import ObjectMove2DArray, ObjectMove3D, ObjectMove3DArray


class PerceptionToRobot:

    def __init__(self):

        rospy.init_node("perception_to_robot")

        # Client du service de conversion 2D -> 3D
        rospy.wait_for_service("/perception_va50/convert_2d_to_3d")

        self.convert = rospy.ServiceProxy(
            "/perception_va50/convert_2d_to_3d", Convert_2d_to_3d
        )

        # Publisher des poses 3D
        self.publisher = rospy.Publisher(
            "/perception_va50/poses_3d", ObjectMove3DArray, queue_size=10, latch=True
        )

        # Subscriber des poses 2D
        self.subscriber = rospy.Subscriber(
            "/perception_va50/poses_2d", ObjectMove2DArray, self.callback
        )

        self.tf_buffer = tf2_ros.Buffer()

        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

    def callback(self, msg):

        moves_3d = []

        for move in msg.moves:

            initial = move.initial_pose
            target = move.target_pose

            # Conversion de la pose initiale
            response_initial = self.convert(
                int(round(initial.center_x)),
                int(round(initial.center_y)),
                initial.angle_deg,
            )

            initial_3d = response_initial.point_3d

            # Conversion de la pose cible
            response_target = self.convert(
                int(round(target.center_x)),
                int(round(target.center_y)),
                target.angle_deg,
            )

            target_3d = response_target.point_3d

            # Transformation vers base_footprint
            initial_robot = self.tf_buffer.transform(
                initial_3d, "base_footprint", rospy.Duration(1.0)
            )

            target_robot = self.tf_buffer.transform(
                target_3d, "base_footprint", rospy.Duration(1.0)
            )

            # Construction du message pour un objet
            pose_3d = ObjectMove3D(
                label=initial.label,
                initial_pose=initial_robot,
                target_pose=target_robot,
            )

            moves_3d.append(pose_3d)

        # Publication de tous les objets
        message = ObjectMove3DArray(moves=moves_3d)

        self.publisher.publish(message)


if __name__ == "__main__":

    node = PerceptionToRobot()
    rospy.spin()
