#!/usr/bin/env python3

from perception_va50.msg import DetectedObject
from perception_va50.srv import PerceiveScene, PerceiveSceneResponse
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import os
import sys
import rospkg
from ultralytics import YOLOE
import cv2
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fork_direction import handle_to_tip_angle


class PerceptionNode:

    def __init__(self):

        # Récupérer le chemin du package ROS
        package_path = rospkg.RosPack().get_path("perception_va50")

        # Construire le chemin du modèle
        model_path = os.path.join(
            package_path, "models", "yoloe-26l-seg.pt"
        )  # TODO : mettre un modèle plus puissant

        rospy.init_node("perception_node")

        self.bridge = CvBridge()
        # Ustensiles dont l'angle est dirigé du manche rouge vers l'autre extrémité
        self.directed_labels = {
            label for label in ("fork", "knife")
            if rospy.get_param('~direct_{}_angle'.format(label), True)
        }

        # Charger YOLOE une seule fois
        self.model = YOLOE(model_path)
        self.model.set_classes(["fork", "plate", "knife"])

        self.service_extraction_pose = rospy.Service(
            "/perception_va50/perceive_scene", PerceiveScene, self.handle_perceive_scene
        )

    def handle_perceive_scene(self, req):

        if req.image_path == "":
            # Image depuis la caméra TIAGo
            ros_image = rospy.wait_for_message(
                "/gripper_eef_xtion/rgb/image_raw", Image, timeout=5.0
            )

            image = self.bridge.imgmsg_to_cv2(ros_image, desired_encoding="bgr8")

            # Enregistrer l'image réelle
            package_path = rospkg.RosPack().get_path("perception_va50")
            image_path = os.path.join(package_path, "images", "real.png")
            cv2.imwrite(image_path, image)

        else:
            # Image depuis un fichier
            image = cv2.imread(req.image_path)

        # Prédiction YOLOE
        results = self.model.predict(image, verbose=False)
        result = results[0]

        detected_objects = []

        if result.masks is not None:

            for mask, box in zip(result.masks.xy, result.boxes):

                class_id = int(box.cls[0])
                label = result.names[class_id]

                if label in self.directed_labels:
                    angle_deg = handle_to_tip_angle(image, mask)
                    if angle_deg is None:
                        rospy.logwarn('%s omitted: red handle direction is uncertain', label)
                        continue
                elif label == "plate":
                    angle_deg = 0
                else:
                    angle_deg = self.find_angle(mask)

                center = self.find_center(box.xyxy[0])

                detected_object = DetectedObject(
                    label=label,
                    center_x=center[0],
                    center_y=center[1],
                    angle_deg=angle_deg,
                )

                detected_objects.append(detected_object)

        return PerceiveSceneResponse(success=True, objects=detected_objects)

    def normalize_angle(self, angle):

        if -90 <= angle <= 90:
            return angle
        elif angle > 90:
            return angle - 180
        else:
            return angle + 180

    def find_angle(self, mask_object):

        points = np.asarray(mask_object, dtype=np.float32)

        vx, vy, x0, y0 = cv2.fitLine(points, cv2.DIST_L2, 0, 0.01, 0.01)

        vx = vx.item()
        vy = vy.item()

        return self.normalize_angle(np.degrees(np.arctan2(vy, vx)))

    def find_center(self, bbox):

        x1, y1, x2, y2 = bbox

        cx = float((x1 + x2) / 2)
        cy = float((y1 + y2) / 2)

        return (cx, cy)


if __name__ == "__main__":

    node = PerceptionNode()
    rospy.spin()
