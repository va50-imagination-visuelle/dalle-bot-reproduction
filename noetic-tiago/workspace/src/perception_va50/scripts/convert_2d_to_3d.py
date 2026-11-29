#!/usr/bin/env python3

import rospy

from sensor_msgs.msg import CameraInfo, Image
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from perception_va50.srv import Convert_2d_to_3d, Convert_2d_to_3dResponse
import math
from tf.transformations import quaternion_from_euler


class Convert2DTo3D:

    def __init__(self):
        rospy.init_node("convert_2d_to_3d")

        self.bridge = CvBridge()
        self.depth_image = None

        self.camera_info_subscriber = rospy.Subscriber(
            "/gripper_eef_xtion/depth_registered/camera_info",
            CameraInfo,
            self.camera_info_callback,
        )

        self.depth_image_subscriber = rospy.Subscriber(
            "/gripper_eef_xtion/depth_registered/image_raw",
            Image,
            self.depth_image_callback,
        )

        self.convert_2d_to_3d_service = rospy.Service(
            "/perception_va50/convert_2d_to_3d",
            Convert_2d_to_3d,
            self.handle_convert_2d_to_3d,
        )

        rospy.loginfo("Convert 2D to 3D node started")

    def camera_info_callback(self, msg):
        self.alpha_u = msg.K[0]
        self.alpha_v = msg.K[4]
        self.u0 = msg.K[2]
        self.v0 = msg.K[5]

    def depth_image_callback(self, msg):

        self.depth_image = self.bridge.imgmsg_to_cv2(
            msg, desired_encoding="passthrough"
        )

        self.depth_frame = msg.header.frame_id
        self.depth_stamp = msg.header.stamp

    def handle_convert_2d_to_3d(self, req):

        u = req.u
        v = req.v
        angle_deg = req.angle_deg

        z_3d = float(self.depth_image[v, u])

        x_3d = (u - self.u0) * z_3d / self.alpha_u
        y_3d = (v - self.v0) * z_3d / self.alpha_v

        pose_stamped = PoseStamped()
        pose_stamped.header.stamp = self.depth_stamp
        pose_stamped.header.frame_id = self.depth_frame

        pose_stamped.pose.position.x = x_3d
        pose_stamped.pose.position.y = y_3d
        pose_stamped.pose.position.z = z_3d

        angle_rad = math.radians(angle_deg)

        # Conversion en quaternion (rotation autour de Z)
        q = quaternion_from_euler(0, 0, angle_rad)

        pose_stamped.pose.orientation.x = q[0]
        pose_stamped.pose.orientation.y = q[1]
        pose_stamped.pose.orientation.z = q[2]
        pose_stamped.pose.orientation.w = q[3]

        rospy.loginfo(
            f"2D -> 3D | Pixel: ({u}, {v}) | "
            f"Position: X={x_3d:.3f} m, Y={y_3d:.3f} m, Z={z_3d:.3f} m"
        )

        return Convert_2d_to_3dResponse(point_3d=pose_stamped)


if __name__ == "__main__":
    node = Convert2DTo3D()
    rospy.spin()
