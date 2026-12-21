#!/usr/bin/env python3
"""Gazebo-only perception substitute using the project's recorded targets."""
import argparse
import math
import sys

import rospy
from gazebo_msgs.srv import GetModelState
from geometry_msgs.msg import PoseStamped
from perception_va50.msg import ObjectMove3D, ObjectMove3DArray
from tf.transformations import quaternion_from_euler


TARGETS = (
    ('fork', (.6234886586900221, .13422506518431665, .33899369331489837),
     (-.00010045735782272205, .9999569690873243, -.004568902234384933, -.008073104383335724)),
    ('knife', (.6323417230481946, -.21558331578268602, .3468957862359711),
     (-.015153546581681972, .9998421476133048, -.004446854031323367, -.008140968691482927)),
    ('plate', (.6320318821144219, -.04248422663087203, .33898991022301417),
     (-.7056060605563126, .7085436031043707, .002458372840388173, -.008944619000017588)),
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', default='/perception_va50/sequence_live_sim')
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])
    rospy.init_node('va50_sequence_live_sim')
    rospy.wait_for_service('/gazebo/get_model_state', timeout=15)
    service = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
    publisher = rospy.Publisher(args.topic, ObjectMove3DArray, queue_size=1, latch=True)
    rate = rospy.Rate(5)
    while not rospy.is_shutdown():
        moves = []
        stamp = rospy.Time.now()
        for name, position, quaternion in TARGETS:
            result = service(name, 'base_footprint')
            if not result.success:
                raise RuntimeError(result.status_message)
            initial = PoseStamped()
            initial.header.frame_id = 'base_footprint'
            initial.header.stamp = stamp
            initial.pose.position = result.pose.position
            q = result.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            q = quaternion_from_euler(math.pi, 0, yaw + math.pi / 2)
            (initial.pose.orientation.x, initial.pose.orientation.y,
             initial.pose.orientation.z, initial.pose.orientation.w) = q
            target = PoseStamped()
            target.header = initial.header
            target.pose.position.x, target.pose.position.y, target.pose.position.z = position
            (target.pose.orientation.x, target.pose.orientation.y,
             target.pose.orientation.z, target.pose.orientation.w) = quaternion
            moves.append(ObjectMove3D(label=name, initial_pose=initial, target_pose=target))
        publisher.publish(ObjectMove3DArray(moves=moves))
        rate.sleep()


if __name__ == '__main__':
    main()
