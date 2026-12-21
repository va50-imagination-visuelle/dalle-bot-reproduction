#!/usr/bin/env python3
"""Run the perception pick-and-place sequence for a knife."""
import sys

import rospkg
import rospy

sys.path.insert(0, rospkg.RosPack().get_path('va50_robot_control') + '/script')
import pick_place_perception


if __name__ == '__main__':
    # Keep one implementation of the collision checks and grasp sequence.
    # The knife is grasped at its centre unless --grasp-along-mm is supplied.
    if '--object' in rospy.myargv(argv=sys.argv)[1:]:
        raise SystemExit('The object is fixed to knife in this entry point')
    sys.argv[1:1] = ['--object', 'knife']
    sys.exit(pick_place_perception.main())
