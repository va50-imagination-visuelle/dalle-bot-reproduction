import math
import os
import sys
import unittest

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
from fork_direction import handle_to_tip_angle


class ForkDirectionTests(unittest.TestCase):
    def test_project_images(self):
        # Hand-drawn regions isolate each utensil, not YOLOE segmentation outputs.
        cases = [
            ('real.png', [[198, 443], [219, 440], [266, 486], [382, 659],
                          [370, 679], [250, 519], [236, 507]], -126),
            ('target.png', [[265, 242], [306, 242], [306, 535], [265, 535],
                            [265, 400]], -90),
            # Knife: from the red handle toward the blade tip.
            ('real.png', [[551, 254], [541, 244], [528, 243], [519, 255],
                          [478, 271], [429, 299], [414, 288], [330, 335],
                          [285, 371], [317, 365], [547, 264]], 156),
            ('target.png', [[777, 230], [766, 254], [760, 285], [757, 373],
                            [769, 381], [767, 515], [781, 525], [792, 516],
                            [794, 505], [790, 493], [785, 269]], -91),
        ]
        for filename, contour, expected in cases:
            image = cv2.imread(os.path.join(ROOT, 'images', filename))
            angle = handle_to_tip_angle(image, np.asarray(contour))
            self.assertIsNotNone(angle, filename)
            difference = (angle - expected + 180) % 360 - 180
            self.assertLess(abs(difference), 10, filename)

    def test_ambiguous_colour_is_rejected(self):
        image = np.zeros((120, 120, 3), dtype=np.uint8)
        contour = np.array([[45, 10], [55, 10], [55, 110], [45, 110], [45, 60]])
        self.assertIsNone(handle_to_tip_angle(image, contour))
        image[55:65, 45:55] = (0, 0, 255)
        self.assertIsNone(handle_to_tip_angle(image, contour))


if __name__ == '__main__':
    unittest.main()
