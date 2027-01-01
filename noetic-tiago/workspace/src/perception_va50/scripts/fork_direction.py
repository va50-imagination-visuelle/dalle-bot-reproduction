"""Directed axis of the red-handled VA50 fork and knife, in image coordinates."""
import cv2
import numpy as np


def handle_to_tip_angle(image, contour):
    """Return degrees in [-180, 180], or None if the red handle is uncertain.

    Angle zero is image right, positive points down. The axis points from the
    red handle toward the opposite end (fork tines or knife tip); this is
    specific to the colour of these utensils.
    """
    if image is None or image.ndim != 3:
        return None
    points = np.asarray(contour, dtype=np.float32).reshape(-1, 2)
    if len(points) < 5 or not np.isfinite(points).all():
        return None
    mask = np.zeros(image.shape[:2], dtype=np.uint8)
    cv2.fillPoly(mask, [np.rint(points).astype(np.int32)], 255)
    ys, xs = np.nonzero(mask)
    if len(xs) < 100:
        return None
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    red = (((hsv[:, :, 0] <= 10) | (hsv[:, :, 0] >= 170)) &
           (hsv[:, :, 1] >= 100) & (hsv[:, :, 2] >= 30) & (mask != 0))
    red_y, red_x = np.nonzero(red)
    if len(red_x) < max(25, int(len(xs) * 0.02)):
        return None
    # Fit the direction to the mask, not to its bounding box.
    vx, vy, _, _ = cv2.fitLine(points, cv2.DIST_L2, 0, 0.01, 0.01).flatten()
    axis = np.array([vx, vy], dtype=float)
    foreground = np.column_stack((xs, ys)).astype(float)
    red_points = np.column_stack((red_x, red_y)).astype(float)
    projection = foreground.dot(axis)
    span = float(np.ptp(projection))
    if span < 20:
        return None
    # Require the red centroid to lie clearly toward one end. This rejects
    # ambiguous/occluded cases instead of assigning an arbitrary direction.
    offset = float((red_points.mean(axis=0) - foreground.mean(axis=0)).dot(axis))
    if abs(offset) < 0.12 * span:
        return None
    if offset > 0:
        axis = -axis
    return float(np.degrees(np.arctan2(axis[1], axis[0])))
