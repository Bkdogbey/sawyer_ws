#!/usr/bin/env python3
"""
vision_utils.py — shared vision utilities for Sawyer camera tasks.
Provides: frame capture, HSV/intensity object detection, black-X bin marker
detection, 3D back-projection, and IK helpers.
"""

import rospy
import numpy as np
import cv2
from cv_bridge import CvBridge, CvBridgeError

from sensor_msgs.msg import CameraInfo
from geometry_msgs.msg import Pose, Point, Quaternion

CAMERA_NAME   = 'head_camera'
MIN_BLOB_AREA = 200
MAX_BLOB_AREA = 15000

MIN_MARKER_AREA = 300
MAX_MARKER_AREA = 20000

DOWN_QUAT = Quaternion(x=0.0, y=1.0, z=0.0, w=0.0)

COLOR_RANGES = {
    'red':    [( 0,  70, 50), ( 10, 255, 255),
               (170, 70, 50), (179, 255, 255)],
    'green':  [( 35, 70, 50), ( 85, 255, 255)],
    'blue':   [( 90, 50, 50), (130, 255, 255)],
    'yellow': [( 20, 70, 60), ( 35, 255, 255)],
    'orange': [( 10, 70, 60), ( 22, 255, 255)],
}

# ---------------------------------------------------------------------------
# Image capture
# ---------------------------------------------------------------------------
_latest_frame = [None]
_bridge = CvBridge()


def _image_callback(msg):
    try:
        _latest_frame[0] = _bridge.imgmsg_to_cv2(msg, 'bgr8')
    except CvBridgeError as e:
        rospy.logwarn("cv_bridge error: %s", e)


def grab_frame(cameras, n_settle=10):
    """Start streaming and return a settled frame."""
    cameras.set_callback(CAMERA_NAME, _image_callback, rectify_image=True)
    rospy.loginfo("Waiting for camera frames...")
    rate = rospy.Rate(30)
    for _ in range(n_settle * 2):
        if _latest_frame[0] is not None:
            break
        rate.sleep()
    if _latest_frame[0] is None:
        raise RuntimeError("No frames received from %s" % CAMERA_NAME)
    for _ in range(n_settle):
        rate.sleep()
    return _latest_frame[0].copy()


# ---------------------------------------------------------------------------
# Table ROI detection
# ---------------------------------------------------------------------------
def detect_table_roi(frame, save_image=False):
    """
    Detect the table surface as the largest bright, low-saturation region.
    Returns a binary mask (255 = table, 0 = background).
    """
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    s_channel = hsv[:, :, 1]
    v_channel = hsv[:, :, 2]
    table_pixels = (v_channel > 100) & (s_channel < 60)
    raw_mask = (table_pixels.astype(np.uint8)) * 255

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15))
    raw_mask = cv2.morphologyEx(raw_mask, cv2.MORPH_CLOSE, kernel)
    raw_mask = cv2.morphologyEx(raw_mask, cv2.MORPH_OPEN, kernel)

    contours, _ = cv2.findContours(raw_mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        rospy.logwarn("Could not detect table surface.")
        return np.ones(frame.shape[:2], dtype=np.uint8) * 255

    table_contour = max(contours, key=cv2.contourArea)
    table_mask = np.zeros(frame.shape[:2], dtype=np.uint8)
    cv2.drawContours(table_mask, [table_contour], -1, 255, cv2.FILLED)

    erode_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
    table_mask = cv2.erode(table_mask, erode_k)

    area = cv2.contourArea(table_contour)
    rospy.loginfo("Table ROI: %d px² (%.1f%% of frame)",
                  area, 100.0 * area / (frame.shape[0] * frame.shape[1]))

    if save_image:
        annotated = frame.copy()
        cv2.drawContours(annotated, [table_contour], -1, (0, 255, 0), 2)
        cv2.imwrite('detect_table.png', annotated)
        rospy.loginfo("Saved detect_table.png")

    return table_mask


# ---------------------------------------------------------------------------
# Object detection (HSV color / intensity)
# ---------------------------------------------------------------------------
def _make_hsv_mask(frame, color_name):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    ranges = COLOR_RANGES[color_name]
    if len(ranges) == 4:
        lo1, hi1, lo2, hi2 = [np.array(r) for r in ranges]
        mask = cv2.inRange(hsv, lo1, hi1) | cv2.inRange(hsv, lo2, hi2)
    else:
        lo, hi = np.array(ranges[0]), np.array(ranges[1])
        mask = cv2.inRange(hsv, lo, hi)
    return mask


def _make_intensity_mask(frame, invert=False):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (9, 9), 2)
    thresh_type = cv2.THRESH_BINARY_INV if not invert else cv2.THRESH_BINARY
    _, mask = cv2.threshold(blur, 0, 255, thresh_type + cv2.THRESH_OTSU)
    return mask


def _find_best_contour(mask, min_area=MIN_BLOB_AREA, max_area=MAX_BLOB_AREA,
                       min_solidity=0.5, roi_mask=None):
    if roi_mask is not None:
        mask = cv2.bitwise_and(mask, roi_mask)

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None, mask

    candidates = []
    for c in contours:
        area = cv2.contourArea(c)
        if area < min_area or area > max_area:
            continue
        hull_area = cv2.contourArea(cv2.convexHull(c))
        solidity = area / hull_area if hull_area > 0 else 0
        if solidity < min_solidity:
            continue
        candidates.append((area, c))

    if not candidates:
        return None, mask

    _, best = max(candidates, key=lambda x: x[0])
    return best, mask


def detect_object(frame, color=None, invert=False, save_image=False,
                  table_mask=None):
    """
    Returns (cx, cy) pixel centroid of the detected colored object, or None.
    """
    if color:
        mask = _make_hsv_mask(frame, color)
    else:
        mask = _make_intensity_mask(frame, invert)

    best, cleaned_mask = _find_best_contour(mask, roi_mask=table_mask)
    if best is None:
        rospy.logwarn("No object detected (mode=%s).", color or 'intensity')
        return None

    area = cv2.contourArea(best)
    M = cv2.moments(best)
    if M['m00'] == 0:
        return None
    cx = int(M['m10'] / M['m00'])
    cy = int(M['m01'] / M['m00'])

    if save_image:
        annotated = frame.copy()
        all_contours, _ = cv2.findContours(
            cleaned_mask.copy(), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in all_contours:
            a = cv2.contourArea(c)
            if MIN_BLOB_AREA <= a <= MAX_BLOB_AREA:
                cv2.drawContours(annotated, [c], -1, (0, 255, 255), 1)
        cv2.drawContours(annotated, [best], -1, (0, 255, 0), 2)
        cv2.circle(annotated, (cx, cy), 8, (0, 0, 255), -1)
        label = "%s  area=%d" % (color or 'intensity', area)
        cv2.putText(annotated, label, (cx + 12, cy - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.imwrite('detect.png', annotated)
        cv2.imwrite('detect_mask.png', cleaned_mask)
        rospy.loginfo("Saved detect.png and detect_mask.png")

    rospy.loginfo("Detected %s object: centroid=(%d, %d)  area=%.0f px²",
                  color or 'intensity', cx, cy, area)
    return cx, cy


# ---------------------------------------------------------------------------
# Bin marker detection (black X on lighter surface)
# ---------------------------------------------------------------------------
def detect_bin_marker(frame, save_image=False, table_mask=None):
    """
    Detect a black X marker on a lighter surface (the bin/plate).
    Returns (cx, cy) pixel centroid of the marker, or None.
    """
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5, 5), 1)
    _, mask = cv2.threshold(blur, 60, 255, cv2.THRESH_BINARY_INV)

    best, cleaned_mask = _find_best_contour(
        mask, min_area=MIN_MARKER_AREA, max_area=MAX_MARKER_AREA,
        min_solidity=0.3, roi_mask=table_mask)
    if best is None:
        rospy.logwarn("No bin marker (black X) detected.")
        return None

    area = cv2.contourArea(best)
    M = cv2.moments(best)
    if M['m00'] == 0:
        return None
    cx = int(M['m10'] / M['m00'])
    cy = int(M['m01'] / M['m00'])

    if save_image:
        annotated = frame.copy()
        cv2.drawContours(annotated, [best], -1, (255, 0, 255), 2)
        cv2.circle(annotated, (cx, cy), 8, (255, 0, 255), -1)
        label = "bin  area=%d" % area
        cv2.putText(annotated, label, (cx + 12, cy - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2)
        cv2.imwrite('detect_bin.png', annotated)
        cv2.imwrite('detect_bin_mask.png', cleaned_mask)
        rospy.loginfo("Saved detect_bin.png and detect_bin_mask.png")

    rospy.loginfo("Detected bin marker: centroid=(%d, %d)  area=%.0f px²",
                  cx, cy, area)
    return cx, cy


# ---------------------------------------------------------------------------
# 3D back-projection
# ---------------------------------------------------------------------------
def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2*(y*y + z*z),   2*(x*y - w*z),       2*(x*z + w*y)     ],
        [2*(x*y + w*z),        1 - 2*(x*x + z*z),   2*(y*z - w*x)     ],
        [2*(x*z - w*y),        2*(y*z + w*x),        1 - 2*(x*x + y*y) ],
    ])


def pixel_to_base_point(cx, cy, cam_info, tf_transform, table_z):
    """
    Back-project image pixel (cx, cy) to a 3D point in the robot base frame
    at the known table height table_z.
    """
    fx  = cam_info.K[0];  fy  = cam_info.K[4]
    cx0 = cam_info.K[2];  cy0 = cam_info.K[5]

    ray_cam = np.array([(cx - cx0) / fx, (cy - cy0) / fy, 1.0])

    t_msg = tf_transform.transform
    R = quat_to_matrix(t_msg.rotation)
    t = np.array([t_msg.translation.x, t_msg.translation.y, t_msg.translation.z])

    ray_base_z = (R @ ray_cam)[2]
    if abs(ray_base_z) < 1e-6:
        rospy.logerr("Ray is parallel to table plane — cannot back-project.")
        return None

    d = (table_z - t[2]) / ray_base_z
    if d <= 0:
        rospy.logerr("Computed depth d=%.3f is behind the camera.", d)
        return None

    P_base = R @ (d * ray_cam) + t
    return P_base


# ---------------------------------------------------------------------------
# IK helpers
# ---------------------------------------------------------------------------
def make_pose(x, y, z):
    return Pose(position=Point(x=x, y=y, z=z), orientation=DOWN_QUAT)


def ik_or_abort(limb, pose, label):
    from utils import JOINT_NAMES
    seed = limb.joint_angles()
    solution = limb.ik_request(
        pose, end_point='right_hand', joint_seed=seed,
    )
    if not solution:
        solution = limb.ik_request(
            pose, end_point='right_hand', joint_seed=seed,
            allow_collision=True,
        )
        if solution:
            rospy.logwarn("IK %s: using collision-allowed solution.", label)
    if not solution:
        rospy.logerr("IK failed for %s pose (x=%.3f y=%.3f z=%.3f). "
                     "Move the object closer to where PICK was recorded.",
                     label, pose.position.x, pose.position.y, pose.position.z)
        return None
    angles = [solution[j] for j in JOINT_NAMES]
    rospy.loginfo("IK %s: %s", label, [round(a, 3) for a in angles])
    return angles
