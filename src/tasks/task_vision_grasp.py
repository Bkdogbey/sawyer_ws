#!/usr/bin/env python3
"""
Vision-Guided Grasp
Detects a colored object on the table using the head camera (HSV color filtering),
back-projects to 3D using camera intrinsics + TF, then grips it.

Usage:
  python3 task_vision_grasp.py --table-z 0.003 --color red --waypoints waypoints.json --dry-run --save-image
  python3 task_vision_grasp.py --table-z 0.003 --color red --waypoints waypoints.json
"""

import sys, os
sys.path.insert(0, os.path.dirname(__file__))

import rospy
import argparse
import json

import tf2_ros
from sensor_msgs.msg import CameraInfo
import intera_interface

from utils import init_robot, move_to, JOINT_NAMES
from vision_utils import (
    CAMERA_NAME, COLOR_RANGES, grab_frame,
    detect_table_roi, detect_object,
    pixel_to_base_point, make_pose, ik_or_abort,
)

SCAN_POSE = [0.00, -1.18, 0.00, 2.18, 0.00, 0.57, 3.32]

PRE_GRASP_OFFSET = 0.10
GRASP_OFFSET     = 0.03
LIFT_OFFSET      = 0.15
MOVE_SPEED       = 0.15


def main():
    parser = argparse.ArgumentParser(description='Vision-guided grasp')
    parser.add_argument('--table-z',      type=float, required=True,
                        help='Table surface z in robot base frame (metres)')
    parser.add_argument('--color',        type=str,   default=None,
                        choices=list(COLOR_RANGES.keys()),
                        help='Object color for HSV detection (recommended)')
    parser.add_argument('--camera-frame', type=str,   default='head_camera',
                        help='TF frame of head camera (default: head_camera)')
    parser.add_argument('--waypoints',    type=str,   default=None,
                        help='waypoints.json — uses HOME as scan pose (recommended)')
    parser.add_argument('--invert',       action='store_true',
                        help='Intensity mode: light object on dark table')
    parser.add_argument('--dry-run',      action='store_true',
                        help='Detect and print 3D pose, do not grasp')
    parser.add_argument('--save-image',   action='store_true',
                        help='Save annotated detection image to detect.png')
    args = parser.parse_args(rospy.myargv()[1:])

    TABLE_Z = args.table_z

    scan_pose = SCAN_POSE
    if args.waypoints:
        with open(args.waypoints) as f:
            wpts = json.load(f)
        if 'HOME' in wpts:
            scan_pose = wpts['HOME']
            rospy.loginfo("Using HOME from %s as scan pose.", args.waypoints)

    rs, limb, gripper = init_robot('task_vision_grasp', speed=MOVE_SPEED)
    if gripper is None:
        rospy.logwarn("No gripper available — grasp step will be skipped.")

    tf_buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(tf_buf)
    rospy.loginfo("Waiting for TF transform base ← %s ...", args.camera_frame)
    try:
        tf_transform = tf_buf.lookup_transform(
            'base', args.camera_frame, rospy.Time(0), rospy.Duration(5.0))
        rospy.loginfo("TF transform found.")
    except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException) as e:
        rospy.logerr("TF lookup failed: %s", e)
        return

    cam_info_topic = '/io/internal_camera/%s/camera_info' % CAMERA_NAME
    cam_info = rospy.wait_for_message(cam_info_topic, CameraInfo, timeout=10.0)
    rospy.loginfo("Camera info received: %dx%d", cam_info.width, cam_info.height)

    rospy.loginfo("Moving to scan pose...")
    move_to(limb, scan_pose, speed=MOVE_SPEED)

    cameras = intera_interface.Cameras()
    if not cameras.verify_camera_exists(CAMERA_NAME):
        rospy.logerr("Camera '%s' not found.", CAMERA_NAME)
        return
    cameras.start_streaming(CAMERA_NAME)
    frame = grab_frame(cameras)
    table_mask = detect_table_roi(frame, save_image=args.save_image)

    result = detect_object(frame, color=args.color, invert=args.invert,
                           save_image=args.save_image, table_mask=table_mask)
    if result is None:
        rospy.logerr("No object detected. Use --color and --save-image to debug.")
        return
    cx, cy = result

    P_base = pixel_to_base_point(cx, cy, cam_info, tf_transform, TABLE_Z)
    if P_base is None:
        return
    rospy.loginfo("Object in base frame: x=%.3f  y=%.3f  z=%.3f", *P_base)

    if args.dry_run:
        print("\n[dry-run] Detected object at base frame: (%.3f, %.3f, %.3f)" % tuple(P_base))
        return

    ik_pre   = ik_or_abort(limb, make_pose(P_base[0], P_base[1], TABLE_Z + PRE_GRASP_OFFSET), 'pre-grasp')
    ik_grasp = ik_or_abort(limb, make_pose(P_base[0], P_base[1], TABLE_Z + GRASP_OFFSET), 'grasp')
    ik_lift  = ik_or_abort(limb, make_pose(P_base[0], P_base[1], TABLE_Z + LIFT_OFFSET), 'lift')
    if ik_pre is None or ik_grasp is None or ik_lift is None:
        return

    rospy.loginfo("1. Moving to pre-grasp...")
    move_to(limb, ik_pre, speed=MOVE_SPEED)
    if gripper:
        gripper.open()
        rospy.sleep(0.5)
    rospy.loginfo("2. Descending to grasp...")
    move_to(limb, ik_grasp, speed=0.08)
    if gripper:
        gripper.close()
        rospy.sleep(0.8)
        if gripper.is_gripping():
            rospy.loginfo("   Grip confirmed.")
        else:
            rospy.logwarn("   No grip contact detected.")
    rospy.loginfo("3. Lifting...")
    move_to(limb, ik_lift, speed=MOVE_SPEED)
    rospy.loginfo("4. Returning to scan pose.")
    move_to(limb, scan_pose, speed=MOVE_SPEED)
    rospy.loginfo("Done.")


if __name__ == '__main__':
    main()
