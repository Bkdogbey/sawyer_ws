#!/usr/bin/env python3
"""
Vision Pick-and-Place — Clear Table into Bin

Loops: detect colored objects on the table → pick one → drop on a bin/plate
marked with a black X → repeat until the table is clear.

Usage:
  python3 task_vision_pick_place.py --table-z 0.003 --color red --waypoints waypoints.json
  python3 task_vision_pick_place.py --table-z 0.003 --color red --waypoints waypoints.json --max 5
  python3 task_vision_pick_place.py --table-z 0.003 --color red --waypoints waypoints.json --dry-run --save-image
"""

import sys, os
sys.path.insert(0, os.path.dirname(__file__))

import rospy
import argparse
import json

import tf2_ros
from sensor_msgs.msg import CameraInfo
import intera_interface

from utils import init_robot, move_to
from vision_utils import (
    CAMERA_NAME, COLOR_RANGES, grab_frame,
    detect_table_roi, detect_object, detect_bin_marker,
    pixel_to_base_point, make_pose, ik_or_abort,
)

SCAN_POSE = [0.00, -1.18, 0.00, 2.18, 0.00, 0.57, 3.32]

PRE_GRASP_OFFSET = 0.10
GRASP_OFFSET     = 0.03
LIFT_OFFSET      = 0.15
PLACE_OFFSET     = 0.10
MOVE_SPEED       = 0.15
MAX_CONSECUTIVE_MISSES = 2


def main():
    parser = argparse.ArgumentParser(
        description='Vision pick-and-place: clear table into bin')
    parser.add_argument('--table-z',    type=float, required=True,
                        help='Table surface z in robot base frame (metres)')
    parser.add_argument('--color',      type=str,   required=True,
                        choices=list(COLOR_RANGES.keys()),
                        help='Object color to pick')
    parser.add_argument('--waypoints',  type=str,   default=None,
                        help='waypoints.json — uses HOME as scan pose')
    parser.add_argument('--camera-frame', type=str, default='head_camera')
    parser.add_argument('--max',        type=int,   default=10,
                        help='Max objects to pick (default: 10)')
    parser.add_argument('--dry-run',    action='store_true',
                        help='Detect and log, no motion after scan pose')
    parser.add_argument('--save-image', action='store_true',
                        help='Save annotated images each cycle')
    args = parser.parse_args(rospy.myargv()[1:])

    TABLE_Z = args.table_z

    scan_pose = SCAN_POSE
    if args.waypoints:
        with open(args.waypoints) as f:
            wpts = json.load(f)
        if 'HOME' in wpts:
            scan_pose = wpts['HOME']
            rospy.loginfo("Using HOME from %s as scan pose.", args.waypoints)

    rs, limb, gripper = init_robot('task_vision_pick_place', speed=MOVE_SPEED)
    if gripper is None:
        rospy.logerr("Gripper required for pick-and-place but not available.")
        return

    tf_buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(tf_buf)
    try:
        tf_transform = tf_buf.lookup_transform(
            'base', args.camera_frame, rospy.Time(0), rospy.Duration(5.0))
    except Exception as e:
        rospy.logerr("TF lookup failed: %s", e)
        return

    cam_info_topic = '/io/internal_camera/%s/camera_info' % CAMERA_NAME
    cam_info = rospy.wait_for_message(cam_info_topic, CameraInfo, timeout=10.0)
    rospy.loginfo("Camera: %dx%d", cam_info.width, cam_info.height)

    cameras = intera_interface.Cameras()
    if not cameras.verify_camera_exists(CAMERA_NAME):
        rospy.logerr("Camera '%s' not found.", CAMERA_NAME)
        return
    cameras.start_streaming(CAMERA_NAME)

    picked = 0
    misses = 0

    while picked < args.max and not rospy.is_shutdown():
        rospy.loginfo("=== Cycle %d ===", picked + 1)

        # --- Scan ---
        rospy.loginfo("Moving to scan pose...")
        move_to(limb, scan_pose, speed=MOVE_SPEED)
        rospy.sleep(0.5)
        frame = grab_frame(cameras, n_settle=8)
        table_mask = detect_table_roi(frame, save_image=args.save_image)

        # --- Detect object ---
        obj_result = detect_object(frame, color=args.color,
                                   save_image=args.save_image,
                                   table_mask=table_mask)
        if obj_result is None:
            misses += 1
            if misses >= MAX_CONSECUTIVE_MISSES:
                rospy.loginfo("No objects found after %d scans. Table clear!",
                              misses)
                break
            rospy.loginfo("No object found (miss %d/%d), rescanning...",
                          misses, MAX_CONSECUTIVE_MISSES)
            continue
        misses = 0
        cx_obj, cy_obj = obj_result

        # --- Detect bin marker ---
        bin_result = detect_bin_marker(frame, save_image=args.save_image,
                                       table_mask=table_mask)
        if bin_result is None:
            rospy.logerr("Cannot find bin marker (black X). "
                         "Place a plate with a black X on the table.")
            break
        cx_bin, cy_bin = bin_result

        # --- Back-project to 3D ---
        P_obj = pixel_to_base_point(cx_obj, cy_obj, cam_info, tf_transform,
                                    TABLE_Z)
        P_bin = pixel_to_base_point(cx_bin, cy_bin, cam_info, tf_transform,
                                    TABLE_Z)
        if P_obj is None or P_bin is None:
            rospy.logerr("Back-projection failed.")
            break

        rospy.loginfo("Object: x=%.3f y=%.3f  Bin: x=%.3f y=%.3f",
                      P_obj[0], P_obj[1], P_bin[0], P_bin[1])

        if args.dry_run:
            print("[dry-run] Object at (%.3f, %.3f, %.3f)" % tuple(P_obj))
            print("[dry-run] Bin at    (%.3f, %.3f, %.3f)" % tuple(P_bin))
            picked += 1
            continue

        # --- IK: pick ---
        ik_pre   = ik_or_abort(limb, make_pose(P_obj[0], P_obj[1],
                               TABLE_Z + PRE_GRASP_OFFSET), 'pre-grasp')
        ik_grasp = ik_or_abort(limb, make_pose(P_obj[0], P_obj[1],
                               TABLE_Z + GRASP_OFFSET), 'grasp')
        ik_lift  = ik_or_abort(limb, make_pose(P_obj[0], P_obj[1],
                               TABLE_Z + LIFT_OFFSET), 'lift')
        if ik_pre is None or ik_grasp is None or ik_lift is None:
            rospy.logwarn("Object out of reach — skipping.")
            picked += 1
            continue

        # --- IK: place ---
        ik_pre_place = ik_or_abort(limb, make_pose(P_bin[0], P_bin[1],
                                   TABLE_Z + LIFT_OFFSET), 'pre-place')
        ik_place     = ik_or_abort(limb, make_pose(P_bin[0], P_bin[1],
                                   TABLE_Z + PLACE_OFFSET), 'place')
        if ik_pre_place is None or ik_place is None:
            rospy.logwarn("Bin out of reach — aborting.")
            break

        # --- Pick sequence ---
        rospy.loginfo("Picking object %d...", picked + 1)
        move_to(limb, ik_pre, speed=MOVE_SPEED)
        gripper.open()
        rospy.sleep(0.3)
        move_to(limb, ik_grasp, speed=0.08)
        gripper.close()
        rospy.sleep(0.8)
        if not gripper.is_gripping():
            rospy.logwarn("No grip contact — object may have been missed.")
        move_to(limb, ik_lift, speed=MOVE_SPEED)

        # --- Place sequence ---
        rospy.loginfo("Placing in bin...")
        move_to(limb, ik_pre_place, speed=MOVE_SPEED)
        move_to(limb, ik_place, speed=0.10)
        gripper.open()
        rospy.sleep(0.3)
        move_to(limb, ik_pre_place, speed=MOVE_SPEED)

        picked += 1
        rospy.loginfo("Placed object %d.", picked)

    rospy.loginfo("Done. Picked %d objects.", picked)
    move_to(limb, scan_pose, speed=MOVE_SPEED)


if __name__ == '__main__':
    main()
