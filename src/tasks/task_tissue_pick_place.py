#!/usr/bin/env python3
"""
Task: Tissue Pick-and-Place
Picks tissues and drops them in a tray. Two modes:
  Waypoint mode (default): uses pre-recorded PICK positions
  Vision mode (--vision):  uses head camera to find tissues by color

Usage:
  python3 task_tissue_pick_place.py --waypoints tissue_waypoints.json
  python3 task_tissue_pick_place.py --waypoints tissue_waypoints.json --vision --color orange
  python3 task_tissue_pick_place.py --waypoints tissue_waypoints.json --dry-run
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

WPT_SPEED        = 0.2
PRE_GRASP_OFFSET  = 0.10
GRASP_OFFSET      = 0.03
LIFT_OFFSET       = 0.15


def grip_tissue(gripper):
    """Close gripper and wait for grip."""
    gripper.close()
    rospy.sleep(1.0)
    if gripper.is_gripping():
        rospy.loginfo("  Grip confirmed.")
    else:
        rospy.logwarn("  Weak/no grip — tissue may be too thin.")


def main():
    parser = argparse.ArgumentParser(
        description='Tissue pick-and-place (waypoint or vision mode)')
    parser.add_argument('--waypoints', type=str, required=True,
                        help='JSON from setup_tissue_waypoints.py (HOME/TRAY/LIFT required)')
    parser.add_argument('--vision', action='store_true',
                        help='Use camera to find tissues instead of recorded PICKs')
    parser.add_argument('--color', type=str, default='orange',
                        choices=list(COLOR_RANGES.keys()),
                        help='Tissue color for vision mode (default: orange)')
    parser.add_argument('--camera-frame', type=str, default='head_camera')
    parser.add_argument('--table-z', type=float, default=0.003,
                        help='Table surface z in base frame (default: 0.003)')
    parser.add_argument('--max', type=int, default=10,
                        help='Max tissues to pick in vision mode (default: 10)')
    parser.add_argument('--n', type=int, default=1,
                        help='Repetitions in waypoint mode (default: 1)')
    parser.add_argument('--speed', type=float, default=WPT_SPEED)
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--save-image', action='store_true')
    args = parser.parse_args(rospy.myargv()[1:])

    with open(args.waypoints) as f:
        wpts = json.load(f)

    home = wpts['HOME']
    tray = wpts['TRAY']
    lift = wpts['LIFT']

    if args.vision:
        _run_vision_mode(args, home, tray, lift)
    else:
        picks = wpts.get('PICKS', [])
        if not picks:
            print("No PICK positions recorded. Re-run setup_tissue_waypoints.py.")
            return
        _run_waypoint_mode(args, home, tray, lift, picks)


def _run_waypoint_mode(args, home, tray, lift, picks):
    """Pick from pre-recorded positions."""
    sequence = [('HOME', home, None)]
    for i, pick in enumerate(picks):
        sequence.append(('PICK_%d' % (i + 1), pick, 'close'))
        sequence.append(('LIFT', lift, None))
        sequence.append(('TRAY', tray, 'open'))
        sequence.append(('LIFT', lift, None))
    sequence.append(('HOME', home, None))

    if args.dry_run:
        print("Waypoint sequence (%d tissues, %d steps):" % (
            len(picks), len(sequence)))
        for label, angles, grip in sequence:
            action = '  gripper=%s' % grip if grip else ''
            print("  %s: %s%s" % (label, [round(a, 3) for a in angles], action))
        return

    rs, limb, gripper = init_robot('task_tissue_pick_place', speed=args.speed)
    if gripper is None:
        rospy.logwarn("No gripper — picks will be skipped.")

    for rep in range(args.n):
        rospy.loginfo("=== Run %d / %d (%d tissues) ===",
                      rep + 1, args.n, len(picks))
        for label, angles, grip_action in sequence:
            rospy.loginfo("Moving to %s", label)
            move_to(limb, angles, speed=args.speed)
            if grip_action == 'close' and gripper is not None:
                grip_tissue(gripper)
            elif grip_action == 'open' and gripper is not None:
                gripper.open()
                rospy.sleep(0.3)

    rospy.loginfo("Done. Placed %d tissues x %d reps.", len(picks), args.n)


def _run_vision_mode(args, home, tray, lift):
    """Detect tissues with camera, pick using IK, drop at recorded TRAY."""
    rs, limb, gripper = init_robot('task_tissue_pick_place', speed=args.speed)
    if gripper is None:
        rospy.logerr("Gripper required.")
        return

    tf_buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(tf_buf)
    try:
        tf_transform = tf_buf.lookup_transform(
            'base', args.camera_frame, rospy.Time(0), rospy.Duration(5.0))
    except Exception as e:
        rospy.logerr("TF lookup failed: %s", e)
        return

    cam_info = rospy.wait_for_message(
        '/io/internal_camera/%s/camera_info' % CAMERA_NAME, CameraInfo, timeout=10.0)

    cameras = intera_interface.Cameras()
    cameras.start_streaming(CAMERA_NAME)

    picked = 0
    misses = 0

    while picked < args.max and not rospy.is_shutdown():
        rospy.loginfo("=== Vision cycle %d ===", picked + 1)

        # Scan
        move_to(limb, home, speed=args.speed)
        rospy.sleep(0.5)
        frame = grab_frame(cameras, n_settle=8)
        table_mask = detect_table_roi(frame, save_image=args.save_image)

        # Detect tissue
        result = detect_object(frame, color=args.color,
                               save_image=args.save_image, table_mask=table_mask)
        if result is None:
            misses += 1
            if misses >= 2:
                rospy.loginfo("No tissues found after %d scans. Table clear!", misses)
                break
            continue
        misses = 0
        cx, cy = result

        P = pixel_to_base_point(cx, cy, cam_info, tf_transform, args.table_z)
        if P is None:
            rospy.logerr("Back-projection failed.")
            break
        rospy.loginfo("Tissue at: x=%.3f y=%.3f", P[0], P[1])

        if args.dry_run:
            print("[dry-run] Tissue at (%.3f, %.3f, %.3f)" % tuple(P))
            picked += 1
            continue

        # IK for pick
        ik_pre = ik_or_abort(limb, make_pose(
            P[0], P[1], args.table_z + PRE_GRASP_OFFSET), 'pre-grasp')
        ik_grasp = ik_or_abort(limb, make_pose(
            P[0], P[1], args.table_z + GRASP_OFFSET), 'grasp')
        if ik_pre is None or ik_grasp is None:
            rospy.logwarn("Tissue out of reach — skipping.")
            picked += 1
            continue

        # Pick
        move_to(limb, ik_pre, speed=args.speed)
        gripper.open()
        rospy.sleep(0.3)
        move_to(limb, ik_grasp, speed=0.08)
        grip_tissue(gripper)

        # Lift using recorded LIFT waypoint
        move_to(limb, lift, speed=args.speed)

        # Place at recorded TRAY
        move_to(limb, tray, speed=args.speed)
        gripper.open()
        rospy.sleep(0.3)

        # Return to LIFT
        move_to(limb, lift, speed=args.speed)
        picked += 1
        rospy.loginfo("Placed tissue %d.", picked)

    move_to(limb, home, speed=args.speed)
    rospy.loginfo("Done. Picked %d tissues.", picked)


if __name__ == '__main__':
    main()
