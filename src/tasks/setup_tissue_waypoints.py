#!/usr/bin/env python3
"""
setup_tissue_waypoints.py — Record waypoints for tissue pick-and-place.
Records HOME, TRAY, LIFT, and multiple PICK positions via gravity comp.
The gripper is exercised at each waypoint to verify grasp/release.

Usage:
  python3 setup_tissue_waypoints.py --out tissue_waypoints.json
Then:
  python3 task_tissue_pick_place.py --waypoints tissue_waypoints.json
"""

import sys, os
sys.path.insert(0, os.path.dirname(__file__))

import rospy
import argparse
import json
import threading
from utils import init_robot, JOINT_NAMES, JOINT_LIMITS

RATE_HZ     = 100
MISSED_CMDS = 20
SPRING      = 20.0
FREEZE_DAMP = 5.0


def record_pose(limb, lock, freeze_target, pose_name):
    """Freeze arm, record stabilized + clamped position."""
    rough = limb.joint_angles()
    with lock:
        freeze_target[0] = rough
    rospy.sleep(0.5)

    stable = limb.joint_angles()
    clamped = []
    for j in JOINT_NAMES:
        v = stable[j]
        lo, hi = JOINT_LIMITS[j]
        if lo is not None:
            v = max(lo, min(hi, v))
        clamped.append(v)

    print("  Recorded %s: %s" % (pose_name, [round(a, 3) for a in clamped]))

    with lock:
        freeze_target[0] = None
    return clamped


def main():
    parser = argparse.ArgumentParser(
        description='Record tissue pick-and-place waypoints')
    parser.add_argument('--out', type=str, default='tissue_waypoints.json',
                        help='output JSON file (default: tissue_waypoints.json)')
    args = parser.parse_args(rospy.myargv()[1:])

    rs, limb, gripper = init_robot('setup_tissue_waypoints')
    limb.set_command_timeout((1.0 / RATE_HZ) * MISSED_CMDS)

    if gripper is None:
        print("\n  *** WARNING: Gripper not available ***\n")
    else:
        gripper.open()
        rospy.sleep(0.5)

    freeze_target = [None]
    lock = threading.Lock()
    stop_event = threading.Event()
    zero_torques = dict(zip(JOINT_NAMES, [0.0] * 7))

    def torque_loop():
        rate = rospy.Rate(RATE_HZ)
        while not stop_event.is_set() and not rospy.is_shutdown():
            with lock:
                target = freeze_target[0]
            if target is not None:
                cur_pos = limb.joint_angles()
                cur_vel = limb.joint_velocities()
                cmd = {}
                for j in JOINT_NAMES:
                    cmd[j] = SPRING * (target[j] - cur_pos[j]) - FREEZE_DAMP * cur_vel[j]
                limb.set_joint_torques(cmd)
            else:
                limb.set_joint_torques(zero_torques)
            rate.sleep()

    t = threading.Thread(target=torque_loop, daemon=True)
    t.start()

    print("\nGravity comp active — arm moves freely.")
    print("Guide it to each pose and press Enter. The arm locks briefly to record.\n")

    waypoints = {}

    # --- Fixed waypoints ---
    input("  Move arm to HOME (safe neutral above table), then press Enter... ")
    waypoints['HOME'] = record_pose(limb, lock, freeze_target, 'HOME')
    print()

    input("  Move arm above the TRAY (drop location), then press Enter... ")
    waypoints['TRAY'] = record_pose(limb, lock, freeze_target, 'TRAY')
    if gripper:
        gripper.open()
        rospy.sleep(0.3)
        print("  Gripper opened (drop test).")
    print()

    input("  Move arm to LIFT height (safe transit above table), then press Enter... ")
    waypoints['LIFT'] = record_pose(limb, lock, freeze_target, 'LIFT')
    print()

    # --- Variable number of PICK positions ---
    picks = []
    print("Now record tissue PICK positions. Press Enter at each tissue.")
    print("When done, type 'done' and press Enter.\n")

    while not rospy.is_shutdown():
        n = len(picks) + 1
        resp = input("  Move arm to TISSUE %d (or type 'done'): " % n)
        if resp.strip().lower() == 'done':
            break
        picks.append(record_pose(limb, lock, freeze_target, 'PICK_%d' % n))
        if gripper:
            gripper.close()
            rospy.sleep(0.3)
            print("  Gripper closed (grasp test).")
            gripper.open()
            rospy.sleep(0.3)
        print()

    waypoints['PICKS'] = picks

    stop_event.set()
    t.join(timeout=1.0)
    limb.exit_control_mode()

    with open(args.out, 'w') as f:
        json.dump(waypoints, f, indent=2)

    print("\nSaved %d pick positions + HOME/TRAY/LIFT to %s" % (len(picks), args.out))
    print("Run: python3 task_tissue_pick_place.py --waypoints %s" % args.out)


if __name__ == '__main__':
    main()
