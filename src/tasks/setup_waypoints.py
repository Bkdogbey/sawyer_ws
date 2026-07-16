#!/usr/bin/env python3
"""
setup_waypoints.py — Gravity-comp waypoint recorder for the pick-and-place demo.
Guide the arm to each pose and press Enter. Saves HOME, PICK, LIFT, PLACE to a
JSON file. The gripper is exercised at PICK (close) and PLACE (open) so you can
verify the grasp during recording.

The arm floats in zero-torque gravity comp. When you press Enter, the arm
briefly locks in place (spring hold) before recording the stabilized pose.

Usage:
  python3 setup_waypoints.py --out waypoints.json
Then:
  python3 task1_shelf_pick_place.py --waypoints waypoints.json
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
SPRING      = 20.0  # Nm/rad   — stiffness used during freeze-on-record
FREEZE_DAMP = 5.0   # Nm·s/rad — damping used only during freeze-on-record


def main():
    parser = argparse.ArgumentParser(description='Gravity-comp waypoint recorder')
    parser.add_argument('--out', type=str, default='waypoints.json',
                        help='output JSON file (default: waypoints.json)')
    args = parser.parse_args(rospy.myargv()[1:])

    rs, limb, gripper = init_robot('setup_waypoints')
    limb.set_command_timeout((1.0 / RATE_HZ) * MISSED_CMDS)

    if gripper is None:
        print("\n  *** WARNING: Gripper not available — close/open will NOT work. ***")
        print("  *** Check gripper connection and restart if needed.            ***\n")
    else:
        gripper.open()
        rospy.sleep(0.5)

    # Shared state between main thread and torque loop
    freeze_target = [None]  # list-wrapper so the thread sees mutations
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

    poses = [
        ('HOME',  'safe neutral pose above the table',   None),
        ('PICK',  'at object level, ready to grip',       'close'),
        ('LIFT',  'raised safe-transit height above PICK', None),
        ('PLACE', 'destination drop-off position',         'open'),
    ]

    print("\nGravity comp active — arm moves freely.")
    print("Guide it to each pose and press Enter. The arm locks briefly to record.\n")

    waypoints = {}
    for pose_name, hint, grip_action in poses:
        input("  Move arm to %s (%s), then press Enter... " % (pose_name, hint))

        # Freeze: capture rough position, engage spring hold, let it settle
        rough = limb.joint_angles()
        with lock:
            freeze_target[0] = rough
        rospy.sleep(0.5)

        # Record the stabilized position, clamped to URDF limits
        stable = limb.joint_angles()
        clamped = []
        for j in JOINT_NAMES:
            v = stable[j]
            lo, hi = JOINT_LIMITS[j]
            if lo is not None:
                v = max(lo, min(hi, v))
            clamped.append(v)
        waypoints[pose_name] = clamped
        print("  Recorded %s: %s" % (pose_name, [round(a, 3) for a in clamped]))

        # Exercise gripper at this waypoint
        if grip_action and gripper is not None:
            if grip_action == 'close':
                gripper.close()
                rospy.sleep(0.5)
                print("  Gripper closed.")
            elif grip_action == 'open':
                gripper.open()
                rospy.sleep(0.5)
                print("  Gripper opened.")
        elif grip_action and gripper is None:
            print("  [skipped gripper %s — gripper not available]" % grip_action)

        # Release freeze, resume damped gravity comp
        with lock:
            freeze_target[0] = None
        print()

    stop_event.set()
    t.join(timeout=1.0)
    limb.exit_control_mode()

    with open(args.out, 'w') as f:
        json.dump(waypoints, f, indent=2)

    print("Saved to %s" % args.out)
    print("Run: python3 task1_shelf_pick_place.py --waypoints %s" % args.out)


if __name__ == '__main__':
    main()
