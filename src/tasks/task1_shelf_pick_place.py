#!/usr/bin/env python3
"""
Task 1 — Shelf Pick and Place
Default: HOME → LOW_SHELF → TRANSIT → HIGH_SHELF → TRANSIT → HOME
With --waypoints: HOME → PICK (close) → LIFT → PLACE (open) → HOME

Usage:
  python3 task1_shelf_pick_place.py                            # single run (hardcoded waypoints)
  python3 task1_shelf_pick_place.py --waypoints waypoints.json # use recorded poses
  python3 task1_shelf_pick_place.py --dry-run                  # print waypoints, no motion
  python3 task1_shelf_pick_place.py --record                   # save to shelf_run_001.npz
  python3 task1_shelf_pick_place.py --n 10 --record
"""

import sys, os
sys.path.insert(0, os.path.dirname(__file__))

import rospy
import argparse
import json
import numpy as np
from utils import init_robot, move_to, record_state, save_run_data, check_limits, JOINT_NAMES

# ---------------------------------------------------------------------------
# Waypoints — all angles in radians, order: right_j0 … right_j6
# ---------------------------------------------------------------------------
HOME       = [0.00, -1.18,  0.00,  2.18,  0.00,  0.57,  3.32]
LOW_SHELF  = [0.35,  0.10, -0.50,  1.20,  0.10,  1.80,  0.00]
TRANSIT    = [0.20, -0.60, -0.20,  1.60,  0.05,  1.00,  0.00]
HIGH_SHELF = [0.20, -1.60,  0.10,  0.60, -0.10,  0.40,  0.00]

# (label, joint_angles, gripper_action)  gripper_action: 'open' | 'close' | None
SEQUENCE = [
    ('HOME',        HOME,       None),
    ('LOW_SHELF',   LOW_SHELF,  'close'),
    ('TRANSIT',     TRANSIT,    None),
    ('HIGH_SHELF',  HIGH_SHELF, 'open'),
    ('TRANSIT',     TRANSIT,    None),
    ('HOME',        HOME,       None),
]

WPT_SPEED = 0.2


def run_sequence(limb, gripper, sequence=None, dry_run=False):
    """Execute the waypoint sequence. Returns list of state records."""
    if sequence is None:
        sequence = SEQUENCE
    records = []
    for label, angles, gripper_action in sequence:
        check_limits(angles)
        if dry_run:
            print("  [dry-run] %s: %s" % (label, [round(a, 3) for a in angles]))
            continue

        rospy.loginfo("Moving to %s", label)
        move_to(limb, angles, speed=WPT_SPEED)

        if gripper_action == 'close' and gripper is not None:
            gripper.close()
            rospy.sleep(0.5)
        elif gripper_action == 'open' and gripper is not None:
            gripper.open()
            rospy.sleep(0.5)

        records.append(record_state(limb))
        rospy.loginfo("  EE: %s", records[-1]['ee_position'])

    return records


def next_run_path(base='shelf_run'):
    """Return the next available shelf_run_NNN.npz filename."""
    i = 1
    while os.path.exists('%s_%03d.npz' % (base, i)):
        i += 1
    return '%s_%03d.npz' % (base, i)


def main():
    parser = argparse.ArgumentParser(description='Task 1 — Shelf Pick and Place')
    parser.add_argument('--n',         type=int,  default=1,   help='number of repetitions')
    parser.add_argument('--record',    action='store_true',     help='save run data to .npz')
    parser.add_argument('--dry-run',   action='store_true',     help='print waypoints and exit')
    parser.add_argument('--waypoints', type=str,  default=None,
                        help='JSON file from setup_waypoints.py (HOME/PICK/LIFT/PLACE)')
    args = parser.parse_args(rospy.myargv()[1:])

    # Build sequence from loaded waypoints or fall back to hardcoded
    if args.waypoints:
        with open(args.waypoints) as f:
            wpts = json.load(f)
        lift_key = ('LIFT' if 'LIFT' in wpts
                    else 'PICK_ABOVE' if 'PICK_ABOVE' in wpts
                    else None)
        if lift_key:
            sequence = [
                ('HOME',  wpts['HOME'],     None),
                ('PICK',  wpts['PICK'],     'close'),
                ('LIFT',  wpts[lift_key],   None),
                ('PLACE', wpts['PLACE'],    'open'),
                ('HOME',  wpts['HOME'],     None),
            ]
        else:
            rospy.logwarn("waypoints.json missing LIFT — using flat sequence "
                          "(no lift). Re-run setup_waypoints.py.")
            sequence = [
                ('HOME',  wpts['HOME'],  None),
                ('PICK',  wpts['PICK'],  'close'),
                ('PLACE', wpts['PLACE'], 'open'),
                ('HOME',  wpts['HOME'],  None),
            ]
    else:
        sequence = SEQUENCE

    if args.dry_run:
        print("Waypoint sequence (dry-run):")
        for label, angles, gripper_action in sequence:
            action_str = '  gripper=%s' % gripper_action if gripper_action else ''
            print("  %s: %s%s" % (label, [round(a, 3) for a in angles], action_str))
        return

    rs, limb, gripper = init_robot('task1_shelf_pick_place')
    all_records = []

    for rep in range(args.n):
        rospy.loginfo("--- Run %d / %d ---", rep + 1, args.n)
        records = run_sequence(limb, gripper, sequence=sequence)
        all_records.extend(records)

    if args.record and all_records:
        path = next_run_path()
        save_run_data(all_records, path)
        print("Saved %d waypoint snapshots to %s" % (len(all_records), path))


if __name__ == '__main__':
    main()
