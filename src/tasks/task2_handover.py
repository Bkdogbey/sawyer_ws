#!/usr/bin/env python3
"""
Task 2 — Handover Pose Sequence
Cycles: NEUTRAL → HANDOVER_LEFT → NEUTRAL → HANDOVER_RIGHT → NEUTRAL
Uses simple blocking move_to() calls (no trajectory planner needed).
Prints per-joint mean and std after all runs — first variance estimate for the paper.

Usage:
  python3 task2_handover.py                        # single run
  python3 task2_handover.py --dry-run              # print waypoints, no motion
  python3 task2_handover.py --n 20 --record        # 20 runs, save to handover_runs.npz
"""

import sys, os
sys.path.insert(0, os.path.dirname(__file__))

import rospy
import argparse
import numpy as np
from utils import init_robot, move_to, record_state, save_run_data, JOINT_NAMES

# ---------------------------------------------------------------------------
# Waypoints — all angles in radians, order: right_j0 … right_j6
# ---------------------------------------------------------------------------
NEUTRAL        = [ 0.00, -1.18,  0.00,  2.18,  0.00,  0.57,  3.32]
HANDOVER_LEFT  = [-0.80, -0.40, -0.30,  1.50, -0.20,  0.90,  0.00]
HANDOVER_RIGHT = [ 0.80, -0.40,  0.30,  1.50,  0.20,  0.90,  0.00]

SEQUENCE = [
    ('NEUTRAL',        NEUTRAL),
    ('HANDOVER_LEFT',  HANDOVER_LEFT),
    ('NEUTRAL',        NEUTRAL),
    ('HANDOVER_RIGHT', HANDOVER_RIGHT),
    ('NEUTRAL',        NEUTRAL),
]

MOVE_SPEED = 0.2


def run_sequence(limb, dry_run=False):
    """Execute one pass of the handover sequence. Returns list of state records."""
    records = []
    for label, angles in SEQUENCE:
        if dry_run:
            print("  [dry-run] %s: %s" % (label, [round(a, 3) for a in angles]))
            continue
        rospy.loginfo("Moving to %s", label)
        move_to(limb, angles, speed=MOVE_SPEED)
        state = record_state(limb)
        records.append(state)
        rospy.loginfo("  joints: %s", [round(v, 4) for v in state['positions']])
    return records


def print_summary(all_records):
    all_positions = np.array([r['positions'] for r in all_records])
    print("\n--- Per-joint position summary (%d samples) ---" % len(all_records))
    print("%-12s  %8s  %8s" % ("joint", "mean", "std"))
    for i, name in enumerate(JOINT_NAMES):
        print("%-12s  %8.4f  %8.4f" % (name,
                                        all_positions[:, i].mean(),
                                        all_positions[:, i].std()))


def main():
    parser = argparse.ArgumentParser(description='Task 2 — Handover Pose Sequence')
    parser.add_argument('--n',       type=int,  default=1,     help='number of repetitions')
    parser.add_argument('--record',  action='store_true',       help='save run data to handover_runs.npz')
    parser.add_argument('--dry-run', action='store_true',       help='print waypoints and exit')
    args = parser.parse_args(rospy.myargv()[1:])

    if args.dry_run:
        print("Waypoint sequence (dry-run):")
        for label, angles in SEQUENCE:
            print("  %s: %s" % (label, [round(a, 3) for a in angles]))
        return

    rs, limb, gripper = init_robot('task2_handover')
    all_records = []

    for rep in range(args.n):
        rospy.loginfo("--- Run %d / %d ---", rep + 1, args.n)
        records = run_sequence(limb)
        all_records.extend(records)

    if all_records:
        print_summary(all_records)

    if args.record and all_records:
        save_run_data(all_records, 'handover_runs.npz')
        print("Saved to handover_runs.npz")


if __name__ == '__main__':
    main()
