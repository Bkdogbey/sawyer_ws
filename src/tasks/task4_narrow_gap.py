#!/usr/bin/env python3
"""
Task 4 — Narrow Gap Reach
Moves EE from HOME through a cardboard aperture to a goal pose, then returns.
Logs whether the EE collides with the frame (at gap x-depth but outside aperture).
Constraint is NOT enforced — open-loop violation rate is the paper's baseline.

Setup:
  1. Build a cardboard frame with a rectangular aperture (~15 cm wide x 20 cm tall).
  2. Mount it on a stand between the robot and the goal pose.
  3. Measure the gap center in the robot base frame (meters) and update GAP_CENTER.
  4. Jog the arm to APPROACH, THROUGH, and GOAL poses:
       rosrun intera_examples joint_position_keyboard.py
     Then read angles:
       python3 -c "import rospy,intera_interface; rospy.init_node('r'); \
                   print(intera_interface.Limb('right').joint_angles())"
  5. Fill in APPROACH_JOINTS, THROUGH_JOINTS, GOAL_JOINTS below.

Usage:
  python3 task4_narrow_gap.py --dry-run
  python3 task4_narrow_gap.py --n 20 --record
"""

import sys, os
sys.path.insert(0, os.path.dirname(__file__))

import rospy
import argparse
import numpy as np
from utils import init_robot, move_to, record_state, save_run_data, angles_to_dict, JOINT_NAMES

# ---------------------------------------------------------------------------
# Gap geometry — measure physically before running
# ---------------------------------------------------------------------------
GAP_CENTER = np.array([0.60, 0.00, 0.35])   # robot base frame (meters)
GAP_WIDTH  = 0.15                             # aperture width (meters)
GAP_HEIGHT = 0.20                             # aperture height (meters)
GAP_DEPTH_TOL = 0.05                          # x-depth tolerance to check violation (meters)

# ---------------------------------------------------------------------------
# Waypoints — fill in after jogging to each pose (see Setup above)
# ---------------------------------------------------------------------------
HOME_JOINTS     = [ 0.00, -1.18,  0.00,  2.18,  0.00,  0.57,  3.32]
APPROACH_JOINTS = [ 0.00, -0.80,  0.00,  1.40,  0.00,  0.90,  0.00]   # PLACEHOLDER
THROUGH_JOINTS  = [ 0.00, -0.90,  0.00,  1.20,  0.00,  0.80,  0.00]   # PLACEHOLDER
GOAL_JOINTS     = [ 0.00, -1.00,  0.00,  1.00,  0.00,  0.70,  0.00]   # PLACEHOLDER

# Forward: HOME → APPROACH → THROUGH → GOAL
# Return:  GOAL → THROUGH → APPROACH → HOME
SEQUENCE_FWD = [
    ('HOME',     HOME_JOINTS),
    ('APPROACH', APPROACH_JOINTS),
    ('THROUGH',  THROUGH_JOINTS),
    ('GOAL',     GOAL_JOINTS),
]
SEQUENCE_RTN = [
    ('THROUGH',  THROUGH_JOINTS),
    ('APPROACH', APPROACH_JOINTS),
    ('HOME',     HOME_JOINTS),
]

MOVE_SPEED = 0.15
MONITOR_HZ = 100


def in_gap(ee_pos):
    """Returns True if EE is within the aperture extents (y and z)."""
    return (abs(ee_pos[1] - GAP_CENTER[1]) < GAP_WIDTH  / 2 and
            abs(ee_pos[2] - GAP_CENTER[2]) < GAP_HEIGHT / 2)


def gap_violation(ee_pos):
    """
    Returns True if EE is at gap x-depth but outside the aperture.
    This represents a collision with the frame.
    """
    at_gap_depth = abs(ee_pos[0] - GAP_CENTER[0]) < GAP_DEPTH_TOL
    return at_gap_depth and not in_gap(ee_pos)


def monitor_move(limb, target_angles, records):
    """
    Command target at 100 Hz and log gap violations during the move.
    Returns violation count for this segment.
    """
    rate = rospy.Rate(MONITOR_HZ)
    cmd  = angles_to_dict(target_angles)
    violations = 0
    deadline = rospy.Time.now().to_sec() + 15.0

    while not rospy.is_shutdown() and rospy.Time.now().to_sec() < deadline:
        limb.set_joint_positions(cmd)
        state = record_state(limb)
        records.append(state)
        if gap_violation(state['ee_position']):
            violations += 1
        if np.max(np.abs(state['positions'] - np.array(target_angles))) < 0.05:
            break
        rate.sleep()

    rospy.sleep(0.3)
    return violations


def run_sequence(limb, dry_run=False):
    """
    Execute forward + return sequence. Returns (records, total violation count).
    """
    records = []
    total_violations = 0

    full_sequence = SEQUENCE_FWD + SEQUENCE_RTN

    # Move to home first (blocking, slow)
    rospy.loginfo("Moving to HOME (slow, blocking)...")
    move_to(limb, HOME_JOINTS, speed=0.1)

    for label, angles in full_sequence:
        if dry_run:
            print("  [dry-run] %s: %s" % (label, [round(a, 3) for a in angles]))
            continue
        rospy.loginfo("Segment → %s", label)
        violations = monitor_move(limb, angles, records)
        total_violations += violations
        if violations:
            rospy.logwarn("  %d gap violations in segment → %s", violations, label)

    return records, total_violations


def main():
    parser = argparse.ArgumentParser(description='Task 4 — Narrow Gap Reach')
    parser.add_argument('--n',       type=int,  default=1,     help='number of replays')
    parser.add_argument('--record',  action='store_true',       help='save data to task4_runs.npz')
    parser.add_argument('--dry-run', action='store_true',       help='print waypoints and exit')
    args = parser.parse_args(rospy.myargv()[1:])

    if args.dry_run:
        print("Waypoints (dry-run):")
        print("  Gap center: %s  width: %.3f m  height: %.3f m" % (GAP_CENTER, GAP_WIDTH, GAP_HEIGHT))
        for label, angles in SEQUENCE_FWD + SEQUENCE_RTN:
            print("  %s: %s" % (label, [round(a, 3) for a in angles]))
        return

    rs, limb, _ = init_robot('task4_narrow_gap')
    all_records = []
    violation_counts = []

    for rep in range(args.n):
        rospy.loginfo("--- Run %d / %d ---", rep + 1, args.n)
        records, violations = run_sequence(limb)
        total_steps = max(len(records), 1)
        p_viol = violations / total_steps
        print("Run %d: %d violations  (P_violation = %.3f)" % (rep + 1, violations, p_viol))
        all_records.extend(records)
        violation_counts.append(p_viol)

    if violation_counts:
        print("\nMean P_violation (open-loop): %.3f" % np.mean(violation_counts))

    if args.record and all_records:
        save_run_data(all_records, 'task4_runs.npz')
        print("Saved %d samples to task4_runs.npz" % len(all_records))


if __name__ == '__main__':
    main()
