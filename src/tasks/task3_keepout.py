#!/usr/bin/env python3
"""
Task 3 — Waypoint Sequence with Keep-Out Zone (Logging Only)
Replays W1 → W2 → W3 → W1 at 100 Hz, logging whether the EE enters a forbidden box.
Constraint is NOT enforced — open-loop violation rate is the paper's baseline.

Setup:
  Place a physical box (~20x20x20 cm) on the table and measure its position in the
  robot base frame. Update OBSTACLE_CENTER and OBSTACLE_HALF below before running.

  To find joint angles for W1/W2/W3, jog the arm manually:
    rosrun intera_examples joint_position_keyboard.py
  Then read angles with:
    python3 -c "import rospy,intera_interface; rospy.init_node('r'); \
                print(intera_interface.Limb('right').joint_angles())"
  Fill the results into W1_JOINTS, W2_JOINTS, W3_JOINTS below.

Usage:
  python3 task3_keepout.py --dry-run
  python3 task3_keepout.py --n 20 --record
"""

import sys, os
sys.path.insert(0, os.path.dirname(__file__))

import rospy
import argparse
import numpy as np
from utils import init_robot, move_to, record_state, save_run_data, angles_to_dict, JOINT_NAMES

# ---------------------------------------------------------------------------
# Obstacle — measure physically before running
# ---------------------------------------------------------------------------
OBSTACLE_CENTER = np.array([0.55, 0.10, 0.20])   # robot base frame (meters)
OBSTACLE_HALF   = np.array([0.10, 0.10, 0.10])   # half-extents (meters)

# ---------------------------------------------------------------------------
# Waypoints — fill in after jogging to each pose (see Setup above)
# ---------------------------------------------------------------------------
W1_JOINTS = [ 0.00, -0.60,  0.00,  1.50,  0.00,  0.90,  0.00]   # PLACEHOLDER
W2_JOINTS = [ 0.40, -0.80,  0.20,  1.20,  0.10,  0.70,  0.00]   # PLACEHOLDER
W3_JOINTS = [-0.40, -0.80, -0.20,  1.20, -0.10,  0.70,  0.00]   # PLACEHOLDER

WAYPOINT_SEQUENCE = [
    ('W1', W1_JOINTS),
    ('W2', W2_JOINTS),
    ('W3', W3_JOINTS),
    ('W1', W1_JOINTS),
]

MOVE_SPEED  = 0.15
MONITOR_HZ  = 100


def in_obstacle(ee_pos):
    """Returns True if EE is inside the obstacle box."""
    return bool(np.all(np.abs(ee_pos - OBSTACLE_CENTER) < OBSTACLE_HALF))


def monitor_move(limb, target_angles, records):
    """
    Non-blocking position command at 100 Hz while arm moves toward target.
    Returns violation count for this segment.
    """
    rate = rospy.Rate(MONITOR_HZ)
    cmd  = angles_to_dict(target_angles)
    violations = 0

    # Drive until within threshold or timeout (15 s)
    deadline = rospy.Time.now().to_sec() + 15.0
    while not rospy.is_shutdown() and rospy.Time.now().to_sec() < deadline:
        limb.set_joint_positions(cmd)
        state = record_state(limb)
        records.append(state)
        if in_obstacle(state['ee_position']):
            violations += 1
        # Stop looping when joints are close enough
        current = state['positions']
        if np.max(np.abs(current - np.array(target_angles))) < 0.05:
            break
        rate.sleep()

    rospy.sleep(0.3)
    return violations


def run_sequence(limb, dry_run=False):
    """
    Execute one pass of the waypoint sequence at 100 Hz.
    Returns (records list, total violation count).
    """
    records = []
    total_violations = 0

    # Move safely to start waypoint first (blocking, slow)
    rospy.loginfo("Moving to start waypoint W1 (slow, blocking)...")
    move_to(limb, W1_JOINTS, speed=0.1)

    for label, angles in WAYPOINT_SEQUENCE:
        if dry_run:
            print("  [dry-run] %s: %s" % (label, [round(a, 3) for a in angles]))
            continue
        rospy.loginfo("Segment → %s", label)
        violations = monitor_move(limb, angles, records)
        total_violations += violations
        if violations:
            rospy.logwarn("  %d obstacle violations in segment → %s", violations, label)

    return records, total_violations


def main():
    parser = argparse.ArgumentParser(description='Task 3 — Keep-Out Zone Logging')
    parser.add_argument('--n',       type=int,  default=1,     help='number of replays')
    parser.add_argument('--record',  action='store_true',       help='save data to task3_runs.npz')
    parser.add_argument('--dry-run', action='store_true',       help='print waypoints and exit')
    args = parser.parse_args(rospy.myargv()[1:])

    if args.dry_run:
        print("Waypoints (dry-run):")
        print("  Obstacle center: %s  half-extents: %s" % (OBSTACLE_CENTER, OBSTACLE_HALF))
        for label, angles in WAYPOINT_SEQUENCE:
            print("  %s: %s" % (label, [round(a, 3) for a in angles]))
        return

    rs, limb, _ = init_robot('task3_keepout')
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
        save_run_data(all_records, 'task3_runs.npz')
        print("Saved %d samples to task3_runs.npz" % len(all_records))


if __name__ == '__main__':
    main()
