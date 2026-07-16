#!/usr/bin/env python3
"""
Task 5 — Gravity Compensation + Kinesthetic Recording
Holds the arm in zero-torque (gravity comp) mode so you can guide it by hand.
Records joint state at 100 Hz. Press Ctrl+C to stop and save.

Output .npz feeds directly into Task 6 (replay) and the covariance steering pipeline.
The per-joint variance of replayed demos is Q_w.

Usage:
  python3 task5_gravity_comp_record.py --out demo_001.npz
"""

import sys, os
sys.path.insert(0, os.path.dirname(__file__))

import rospy
import argparse
import numpy as np
import time
import signal
from utils import init_robot, record_state, save_run_data, JOINT_NAMES

RATE_HZ    = 100
MISSED_CMDS = 20   # set_command_timeout = (1/RATE_HZ) * MISSED_CMDS = 0.2 s headroom


def gravity_comp_record(limb, rs, out_path):
    """
    Enter zero-torque mode and record until Ctrl+C or robot disabled.
    Saves recording to out_path on exit.
    """
    zero_torques = dict(zip(JOINT_NAMES, [0.0] * 7))

    # Required: set command timeout before entering torque mode.
    # Without this the robot reverts to position mode after a few missed ticks.
    limb.set_command_timeout((1.0 / RATE_HZ) * MISSED_CMDS)

    rate    = rospy.Rate(RATE_HZ)
    records = []
    done    = [False]

    def shutdown_handler():
        done[0] = True
        rospy.loginfo("Shutdown received — exiting torque mode.")
        limb.exit_control_mode()

    rospy.on_shutdown(shutdown_handler)

    print("Gravity comp active — guide the arm freely. Press Ctrl+C to stop.")
    t_start = time.time()

    while not rospy.is_shutdown() and not done[0]:
        if not rs.state().enabled:
            rospy.logwarn("Robot disabled (e-stop?). Stopping recording.")
            break
        limb.set_joint_torques(zero_torques)
        records.append(record_state(limb))
        rate.sleep()

    # Ensure we return to position mode even if on_shutdown didn't fire
    try:
        limb.exit_control_mode()
    except Exception:
        pass

    duration = time.time() - t_start
    print("\nRecorded %d samples over %.1f s (%.0f Hz effective)" % (
        len(records), duration, len(records) / max(duration, 1e-6)))

    if records:
        save_run_data(records, out_path)
        print("Saved to %s" % out_path)
    else:
        print("No samples recorded.")


def main():
    parser = argparse.ArgumentParser(description='Task 5 — Gravity Comp Recording')
    parser.add_argument('--out', type=str, default='demo_001.npz',
                        help='output .npz file path (default: demo_001.npz)')
    args = parser.parse_args(rospy.myargv()[1:])

    rs, limb, _ = init_robot('task5_gravity_comp_record')
    gravity_comp_record(limb, rs, args.out)


if __name__ == '__main__':
    main()
