#!/usr/bin/env python3
"""
Task 6 — Replay Recorded Demo
Loads a .npz from Task 5 and replays it N times at original timing.
Measures per-joint std across runs — this is the Q_w diagonal estimate for the paper.

Usage:
  python3 task6_replay_demo.py --demo demo_001.npz
  python3 task6_replay_demo.py --demo demo_001.npz --n 20 --record
"""

import sys, os
sys.path.insert(0, os.path.dirname(__file__))

import rospy
import argparse
import numpy as np
import time
from utils import init_robot, move_to, angles_to_dict, JOINT_NAMES

RATE_HZ = 100


def replay_once(limb, positions, timestamps):
    """
    Replay one demo pass using wall-clock timing.
    positions: (T, 7) array
    timestamps: (T,) array (absolute, from task5 recording)
    Returns (T, 7) array of actual joint positions during replay.
    """
    rate   = rospy.Rate(RATE_HZ)
    t0_now  = rospy.Time.now().to_sec()
    t0_demo = timestamps[0]
    actual  = []

    for pos, t_demo in zip(positions, timestamps):
        target_wall = t0_now + (t_demo - t0_demo)
        now = rospy.Time.now().to_sec()
        if now < target_wall:
            rospy.sleep(target_wall - now)
        limb.set_joint_positions(angles_to_dict(pos.tolist()))
        actual.append(np.array([limb.joint_angles()[j] for j in JOINT_NAMES]))
        rate.sleep()

    return np.array(actual)   # shape (T, 7)


def print_variance_summary(replay_data):
    """
    replay_data: (N, T, 7) array of actual joint positions across runs.
    Prints per-joint std — this is the Q_w diagonal estimate.
    """
    # std over both runs and time steps
    per_joint_std = replay_data.std(axis=(0, 1))
    print("\n--- Per-joint replay std (Q_w diagonal estimate, N=%d runs) ---" % replay_data.shape[0])
    print("%-12s  %10s" % ("joint", "std (rad)"))
    for name, std in zip(JOINT_NAMES, per_joint_std):
        print("%-12s  %10.6f" % (name, std))
    print("\nQ_w diagonal: %s" % np.array2string(per_joint_std, precision=6))


def main():
    parser = argparse.ArgumentParser(description='Task 6 — Replay Recorded Demo')
    parser.add_argument('--demo',   type=str,  required=True,  help='path to .npz from task5')
    parser.add_argument('--n',      type=int,  default=1,      help='number of replays')
    parser.add_argument('--record', action='store_true',        help='save replay data to replay_runs.npz')
    args = parser.parse_args(rospy.myargv()[1:])

    # Load demo
    data = np.load(args.demo)
    positions  = data['positions']    # (T, 7)
    timestamps = data['timestamps']   # (T,)
    T = positions.shape[0]
    rospy.loginfo("Loaded demo: %d samples (%.1f s)", T, timestamps[-1] - timestamps[0])

    rs, limb, _ = init_robot('task6_replay_demo')

    # Move to start pose slowly before first replay
    rospy.loginfo("Moving to demo start pose (slow, blocking)...")
    move_to(limb, positions[0].tolist(), speed=0.1)
    input("At start pose. Press Enter to begin replays...")

    all_actual = []   # list of (T, 7) arrays

    for rep in range(args.n):
        rospy.loginfo("--- Replay %d / %d ---", rep + 1, args.n)
        actual = replay_once(limb, positions, timestamps)
        all_actual.append(actual)
        rospy.loginfo("  Done. Returning to start...")
        move_to(limb, positions[0].tolist(), speed=0.1)

    if all_actual:
        replay_data = np.stack(all_actual, axis=0)   # (N, T, 7)
        print_variance_summary(replay_data)

        if args.record:
            np.savez('replay_runs.npz',
                     positions=replay_data,
                     demo_positions=positions,
                     timestamps=timestamps,
                     joint_names=np.array(JOINT_NAMES))
            print("Saved replay_runs.npz  shape: %s" % str(replay_data.shape))


if __name__ == '__main__':
    main()
