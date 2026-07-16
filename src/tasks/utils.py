#!/usr/bin/env python3
"""
utils.py — shared utilities for all Sawyer hardware tasks.
Import with: from utils import init_robot, move_to, record_state, save_run_data, JOINT_NAMES
"""

import rospy
import intera_interface
import numpy as np
import time

JOINT_NAMES = [
    'right_j0', 'right_j1', 'right_j2', 'right_j3',
    'right_j4', 'right_j5', 'right_j6'
]

# Joint limits from URDF (right_j6 is continuous)
JOINT_LIMITS = {
    'right_j0': (-3.05,  3.05),
    'right_j1': (-3.81,  2.27),
    'right_j2': (-3.04,  3.04),
    'right_j3': (-3.04,  3.04),
    'right_j4': (-2.98,  2.98),
    'right_j5': (-2.98,  2.98),
    'right_j6': (None,   None),
}


def init_robot(node_name='sawyer_task', speed=0.2):
    """
    Standard robot initialization. Call once at the start of every task.
    Returns (rs, limb, gripper). gripper is None if not available.
    """
    rospy.init_node(node_name, anonymous=False)
    rs = intera_interface.RobotEnable(False)
    rs.enable()
    rospy.loginfo("Robot enabled: %s", rs.state().enabled)

    limb = intera_interface.Limb('right')
    limb.set_joint_position_speed(speed)

    try:
        gripper = intera_interface.Gripper('right_gripper', calibrate=False)
        if gripper.has_error():
            rospy.logwarn("Gripper has error — rebooting...")
            gripper.reboot()
            rospy.sleep(3.0)
        if not gripper.is_calibrated():
            rospy.loginfo("Calibrating gripper...")
            if not gripper.calibrate():
                rospy.logwarn("Calibration failed — rebooting and retrying...")
                gripper.reboot()
                rospy.sleep(3.0)
                gripper.calibrate()
                rospy.sleep(1.0)
        gripper.start()
        gripper.open()
        rospy.sleep(0.5)
        rospy.loginfo("Gripper ready (position=%.4f).", gripper.get_position())
    except Exception as e:
        rospy.logwarn("Gripper not available: %s", e)
        gripper = None

    return rs, limb, gripper


def angles_to_dict(angles_list):
    """Convert a list of 7 floats to a joint angles dict keyed by JOINT_NAMES."""
    assert len(angles_list) == 7, "Expected 7 angles, got %d" % len(angles_list)
    return dict(zip(JOINT_NAMES, angles_list))


def dict_to_array(angles_dict):
    """Convert a joint angles dict to a numpy array in JOINT_NAMES order."""
    return np.array([angles_dict[j] for j in JOINT_NAMES])


def check_limits(angles_list):
    """
    Raise ValueError if any joint exceeds its URDF limit.
    Call before move_to() as a safety check.
    """
    for name, val in zip(JOINT_NAMES, angles_list):
        lo, hi = JOINT_LIMITS[name]
        if lo is not None and (val < lo or val > hi):
            raise ValueError(
                "Joint %s = %.3f exceeds limits [%.3f, %.3f]" % (name, val, lo, hi)
            )


def move_to(limb, angles_list, speed=None, timeout=15.0):
    """
    Blocking move to a joint configuration.
    angles_list: list or array of 7 floats in radians, ordered by JOINT_NAMES.
    """
    check_limits(angles_list)
    if speed is not None:
        limb.set_joint_position_speed(speed)
    limb.move_to_joint_positions(angles_to_dict(angles_list), timeout=timeout)
    rospy.sleep(0.3)


def record_state(limb):
    """
    Snapshot current robot state. Returns a dict with numpy arrays.
    Keys: positions, velocities, efforts, ee_position, ee_orientation, timestamp.
    """
    angles  = limb.joint_angles()
    vels    = limb.joint_velocities()
    efforts = limb.joint_efforts()
    ee      = limb.endpoint_pose()
    pos     = ee['position']
    ori     = ee['orientation']

    return {
        'positions':      dict_to_array(angles),
        'velocities':     dict_to_array(vels),
        'efforts':        dict_to_array(efforts),
        'ee_position':    np.array([pos.x, pos.y, pos.z]),
        'ee_orientation': np.array([ori.x, ori.y, ori.z, ori.w]),
        'timestamp':      time.time(),
    }


def save_run_data(records, filepath):
    """
    Save a list of state dicts (from record_state()) to a .npz file.
    Arrays saved: positions, velocities, efforts, ee_positions, ee_orientations, timestamps, joint_names.
    """
    np.savez(
        filepath,
        positions=      np.array([r['positions']      for r in records]),
        velocities=     np.array([r['velocities']      for r in records]),
        efforts=        np.array([r['efforts']          for r in records]),
        ee_positions=   np.array([r['ee_position']      for r in records]),
        ee_orientations=np.array([r['ee_orientation']   for r in records]),
        timestamps=     np.array([r['timestamp']        for r in records]),
        joint_names=    np.array(JOINT_NAMES),
    )
    rospy.loginfo("Saved %d samples to %s", len(records), filepath)
