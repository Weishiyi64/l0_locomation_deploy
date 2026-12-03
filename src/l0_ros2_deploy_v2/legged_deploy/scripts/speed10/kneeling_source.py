"""Retarget the delivered rise from a measured kneeling start."""

from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation

from inbetweener_data import leg_limits, rotation_matrix
from motion_recovery import RISES, ease, rise_profile, swing_sole
from stop_sole_geometry import sole_markers


ENTRY_TICKS = 16


def heading(rotation):
    front = rotation.as_matrix()[:, 0]
    return np.arctan2(front[1], front[0])


def source_for_motion(profiles, motion):
    _, raw = rise_profile(profiles, motion)
    if motion == 'L0_Excuse_7':
        return np.vstack((np.repeat(raw[:1], 18, axis=0), raw)), 17
    if motion == 'L0_bow_3':
        lower = rise_profile(profiles, 'L0_Approve_19_x2')[1].copy()
        timing = np.linspace(0., len(raw) - 1, len(lower))
        for joint in range(19, 28):
            lower[:, joint] = np.interp(timing, np.arange(len(raw)), raw[:, joint])
        return np.vstack((np.repeat(lower[:1], 12, axis=0), lower)), 12
    return raw, ENTRY_TICKS


def complete_source_rise(plan, command, motion, profiles):
    measured = plan.start
    if motion not in RISES or not .26 <= command[2] <= .345 or not .26 <= measured[2] <= .365:
        return plan, None
    if min(command[10], measured[10]) < 1.28 or min(command[16], measured[16]) < 1.58:
        return plan, None
    try:
        raw, entry_ticks = source_for_motion(profiles, motion)
    except (OSError, ValueError, KeyError):
        return plan, None
    # The bowed variants reach a deeper pitch during the same kneeling phase.
    # Match the pose through the measured prefix before following the source lift.
    if np.max(np.abs(measured[7:19] - raw[0, 7:19])) > .80:
        return plan, None

    attitude = Rotation.from_quat(raw[:, 3:7], scalar_first=True)
    measured_attitude = Rotation.from_quat(measured[3:7], scalar_first=True)
    align = Rotation.from_euler('z', heading(measured_attitude) - heading(attitude[0]))
    attitude = align * attitude
    xyz = measured[:3] + align.apply(raw[:, :3] - raw[0, :3])
    q = raw[:, 7:19].copy()
    entry = (1. - ease(np.arange(len(raw)) / entry_ticks))[:, None]
    q += entry * (measured[7:19] - q[0])
    attitude = Rotation.from_rotvec(entry * (measured_attitude * attitude[0].inv()).as_rotvec()) * attitude

    # Keep the complete source lift and landing before settling into the AMP pose.
    goal = plan.lower[-1]
    end = Rotation.from_matrix(rotation_matrix(goal))
    end = Rotation.from_euler('z', heading(attitude[-1]) - heading(end)) * end
    settle = ease(np.arange(1, 11) / 10.)[:, None]
    end_attitude = Rotation.from_rotvec(settle * (end * attitude[-1].inv()).as_rotvec()) * attitude[-1]
    end_xyz = xyz[-1] + settle * np.array([0., 0., goal[2] - xyz[-1, 2]])
    end_q = q[-1] + settle * (goal[9:] - q[-1])
    rotation = np.concatenate((attitude.as_matrix(), end_attitude.as_matrix()))
    lower = np.c_[np.vstack((xyz, end_xyz)), rotation[:, :2].reshape(-1, 6), np.vstack((q, end_q))]
    lower = np.vstack((lower, np.repeat(lower[-1:], 12, axis=0)))
    return replace(plan, lower=lower[1:], stages=None, support=0,
                   path='complete_source_rise', source_path=plan.path, timing_factor=1.), (raw, entry_ticks)


def complete_source_rows(rows, source, standing):
    raw, entry_ticks = source
    corrected = rows.copy()
    _, markers, height = sole_markers(rows)
    left_xy = markers[:, 0, :, :2].mean(1)
    left_z = height[:, 0].min(1)
    dt = ease(np.arange(len(rows)) / 5.)
    ground = left_z[0] + dt * (np.clip(left_z[0], -.002, .002) - left_z[0])
    corrected[:, :2] += left_xy[0] - left_xy
    corrected[:, 2] += ground - left_z

    # Preserve the source's sole-height difference while the left leg carries load.
    source_z = sole_markers(raw)[2].min(2)
    right_z = np.maximum(source_z[:, 1] - source_z[:, 0], -.002)
    right_z = np.r_[right_z, np.linspace(right_z[-1], 0., len(rows) - len(raw))]
    target = swing_sole(corrected, 1)
    right_z = target[:, 2] + dt * (right_z - target[:, 2])
    target[:-1, 2] = right_z[:-1]
    bounds = leg_limits()[6:12]
    for _ in range(4):
        current = swing_sole(corrected, 1)
        jacobian = np.empty((len(rows), 3, 6))
        for joint in range(6):
            probe = corrected.copy()
            probe[:, 13 + joint] += .001
            jacobian[:, :, joint] = (swing_sole(probe, 1) - current) / .001
        transpose = jacobian.transpose(0, 2, 1)
        update = transpose @ np.linalg.solve(jacobian @ transpose + .00045 * np.eye(3),
                                               (target - current)[..., None])
        corrected[:, 13:19] = np.clip(corrected[:, 13:19] + update[:, :, 0], bounds[:, 0], bounds[:, 1])
    if not np.isfinite(corrected).all() or np.max(np.abs(swing_sole(corrected, 1) - target)) > .008:
        return None

    upper = raw[:, 19:].copy()
    entry = (1. - ease(np.arange(len(upper)) / entry_ticks))[:, None]
    upper += entry * (rows[0, 19:] - upper[0])
    settle = ease(np.arange(1, 13) / 12.)[:, None]
    upper = np.vstack((upper, upper[-1] + settle * (standing[12:] - upper[-1])))
    corrected[:, 19:] = upper[np.minimum(np.arange(len(corrected)), len(upper) - 1)]
    return corrected
