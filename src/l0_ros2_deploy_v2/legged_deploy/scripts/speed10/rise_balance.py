"""Adjust the early rise while preserving the reference sole trajectories."""

import numpy as np
from scipy.spatial.transform import Rotation

from fast_stop_timing import retime_lower_body, wide_retiming_samples
from inbetweener_data import leg_limits
from motion_recovery import ease
from stop_sole_geometry import geometry, leg_kinematics, sole_markers


SQUAT_RECOVERY = ('kneel_supported_recovery', 'rising_baseline', 'squat_rise_fast')


def deep_squat_recovery(rows, path, boundary):
    if path in SQUAT_RECOVERY:
        return True
    if (path not in ('baseline', 'continuous_recovery') or boundary >= 0 or rows[0,2] >= .378
            or min(rows[0,10],rows[0,16]) < 1.45):
        return False
    _, markers, clearance = sole_markers(rows[:min(40,len(rows))])
    feet = markers[:,:,:,:2].mean(axis=2)
    return (clearance[0].min(axis=1).max() < .020 and
            np.linalg.norm(feet-feet[:1],axis=2).max() < .047 and
            rows[-1,2]-rows[0,2] > .065)


def balance_rise(rows, *, kneeling, descending=False):
    """Shift the body into the support area before the feet transfer load."""
    shift, pitch = (.04, 8.) if kneeling else (.035, 6.)
    first = int(np.argmax(rows[:, 2] > .40)) if kneeling else 0
    if kneeling and first == 0:
        return rows
    initial_rotation = Rotation.from_quat(rows[0,3:7], scalar_first=True).as_matrix()
    time = np.arange(len(rows))
    grounded = np.zeros((len(rows),2))
    staged_step = False
    if kneeling:
        start = max(0, first - 14)
        weight = ease((time - start) / max(6, first-start)) * (1. - ease((time - first - 6.) / 21.))
    else:
        _, markers, clearance = sole_markers(rows)
        height = clearance.min(axis=2)
        before_rise = (np.maximum.accumulate(rows[:28,2]) < .36)
        feet = markers[:28,:,:,:2].mean(axis=2)
        travel = np.linalg.norm(feet-feet[:1],axis=2)
        # Preserve the measured timing of a foot already transferring out of a
        # forward-leaning squat. Locking it to the old stance can cause a second lift.
        staged_step = (descending and initial_rotation[2,0] < -.475 and before_rise.any() and
                       travel[before_rise].max() > .027)
        if staged_step:
            shift, pitch = .030, 2.
            weight = ease((time - 8.) / 6.) * (1. - ease((time - 12.) / 25.))
        else:
            weight = ease(time / 5.) * (1. - ease((time - 12.) / 25.))
            debounce = ease((time - 1.) / 5.)
            released = ease((rows[:,2] - .36) / .055)
            grounded = (debounce * (1. - np.maximum.accumulate(released)))[:,None] * (
                1. - ease((height - .013) / .022))
    ids = np.flatnonzero((weight > 0) | (grounded.max(axis=1) > 0))
    ids = ids[(ids != 0) & (ids != len(rows)-1)]
    if not len(ids):
        return rows
    result = rows.copy()
    section = rows[ids].copy()
    weight = weight[ids]
    original_rot = Rotation.from_quat(section[:,3:7], scalar_first=True)
    root_heading = initial_rotation[:2,0].copy()
    root_heading /= np.linalg.norm(root_heading)
    angle = weight*np.deg2rad(pitch)
    orient = Rotation.from_rotvec(np.c_[-angle*root_heading[1],angle*root_heading[0],np.zeros(len(ids))])
    rotated = orient * original_rot
    section[:, :2] += shift * weight[:, None] * root_heading
    section[:,3:7] = rotated.as_quat(scalar_first=True)
    mat = rotated.as_matrix()
    expected_p, expected_r = leg_kinematics(rows[ids,:3], original_rot.as_matrix(), rows[ids,7:19])
    if not kneeling and not staged_step:
        first_rot = Rotation.from_quat(rows[:1,3:7],scalar_first=True).as_matrix()
        first_ankle, _ = leg_kinematics(rows[:1,:3],first_rot,rows[:1,7:19])
        expected_p[:,:,5,:2] += grounded[ids,:,None]*(first_ankle[0,:,5,:2] - expected_p[:,:,5,:2])
    expect = Rotation.from_matrix(expected_r[:,:,5].reshape(-1,3,3))
    bounds = leg_limits()
    # The ground constraint takes priority when a bent ankle approaches its limit.
    orientation_weight = .075 if kneeling else .040
    axes = np.array([[joint[2] for joint in chain] for chain in geometry()[0]])
    for _ in range(5 if kneeling else 7):
        centers, rotations = leg_kinematics(section[:,:3], mat, section[:,7:19])
        world = np.einsum('tnjik,njk->tnji', rotations, axes)
        linear = np.cross(world, centers[:,:,5:6]-centers).transpose(0,1,3,2)
        jac = np.concatenate((linear, orientation_weight*world.transpose(0,1,3,2)), axis=2)
        residual = (expect * Rotation.from_matrix(rotations[:,:,5].reshape(-1,3,3)).inv()).as_rotvec()
        error = np.concatenate((expected_p[:,:,5]-centers[:,:,5], orientation_weight*residual.reshape(-1,2,3)),axis=-1)
        j_transpose = jac.transpose(0,1,3,2)
        update = j_transpose @ np.linalg.solve(jac @ j_transpose + .00012*np.eye(6), error[...,None])
        section[:,7:19] = np.clip(section[:,7:19]+update.reshape(-1,12), bounds[:,0],bounds[:,1])
    result[ids] = section
    if not kneeling and not staged_step:
        # A near-limit ankle can favor orientation at the expense of contact height.
        # Restore the planned ground envelope without altering the swing schedule.
        _,_,after = sole_markers(result[ids])
        dz = (clearance[ids].min(axis=2)-after.min(axis=2))
        result[ids,2] += np.where(grounded[ids].max(axis=1)>0, dz.max(axis=1),0.)

    return result



def accelerate_squat_rise(rows, lower_frames, factor):
    """Compress the pelvis rise after weight transfer, preserving the original endpoints."""
    if factor==1.:
        return rows, lower_frames, 1.
    height = rows[:lower_frames,2]
    progress = (height-height[0]) / max(height[-1]-height[0],.01)
    complete = np.flatnonzero(progress >= .98)
    if not len(complete):
        return rows, lower_frames, 1.
    end = int(complete[0])
    rising = np.flatnonzero(progress >= .10)
    if not len(rising):
        return rows, lower_frames, 1.
    start = min(max(8,int(rising[0])-3),end-12)
    if start < 0:
        return rows, lower_frames, 1.
    samples = wide_retiming_samples(len(rows),(start,end),factor)
    accelerated = retime_lower_body(rows,samples)[:len(samples)]
    # Keep arm motion synchronized with the rising pelvis.
    grid = np.arange(len(rows))
    accelerated[:,19:] = np.column_stack([np.interp(samples,grid,joint) for joint in rows[:,19:].T])
    removed = len(rows)-len(samples)
    new_count = lower_frames-removed
    speed = (end-start) / (end-start-removed)
    return accelerated, new_count, speed
