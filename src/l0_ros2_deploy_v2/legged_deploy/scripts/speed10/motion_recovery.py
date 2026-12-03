"""Locally validated motion-specific candidates for the shared STOP planner."""

from dataclasses import replace
from functools import lru_cache

import numpy as np
from scipy.spatial.transform import Rotation

from fast_stop_timing import retime_lower_body
from inbetweener_data import leg_limits, rotation_matrix
from stop_sole_geometry import sole_markers


# All intervals use original reference row indices at 50 Hz.
RISES = {
    'L0_Approve_19_x2': ((317, 326),),
    'L0_Thanks_20': ((215, 217), (224, 226), (231, 234)),
    'L0_Excuse_7': ((190, 192), (199, 202), (206, 213)),
    'L0_bow_3': ((190, 191), (199, 203), (205, 212)),
}


@lru_cache(maxsize=4)
def rise_profile(asset, motion):
    with np.load(asset, allow_pickle=False) as data:
        return int(data[motion + '_first']), data[motion]


def ease(samples):
    u = np.clip(samples, 0., 1.)
    return u**3 * (10. + u * (-15. + 6. * u))


def original_rise(planned, entry, motion, frame, asset):
    if not any(first <= frame <= last for first, last in RISES.get(motion, ())):
        return planned
    try:
        first, source = rise_profile(asset, motion)
    except (OSError, ValueError, KeyError):
        return planned
    if not 0 <= frame - first <= len(source) - 11:
        return planned
    raw = source[frame - first:]
    start, goal = planned.start, planned.lower[-1]
    if (np.max(np.abs(entry[1, 7:19] - raw[0, 7:19])) > .06
            or abs(entry[1, 2] - raw[0, 2]) > .018
            or np.max(np.abs(start[7:19] - raw[0, 7:19])) > .45):
        return planned
    source_attitude = Rotation.from_quat(raw[:, 3:7], scalar_first=True)
    measured = Rotation.from_quat(start[3:7], scalar_first=True)
    end = Rotation.from_matrix(rotation_matrix(goal[None]))[0]
    def heading(rotation):
        x = rotation.as_matrix()[:, 0]
        return np.arctan2(x[1], x[0])
    align = Rotation.from_euler('z', heading(measured) - heading(source_attitude[0]))
    source_attitude = align * source_attitude
    xyz = start[:3] + align.apply(raw[:, :3] - raw[0, :3])
    q = raw[:, 7:19].copy()
    ticks = np.arange(len(raw))
    entry_weight = (1. - ease(ticks / 12.))[:, None]
    exit_weight = ease((ticks - len(raw) + 13) / 12.)[:, None]
    xyz += exit_weight * (goal[:3] - xyz[-1])
    q += entry_weight * (start[7:19] - q[0]) + exit_weight * (goal[9:] - q[-1])
    attitude = Rotation.from_rotvec(entry_weight * (measured * source_attitude[0].inv()).as_rotvec()) * source_attitude
    attitude = Rotation.from_rotvec(exit_weight * (end * attitude[-1].inv()).as_rotvec()) * attitude
    reference = np.c_[xyz, attitude.as_matrix()[:, :2].reshape(-1, 6), q]
    if not np.isfinite(reference).all() or np.max(np.abs(np.diff(q, axis=0))) > .19:
        return planned
    _, _, clearance = sole_markers(reference)
    _, _, decoder_floor = sole_markers(planned.lower)
    minimum = min(clearance[0].min(), decoder_floor.min(), -.005)
    if clearance.min() < minimum - .015:
        return planned
    # These delivered rises all have a left stance foot. Selecting the shorter
    # endpoint displacement after retargeting can mistake the rising foot for it.
    return replace(planned, lower=reference[1:], stages=None, support=0,
                   path='original_kneel_rise', source_path=planned.path, timing_factor=1.)


def pin_stance_sole(rows, side):
    """Keep the stance sole fixed in XY and adjust pelvis height against the ground."""
    _, markers, heights = sole_markers(rows)
    foot_xy = markers[:, side, :, :2].mean(1)
    stance = heights[:, side].min(1)
    floor = heights.min(axis=(1, 2))
    corrected = rows.copy()
    corrected[:, :2] += foot_xy[0] - foot_xy
    corrected[:, 2] += np.maximum(stance[0] - stance, min(floor[0], 0.) - floor)
    return corrected


def box_stance_transfer(rows):
    """Brake and shift the pelvis left while maintaining the two sole paths."""
    corrected = rows.copy()
    yaw = Rotation.from_quat(rows[:1, 3:7], scalar_first=True).as_euler('ZYX')[0, 0]
    body_frame = Rotation.from_euler('z', yaw)
    ticks = np.arange(len(rows))
    # Frame 511 starts with substantial yaw motion. The first weight transfer
    # brakes that motion; the second tapers the support correction before landing.
    brake = ease(ticks / 4.64874111) * (1. - ease((ticks - 8.64874111) / 16.5598972))
    transfer = ease((ticks - 3.) / 5.) * (1. - ease((ticks - 15.) / 13.))
    corrected[:, :3] += brake[:, None] * body_frame.apply([-0.051907732, 0.046873307, -0.001256025])
    corrected[:, :3] += transfer[:, None] * body_frame.apply([0.024120724, -0.020330392, 0.])
    tilt = (brake[:, None] * np.array([-0.004291257, -0.107826363, 0.]) +
            transfer[:, None] * np.array([0., -0.14964548, 0.]))
    measured = Rotation.from_quat(rows[:, 3:7], scalar_first=True)
    corrected[:, 3:7] = (Rotation.from_rotvec(body_frame.apply(tilt)) * measured).as_quat(scalar_first=True)
    ankle_settle = ease(ticks / 4.) * (1. - ease((ticks - 10.) / 18.))
    corrected[:, [8, 9, 10, 12]] += ankle_settle[:, None] * np.array([0.101973388, -0.034155497, -0.023567847, -0.081430637])
    bounds = leg_limits()

    def soles(samples):
        _, markers, height = sole_markers(samples)
        return np.dstack((markers[:, :, :, :2].mean(2), height.min(2)))

    target = soles(rows)
    foot_transfer = ease(ticks / 3.256887098) * (1. - ease((ticks - 15.2568871) / 26.429803743))
    target[:, 0, :2] += foot_transfer[:, None] * body_frame.apply([0.012295005, 0.017348558, 0.])[:2]
    target[:, 0, 2] += transfer * -0.003
    for _ in range(4):
        current = soles(corrected)
        jacobian = np.empty((len(rows), 2, 3, 6))
        for joint in range(6):
            probe = corrected.copy()
            probe[:, [7 + joint, 13 + joint]] += .001
            jacobian[:, :, :, joint] = (soles(probe) - current) / .001
        transpose = jacobian.transpose(0, 1, 3, 2)
        update = transpose @ np.linalg.solve(jacobian @ transpose + .0005 * np.eye(3),
                                               (target - current)[..., None])
        corrected[:, 7:19] = np.clip(corrected[:, 7:19] + update.reshape(-1, 12),
                                     bounds[:, 0], bounds[:, 1])
    if not np.isfinite(corrected).all() or np.max(np.abs(soles(corrected) - target)) > .008:
        return rows
    return corrected


def landing_support(obs):
    """Favor the planted sole when the other one has measurable clearance and relative motion."""
    side = int(np.argmin(obs.clearance))
    swing = 1 - side
    velocity_gap = np.linalg.norm(obs.speed[swing, :2] - obs.speed[side, :2])
    if (obs.clearance[side] < .006 and obs.clearance[swing] > .014
            and velocity_gap > .36 and np.linalg.norm(obs.speed[side, :2]) < .40
            and np.linalg.norm(obs.state[3:6]) < 3.5 and obs.start[2] > .40):
        return side
    return None


def fast_low_landing(plan, side):
    """Shorten the remaining low swing and keep the decoder's settled frames."""
    if plan.stages is not None or len(plan.lower) < 15:
        return plan
    stance = Rotation.from_quat(plan.start[3:7], scalar_first=True).as_matrix()
    initial = np.r_[plan.start[:3], stance[:2].ravel(), plan.start[7:19]]
    reference = np.vstack((initial, plan.lower))
    _, markers, clearance = sole_markers(reference)
    swing = 1 - side
    feet = markers[:, swing, :, :2].mean(1)
    step = feet[-1] - feet[0]
    progress = (feet - feet[0]) @ step / max(step @ step, 1e-7)
    touchdown = np.flatnonzero((clearance[:, swing].min(1) < .006) & (progress > .7))
    span = int(touchdown[0]) if touchdown.size else min(len(plan.lower) - 1, 36)
    span = min(max(span, 9), len(plan.lower) - 1)
    frames = max(7, round(span / 1.4))
    if span <= frames:
        return plan
    u = np.arange(frames + 1) / frames
    clock = np.r_[np.arange(frames + 1) + (span - frames) * (2. * u - u*u),
                  np.arange(span + 1, len(reference))]
    adjusted = retime_lower_body(reference, clock)
    return replace(plan, lower=adjusted[1:], support=side, timing_factor=1.4,
                   path='low_swing_landing', source_path=plan.path)


def swing_sole(rows, side):
    _, markers, heights = sole_markers(rows)
    return np.c_[markers[:, side, :, :2].mean(1), heights[:, side].min(1)]


def continue_dance_swing(plan, side):
    """Keep the measured airborne foot clear until its planned return touchdown."""
    if plan.stages is not None or len(plan.lower) < 15:
        return plan
    stance = Rotation.from_quat(plan.start[3:7], scalar_first=True).as_matrix()
    start = np.r_[plan.start[:3], stance[:2].ravel(), plan.start[7:19]]
    reference = np.vstack((start, plan.lower))
    swing = 1 - side
    guide = swing_sole(reference, swing)
    displacement = guide[-1, :2] - guide[0, :2]
    progress = (guide[:, :2] - guide[0, :2]) @ displacement / max(displacement @ displacement, 1e-7)
    touchdown = np.flatnonzero((guide[:, 2] < .007) & (progress > .87))
    span = np.clip(touchdown[0] if touchdown.size else 35, 10, len(reference) - 3)
    factor = 1.9
    count = max(8, round(span / factor))
    ticks = np.arange(count + 1)
    clock = np.r_[ticks + (span - count) * ease(ticks / count), np.arange(span + 1, len(reference))]
    adjusted = retime_lower_body(reference, clock)
    section = adjusted[:count + 1]
    target = swing_sole(section, swing)
    rise = target[0, 2] + ease(ticks / 3.) * (.076 - target[0, 2])
    release = 1. - ease((ticks - 5.) / max(5, count - 5))
    target[:, 2] = np.maximum(target[:, 2], rise * release)
    first = 9 + 6 * swing
    joints = slice(first, first + 6)
    limits = leg_limits()[6 * swing:6 * swing + 6]
    for _ in range(4):
        sole = swing_sole(section, swing)
        jacobian = np.empty((len(section), 3, 6))
        for column in range(6):
            probe = section.copy()
            probe[:, first + column] += .001
            jacobian[:, :, column] = (swing_sole(probe, swing) - sole) / .001
        transpose = jacobian.transpose(0, 2, 1)
        correction = transpose @ np.linalg.solve(jacobian @ transpose + .0002 * np.eye(3),
                                                  (target - sole)[:, :, None])
        section[:, joints] = np.clip(section[:, joints] + correction[:, :, 0],
                                     limits[:, 0], limits[:, 1])
    achieved = swing_sole(section, swing)
    if not np.isfinite(adjusted).all() or np.max(np.abs(achieved - target)) > .008:
        return plan
    adjusted[0], adjusted[-1] = reference[0], reference[-1]
    return replace(plan, lower=adjusted[1:], support=side, timing_factor=factor,
                   path='continuous_dance_swing', source_path=plan.path)
