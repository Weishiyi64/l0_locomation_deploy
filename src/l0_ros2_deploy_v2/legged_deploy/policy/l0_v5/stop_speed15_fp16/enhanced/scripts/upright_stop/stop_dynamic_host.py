"""Shared causal state and phase playback for the state-conditioned STOP decoder."""

from collections import deque
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from stop_board_inputs import prepare_board_inputs
from stop_sole_geometry import sole_markers

DT = .02
DYNAMIC_ENTRY_ANGULAR_LIMIT_RAD_S = 3.5
STATE_NAMES = (
    'pelvis_vx_mps', 'pelvis_vy_mps', 'pelvis_vz_mps',
    'pelvis_wx_radps', 'pelvis_wy_radps', 'pelvis_wz_radps',
    'left_load_bw', 'right_load_bw', 'left_contact', 'right_contact',
    'velocity_confidence', 'load_valid', 'contact_confidence', 'support_left', 'support_right',
)
# The original endpoint normalization is stored in the checkpoint.
STATE_SCALE = np.array([.35,.35,.30,1.5,1.5,1.5,1.,1.,1.,1.,1.,1.,1.,1.,1.],dtype='f4')


@dataclass(frozen=True)
class Observation:
    state: np.ndarray
    support: int | None
    feet: np.ndarray
    clearance: np.ndarray
    speed: np.ndarray
    start: np.ndarray


def board_observation(command, imu_wxyz, gyro, joints, joint_speed, *, support=None, support_override=None,
                      load_bw=None, contact=None):
    """Use the same inputs in replay and on board. Gyro and absolute joints are measured."""
    start, first, target, frame = prepare_board_inputs(command, imu_wxyz, joints, support_override=support_override)
    rotation, _, selected = frame
    support = selected if support is None else support
    gyro = np.asarray(gyro, dtype=float)
    joint_speed = np.asarray(joint_speed, dtype=float)
    if gyro.shape != (3,) or joint_speed.shape != (21,) or not np.isfinite(np.r_[gyro,joint_speed]).all():
        raise ValueError('invalid synchronized gyro or joint velocity')
    # Translations cancel. Relative sole velocity uses only gyro and encoders.
    attitude = Rotation.from_quat(start[3:7], scalar_first=True)
    eps = .002
    offsets = np.repeat(start[None], 3, axis=0)
    offsets[:, :3] = 0.
    direction = np.array([0., -eps, eps])
    offsets[:, 3:7] = (attitude * Rotation.from_rotvec(direction[:, None]*gyro)).as_quat(scalar_first=True)
    offsets[:, 7:] += direction[:, None]*joint_speed
    _, local, _ = sole_markers(offsets)
    foot_speed = (local[2].mean(1) - local[1].mean(1))/(2*eps)
    _, markers, clear = sole_markers(start[None])
    feet, clearance = markers[0].mean(1), clear[0].min(1)
    geometric = (clearance < .014) & (clearance > -.025)
    if contact is not None:
        contact = np.asarray(contact, dtype=bool)
        if contact.shape != (2,):
            raise ValueError('expected left and right contact')
    else:
        contact = geometric
    feet_agree = np.linalg.norm(foot_speed[0]-foot_speed[1]) < .18
    trusted = np.flatnonzero(contact)
    velocity = np.zeros(3)
    confidence = 0.
    if len(trusted):
        side = support if support in trusted else int(trusted[np.argmin(clearance[trusted])])
        velocity = -foot_speed[side]
        confidence = .65 if len(trusted)==2 and feet_agree else .40
        if len(trusted)==2 and feet_agree:
            velocity = -foot_speed.mean(0)
        if np.linalg.norm(velocity)>.70:
            confidence *= .5
    loads = np.zeros(2)
    valid = 0.
    if load_bw is not None:
        load_bw = np.asarray(load_bw, dtype=float)
        if load_bw.shape != (2,) or not np.isfinite(load_bw).all() or (load_bw<0).any():
            raise ValueError('invalid load estimate in body weights')
        loads = np.clip(load_bw,0,3)
        valid = 1.
    side_onehot = np.arange(2)==support
    state = np.r_[rotation@velocity, rotation@attitude.apply(gyro), loads, contact, confidence,
                  valid, .8 if len(trusted)==2 and feet_agree else .35, side_onehot].astype('f4')
    return (start,first,target,frame), Observation(state,support,feet,clearance,foot_speed,start)


def dynamic_route(observation, planned, first, last, *, short_lateral_preparation=False):
    """Leave ordinary, already airborne and low-pose STOP paths on the frozen decoder."""
    side = observation.support
    if side is None or not (observation.state[8:10] > .5).all() or observation.start[2] < .355:
        return False
    if (observation.state[10]<.4 or
            np.linalg.norm(observation.state[3:6])>DYNAMIC_ENTRY_ANGULAR_LIMIT_RAD_S):
        return False
    _, foot_start, _ = sole_markers(np.stack((first,last)))
    span = np.linalg.norm(foot_start[1,1-side].mean(0)[:2]-foot_start[0,1-side].mean(0)[:2])
    if span<.115:
        return False
    velocity = np.linalg.norm(observation.state[:2])
    _, _, clearance = sole_markers(planned[:min(len(planned),31)])
    swing = np.flatnonzero(clearance[:,1-side].min(1)>.012)
    early = len(swing)>1 and swing[0]<20
    if short_lateral_preparation and early and velocity<.04 and span<=.16:
        feet=foot_start.mean(2)[...,:2]
        stance=feet[0,0]-feet[0,1]
        step=feet[1,1-side]-feet[0,1-side]
        if .28<=np.linalg.norm(stance)<=.40 and abs(step[1])>=.90*span:
            return True
    return bool(velocity>.085 or (span>.20 and early))


def preserve_wide_lateral_stop(observation, first, last):
    """Keep the original playback for low-speed, predominantly lateral wide returns."""
    side = observation.support
    if side is None or np.linalg.norm(observation.state[:2])>=.10:
        return False
    _, points, _ = sole_markers(np.stack((first,last)))
    feet = points.mean(2)[...,:2]
    fore,lateral = abs(feet[0,0]-feet[0,1])
    move_fore,move_lateral = abs(feet[1,1-side]-feet[0,1-side])
    return bool(lateral>=.42 and fore<=.5*lateral and move_lateral>move_fore)


def preserve_swing_clearance(baseline, candidate, side):
    """Reject an adapter output that turns a planned lifted return into a drag."""
    swing = 1-side

    def measure(samples):
        _, markers, clearance = sole_markers(samples)
        xy = markers[:,swing,:,:2].mean(1)
        distances = np.linalg.norm(xy[1:]-xy[:-1],axis=1)
        z = clearance[:,swing].min(1)
        airborne = np.minimum(z[:-1],z[1:])>.012
        return (float(np.linalg.norm(xy[-1]-xy[0])),float(z.max()),
                float(distances[airborne].sum()/max(distances.sum(),1e-9)))

    travel, lift, share = measure(baseline)
    if travel<.08 or lift<.012 or share<.35:
        return False
    _, new_lift, new_share = measure(candidate)
    return new_lift<.012 or new_share<.35


class PhasePlayback:
    """A 50 Hz reference clock with a verified hold point and real played history."""

    def __init__(self, reference, boundary, previous, *, good_ticks=3, max_wait=16):
        self.reference = np.asarray(reference)
        self.boundary = int(boundary)
        if not 2<=self.boundary<len(reference)-4:
            raise ValueError('invalid preparation boundary')
        self.previous = deque(previous,maxlen=32)
        if len(self.previous)<8:
            raise ValueError('STOP playback requires the played WBC reference history')
        self.index = 0
        self.good_ticks = good_ticks
        self.max_wait = max_wait
        self.count = self.waited = 0
        self.released = self.expired = False
        self.support_loss_ticks = 0

    def monitor_support(self, observation, side, swing_bounds):
        """Report unexpected support loss while a swing is in progress."""
        takeoff, landing = map(int,swing_bounds)
        if self.released and takeoff<=self.index<landing:
            s = observation.state
            contact_lost = ((s[11]>.5 and s[6+side]<.10)
                            or (s[8+side]<.5 and observation.clearance[side]>.022))
            self.support_loss_ticks = self.support_loss_ticks+1 if contact_lost else 0
        else:
            self.support_loss_ticks = 0
        return self.support_loss_ticks>=3

    def frame(self, offset):
        if offset<0:
            return self.previous[max(0,len(self.previous)+offset)]
        limit = len(self.reference)-1 if self.released else self.boundary
        return self.reference[min(self.index+offset,limit)]

    def update(self, ready):
        if self.index == self.boundary and not self.released and not self.expired:
            self.count = self.count+1 if ready else 0
            self.released = self.count>=self.good_ticks
        self.previous.append(self.frame(0).copy())
        if not self.released and self.index == self.boundary:
            self.waited += 1
            self.expired = self.waited>=self.max_wait
        elif self.index<len(self.reference)-1:
            self.index += 1


def ready_for_swing(observation, reference, side, *, speed_limit=.14, yoga_gate=False,
                    allow_unloaded_swing=False, allow_settled_mismatch=False):
    """Conservative checks using the same board estimator, with optional calibrated loads."""
    s = observation.state
    # The inter-foot velocity discrepancy is independent of the base velocity inferred from one foot.
    agree = np.linalg.norm(observation.speed[0]-observation.speed[1])<.12
    tracking_error = max(abs(reference[7:19]-observation.start[7:19]))
    speed,omega = np.linalg.norm(s[:2]),np.linalg.norm(s[3:6])
    if yoga_gate and s[11]<=.5:
        # In the wide pose the encoder velocity estimate can disagree across the feet.
        # Qualify the selected support sole against the prepared pose.
        if not (s[8+side]>.5 and s[10]>=.4 and observation.clearance[1-side]<.035 and
                speed<speed_limit and omega<.85 and tracking_error<.34):
            return False
        _, markers, _ = sole_markers(reference[None])
        expected = markers[0,side,:,:2].mean(0)-reference[:2]
        measured = observation.feet[side,:2]-observation.start[:2]
        return (np.linalg.norm(measured-expected)<.10 and
                np.linalg.norm(measured)<max(.17,np.linalg.norm(expected)+.04))
    compatible = s[8+side]>.5 and s[10]>=.4 and agree and speed<speed_limit and omega<.65
    if s[11]>.5:
        return (compatible and tracking_error<.28 and s[6+side]>.58 and
                s[6+1-side]<.30 and (s[6]+s[7])>.72)
    # Compare the measured support configuration to this teacher's own pause posture.
    # A global hip-to-foot number incorrectly rejects some asymmetric poses.
    both_feet = compatible and s[12]>=.70
    # An unloaded swing sole can sit just above the contact classifier at a valid pause.
    # After the normal wait, qualify using the estimated stance sole and the pause posture.
    upright = 1.-2.*np.dot(observation.start[4:6],observation.start[4:6])>.9205
    near_ground_swing = (allow_unloaded_swing and s[8+side]>.5 and s[10]>=.4 and upright
                         and observation.clearance[1-side]<.035 and speed<.20
                         and omega<.65 and tracking_error<.34)
    # A still, supported robot can reach the planned foothold with a different knee posture.
    stationary_support = (allow_settled_mismatch and (s[8:10]>.5).all()
                          and agree and s[10]>=.60 and s[12]>=.75
                          and speed<.06 and omega<.20 and tracking_error<.47)
    if not (both_feet or near_ground_swing or stationary_support):
        return False
    _, markers, _ = sole_markers(reference[None])
    expected = markers[0,side,:,:2].mean(0)-reference[:2]
    measured = observation.feet[side,:2]-observation.start[:2]
    support_error = np.linalg.norm(measured-expected)
    support_reach = np.linalg.norm(measured)
    if stationary_support and support_reach<.17:
        # A nearly centered stance sole can be well planted with a different knee bend.
        max_stationary_error = .06 if support_reach<.06 else .04
        if support_error<max_stationary_error:
            return True
    if (near_ground_swing and support_error<.06 and
            support_reach<max(.17,np.linalg.norm(expected)+.04)):
        return True
    # Permit a small joint-space mismatch when the support geometry and actual motion already agree.
    settled = (s[10]>=.6 and s[12]>=.75 and support_error<.025 and speed<.10 and omega<.40)
    joint_limit = .34 if settled else .28
    return both_feet and tracking_error<joint_limit and support_error<.10 and support_reach<.17


def fresh_stop_packet(snapshot_ns, observation_ns, now_ns, *, limit_ns=60_000_000):
    """Call before publishing a newly generated reference using one monotonic clock."""
    return bool(0<=now_ns-snapshot_ns<=limit_ns and
                0<=now_ns-observation_ns<=20_000_000 and snapshot_ns<=observation_ns)
