"""Observation features and a causal playback clock for an already airborne foot."""

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.spatial.transform import Rotation, Slerp

from inbetweener_data import rotation_matrix
from stop_sole_geometry import sole_markers


DIRECT_RETURN_MIN_DISTANCE_M = .10
LEARNED_TIMING_MIN_DISTANCE_M = .15


def recovery_timing_candidate(start, obs):
    """Select high single-foot landings or a settled two-foot deep squat."""
    height=obs.clearance
    omega=np.linalg.norm(obs.state[3:6])
    side=obs.support
    if (side is not None and -.012<=height[side]<=.012 and .08<=height[1-side]<=.20
            and omega<2.2 and np.linalg.norm(obs.state[:2])<.32):
        return 0
    if (.27<=start[2]<=.33 and (obs.state[8:10]>.5).all() and obs.state[10]>=.4
            and np.min(start[[10,16]])>=1.55 and omega<.8
            and np.linalg.norm(obs.state[:3])<.22):
        return 1
    return None


def retime_recovery(reference, mode, support, factor, preparation):
    """Speed up touchdown or stand-up while preserving the ends of the reference."""
    _,markers,clearance=sole_markers(reference)
    xy=markers[:,:,:,:2].mean(2)
    excursions=np.linalg.norm(xy-xy[0],axis=-1).max(0)
    height=clearance.min(2)
    last=len(reference)-1
    if mode==0:
        if support is None or excursions[support]>.025 or excursions[1-support]>.14:
            return reference
        grounded=height.max(1)<=.012
        landings=np.flatnonzero(grounded[:-2]&grounded[1:-1]&grounded[2:])
        if len(landings)==0 or landings[0]<11:
            return reference
        end=min(last-3,int(landings[0])+preparation)
        new=max(4,round(end/factor))
        finish=new+last-end
        source=[0,end,last]
        target=[0,new,finish]
    else:
        if last<64 or excursions.max()>.08 or height.max()>.022:
            return reference
        prep=min(preparation,last-12)
        brake=int(np.ceil(1.6*prep))
        finish=brake+max(8,int(np.ceil((last-prep)/factor)))
        source=[0,prep,last]
        target=[0,brake,finish]
    if finish>=last or finish<9:
        return reference
    samples=np.clip(PchipInterpolator(target,source)(np.arange(finish+1)),0,last)
    return retime_lower_body(reference,samples)


def airborne_timing_features(board, obs):
    """Recognise a fast lateral return with a planted support and no existing landing."""
    _, first, goal, _ = board
    side = obs.support
    if side is None or not (-.012 <= obs.clearance[side] <= .008):
        return None
    swing = 1-side
    h = obs.clearance[swing]
    if not .012 <= h <= .085 or obs.state[10] < .19 or np.linalg.norm(obs.state[3:6]) >= 1.25:
        return None
    _, markers, _ = sole_markers(np.stack((first, goal)))
    feet = markers[:, swing, :, :2].mean(1)
    delta = feet[1]-feet[0]
    lateral = abs(delta[1])
    velocity = obs.state[1]*np.sign(delta[1])
    if not (.095 <= lateral <= .27 and lateral > 2*abs(delta[0]) and .11 <= velocity <= .74):
        return None
    return np.array([velocity, lateral, h], dtype=np.float32)


def accelerate_airborne_reference(reference, side, factor):
    """Compress the lower-body flight, preserve both endpoints and the original upper timing."""
    ref = np.asarray(reference)
    if ref.ndim != 2 or ref.shape[1] not in (21, 28) or not np.isfinite(factor) or not 1.0 <= factor <= 4.2:
        raise ValueError('Invalid airborne return')
    _, markers, _ = sole_markers(ref)
    xy = markers[:, 1-side, :, :2].mean(1)
    delta = xy[-1]-xy[0]
    distance = float(delta@delta)
    if distance < .09**2:
        return ref.copy()
    progress = (xy-xy[0])@delta/distance
    last = len(ref)-1
    start = 1
    end = min(last-5, int(np.flatnonzero(progress >= .90)[0])+6)
    if end-start < 8:
        return ref.copy()
    boosted = start+max(6, round((end-start)/factor))
    new_last = boosted+last-end
    old_grid = np.arange(last+1)
    samples = np.clip(PchipInterpolator([0,start,boosted,new_last],[0,start,end,last])(
        np.arange(new_last+1)),0,last)
    return retime_lower_body(ref, samples)


def retime_lower_body(ref, samples):
    """Resample the legs and base while keeping upper-body timing and both endpoints."""
    old_grid = np.arange(len(ref))
    width = 19 if ref.shape[1] == 28 else 21
    lower = np.column_stack([np.interp(samples,old_grid,x) for x in ref[:,:width].T])
    rotations = (Rotation.from_quat(ref[:,3:7],scalar_first=True) if width==19
                 else Rotation.from_matrix(rotation_matrix(ref)))
    aligned = Slerp(old_grid,rotations)(samples)
    lower[:,3:7 if width==19 else 9] = (aligned.as_quat(scalar_first=True) if width==19
                                        else aligned.as_matrix()[:,:2].reshape(-1,6))
    if width==21:
        lower[[0,-1]] = ref[[0,-1]]
        return lower
    upper_active = np.flatnonzero(np.max(abs(ref[:,19:]-ref[-1,19:]),axis=1)>1e-7)
    count = max(len(lower), int(upper_active[-1])+2 if len(upper_active) else 1)
    ticks = np.arange(count)
    speedup = np.column_stack((lower[np.minimum(ticks,len(lower)-1)],ref[np.minimum(ticks,len(ref)-1),19:]))
    speedup[[0,-1]] = ref[[0,-1]]
    return speedup


def wide_timing_features(reference, obs, boundary=None):
    """Select a direct, noncrossing return with at least 10 cm of planned foot travel."""
    side=obs.support
    if side is None or not -.012 <= obs.clearance[side] <= .012:
        return None
    ankles,markers,clearance=sole_markers(reference)
    stance=ankles[0,0]-ankles[0,1]
    width=np.linalg.norm(stance[:2])
    orientation=(Rotation.from_quat(reference[0,3:7],scalar_first=True).as_matrix()
                 if reference.shape[1]==28 else rotation_matrix(reference[0]))
    if (orientation.T@stance)[1] < .025:
        return None
    feet=markers.mean(axis=2)[:,:,:2]
    swing=feet[:,1-side]
    delta=swing[-1]-swing[0]
    distance=np.linalg.norm(delta)
    support_motion=np.linalg.norm(feet[:,side]-feet[0,side],axis=-1).max()
    if distance<DIRECT_RETURN_MIN_DISTANCE_M or support_motion>max(.026,.15*distance):
        return None
    travel=(swing-swing[0])@delta/distance**2
    i,j=(int(np.flatnonzero(travel>=limit)[0]) for limit in (.10,.90))
    airborne=np.flatnonzero(clearance[:,1-side].min(1)>=.010)
    if len(airborne)>=5 and airborne[-1]-airborne[0]+1-len(airborne)<=3:
        enter,leave=int(airborne[0])-1,int(airborne[-1])+2
    else:
        # Shallow lifts and kneeling use the observed return segment of the reference.
        enter,leave=i-3,j+3
    span=(max(1,enter,0 if boundary is None else boundary+3),min(len(reference)-4,leave))
    if span[1]-span[0]<9:
        return None
    return np.array([width,distance,(j-i)*.02],dtype=np.float32),span


def accelerate_wide_reference(reference, span, factor):
    """Warp the swing segment and leave preparation and settled frames unchanged."""
    return retime_lower_body(np.asarray(reference), wide_retiming_samples(len(reference),span,factor))


def wide_retiming_samples(count, span, factor):
    if not np.isfinite(factor) or not 1.2 <= factor <= 3.:
        raise ValueError('STOP speed factor must be between 1.2 and 3')
    enter,leave=span
    duration=leave-enter
    remaining=max(6,round(duration/factor))
    steps=np.arange(remaining+1)
    t=steps/remaining
    mid=enter+steps+(duration-remaining)*t*t*(3-2*t)
    return np.r_[np.arange(enter),mid,np.arange(leave+1,count)]
