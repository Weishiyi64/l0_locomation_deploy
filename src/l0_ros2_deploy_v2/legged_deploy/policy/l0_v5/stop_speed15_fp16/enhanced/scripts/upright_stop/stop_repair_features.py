"""Board-observable features for the optional Speed10 correction selector."""

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from stop_dynamic_host import board_observation
from stop_sole_geometry import sole_markers

SAMPLES=21
CURVE_DIM=24
OBS_DIM=159
DIM=SAMPLES*CURVE_DIM+OBS_DIM


def sample_rows(rows):
    rows=np.asarray(rows,dtype=float)
    phase=np.linspace(0.,1.,len(rows))
    times=np.linspace(0.,1.,SAMPLES)
    sampled=np.column_stack([np.interp(times,phase,channel) for channel in rows.T])
    sampled[:,3:7]=Slerp(phase,Rotation.from_quat(rows[:,3:7],scalar_first=True))(times).as_quat(scalar_first=True)
    return sampled


def extract(entry, imu, gyro, joints, speed, rows, support, boundary):
    """Use the same synchronized packet and already-computed generic plan as the board."""
    entry=np.asarray(entry,dtype=float)
    imu,gyro,joints,speed=(np.asarray(x,dtype=float) for x in (imu,gyro,joints,speed))
    rows=np.asarray(rows,dtype=float)
    if entry.shape!=(3,28) or rows.ndim!=2 or rows.shape[1]!=28 or not 2<=len(rows)<=400:
        raise ValueError('Invalid Speed10 reference for correction selector')
    if not np.isfinite(np.r_[entry.ravel(),rows.ravel(),imu,gyro,joints,speed]).all():
        raise ValueError('Non-finite STOP selector input')
    _, obs=board_observation(entry[1],imu,gyro,joints,speed)
    axis=Rotation.from_quat(entry[1,3:7],scalar_first=True).as_matrix()
    yaw=np.arctan2(axis[1,0],axis[0,0])
    heading=Rotation.from_euler('z',-yaw)
    origin=entry[1,:3]
    def encode(position):
        local=heading.apply(position[:,:3]-origin)
        rotation=(heading*Rotation.from_quat(position[:,3:7],scalar_first=True)).as_matrix()
        return local,rotation[:,:2].reshape(-1,6)
    sample=sample_rows(rows)
    xyz, rot=encode(sample)
    _, soles, clearance=sole_markers(sample)
    points=heading.apply((soles.mean(axis=2)-origin).reshape(-1,3)).reshape(-1,2,3)
    curve=np.c_[xyz,rot,sample[:,7:19],clearance.min(axis=2),np.linalg.norm(points[:,0,:2]-points[:,1,:2],axis=1)]
    local,axes=encode(entry)
    grav=Rotation.from_quat(imu,scalar_first=True).as_matrix()[2]
    flat=np.r_[
        np.c_[local,axes,entry[:,7:]].ravel(),
        grav,gyro,joints,speed,
        obs.state,obs.clearance,
        len(rows)*.02,max(0,boundary)*.02,support==0,support==1,
    ]
    value=np.r_[flat,curve.ravel()].astype('f4')
    if value.shape!=(DIM,):
        raise ValueError('Unexpected STOP selector feature layout')
    return value
