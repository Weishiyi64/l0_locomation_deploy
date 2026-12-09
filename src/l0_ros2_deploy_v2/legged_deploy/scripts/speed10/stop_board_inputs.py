"""Host-side preparation and reconstruction for the causal 21-D STOP decoder."""
import numpy as np
from scipy.spatial.transform import Rotation

from inbetweener_data import change_frame, stop_endpoints
from stop_sole_geometry import lock_support_height, place_amp_over_support, sole_markers


def observed_stop_start(command, imu_wxyz, joint_position):
    """Reconstruct a 28-D start in command coordinates from one synchronized board sample.

    command is the current 50 Hz WBC row, joint_position is the absolute WBC-order
    encoder vector in radians. The floor estimate uses commanded sole clearance
    (including aerial starts) and the measured leg configuration.
    """
    command,imu,joints=(np.asarray(x,dtype=np.float64) for x in (command,imu_wxyz,joint_position))
    if (command.shape!=(28,) or imu.shape!=(4,) or joints.shape!=(21,)
            or not all(np.isfinite(x).all() for x in (command,imu,joints))):
        raise ValueError('Expected finite WBC command[28], IMU wxyz[4], absolute joints[21]')
    measured=Rotation.from_quat(imu,scalar_first=True)
    commanded=Rotation.from_quat(command[3:7],scalar_first=True)
    yaw=lambda r: np.arctan2(r.as_matrix()[1,0],r.as_matrix()[0,0])
    attitude=Rotation.from_euler('z',yaw(commanded)-yaw(measured))*measured
    pose=np.r_[command[:3],attitude.as_quat(scalar_first=True),joints]
    _,_,clearance=sole_markers(np.stack((command,pose)))
    pose[2]+=max(0.,clearance[0].min())-clearance[1].min()
    return pose


def prepare_board_inputs(command, imu_wxyz, joint_position, *, support_override=None):
    start=observed_stop_start(command,imu_wxyz,joint_position)
    attitude=Rotation.from_quat(start[3:7],scalar_first=True).as_matrix()
    observed=np.r_[start[:3],attitude[:2].ravel(),start[7:19]].astype(np.float32)
    first,nominal,rotation,origin=stop_endpoints(observed)
    last,support=place_amp_over_support(first,nominal,support_override=support_override)
    return start,first,last,(rotation,origin,support)


def finish_board_prediction(motion, length, frame):
    rotation,origin,support=frame
    size=int(np.asarray(length).item())
    poses=np.asarray(motion,dtype=np.float32).reshape(-1,21)
    if not 2<=size<=len(poses) or not np.isfinite(poses[:size]).all():
        raise ValueError('Invalid decoder length or trajectory')
    sequence=change_frame(poses[:size],rotation,origin,inverse=True)
    return lock_support_height(sequence,support)[1:]


def decode_board_cores(first, last, endpoints, motion, normalization):
    """Fixed-shape FP16 neural graphs; phase, limits and output length on host."""
    from inbetweener_data import leg_limits
    mean,std=normalization['mean'],normalization['std']
    maximum=int(normalization['max_frames'])
    memory,logits=endpoints(first[None],last[None])
    length=int(normalization['min_frames'])+int(np.argmax(logits))
    if not 2<=length<=maximum:
        raise ValueError('Invalid predicted length')
    i=np.arange(maximum,dtype=np.float32)
    t=np.minimum(i/(length-1),1.)[None,:,None]
    phase=np.concatenate((t,1-t,np.sin(np.pi*t),np.cos(np.pi*t),np.full_like(t,np.log(length)/np.log(maximum))),axis=2)
    baseline=(1-t)*((first-mean)/std)+t*((last-mean)/std)
    inputs=np.concatenate((baseline,phase),axis=2)
    bias=np.where(i<length,0.,-200.).astype(np.float32)[None]
    delta,=motion(inputs,memory.reshape(1,2,-1),bias)
    sequence=((baseline+4*t*(1-t)*delta.reshape(1,maximum,len(first)))*std+mean)[0,:length]
    bounds=leg_limits()
    sequence[1:-1,9:]=np.clip(sequence[1:-1,9:],bounds[:,0],bounds[:,1])
    sequence[0],sequence[-1]=first,last
    return sequence


class BoardStopDecoder:
    """RK3588 STOP inference, using the two FP16 neural cores and local sole geometry."""
    def __init__(self,folder):
        from pathlib import Path
        from rknnlite.api import RKNNLite
        self.engines=[]
        folder=Path(folder)
        with np.load(folder/'normalization.npz',allow_pickle=False) as data:
            self.norm=dict(data)
        try:
            for name in ('endpoints','motion'):
                api=RKNNLite()
                self.engines.append(api)
                if api.load_rknn(str(folder/(name+'.rknn'))) or api.init_runtime(core_mask=RKNNLite.NPU_CORE_2, static_shape=True):
                    raise RuntimeError(f'Failed to initialize {name} on RK3588')
        except BaseException:
            self.close()
            raise

    def predict(self,command,imu_wxyz,joint_position,*,support_override=None):
        start,first,last,frame=prepare_board_inputs(command,imu_wxyz,joint_position,support_override=support_override)
        def run(api,*args):
            values=api.inference(inputs=[np.ascontiguousarray(x,dtype=np.float32) for x in args],
                                 data_format=['nchw']*len(args))
            if values is None or not all(np.isfinite(x).all() for x in values):
                raise ValueError('Invalid NPU output')
            return values
        from functools import partial
        pose=decode_board_cores(first,last,*(partial(run,api) for api in self.engines),self.norm)
        return start,finish_board_prediction(pose,len(pose),frame)

    def close(self):
        for api in self.engines:
            api.release()
        self.engines.clear()
