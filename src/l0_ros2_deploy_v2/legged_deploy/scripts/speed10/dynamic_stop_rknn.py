"""RK3588 host inference for the dynamic branch and unchanged FP16 baseline."""

from functools import partial
from pathlib import Path
from dataclasses import dataclass, replace
import numpy as np

from fast_stop_timing import accelerate_airborne_reference, airborne_timing_features, retime_lower_body
from fast_stop_timing import LEARNED_TIMING_MIN_DISTANCE_M, wide_retiming_samples, wide_timing_features
from fast_stop_timing import recovery_timing_candidate, retime_recovery
from inbetweener_data import leg_limits, rotation_matrix
from motion_recovery import continue_dance_swing, fast_low_landing, landing_support
from stop_board_inputs import BoardStopDecoder, finish_board_prediction
from stop_dynamic_host import PhasePlayback, board_observation, dynamic_route
from stop_dynamic_host import preserve_swing_clearance, preserve_wide_lateral_stop, ready_for_swing
from scipy.spatial.transform import Rotation
from stop_sole_geometry import sole_markers


PREPARATION_CLEARANCE_M = .019
RELAXED_PREPARATION_SWING_CLEARANCE_M = .030


def decode(first,last,state,endpoints,motion,norm,frames=None):
    memory, logits, phases, context=endpoints(first[None],last[None],state[None])
    n=int(norm['min_frames'])+int(np.argmax(logits)) if frames is None else frames
    m=int(norm['max_frames'])
    if not int(norm['min_frames'])<=n<=m:
        raise ValueError('Invalid STOP duration')
    i=np.arange(m,dtype='f4')
    t=np.minimum(i/(n-1),1.)[None,:,None]
    phase=np.concatenate((t,1-t,np.sin(np.pi*t),np.cos(np.pi*t),np.full_like(t,np.log(n)/np.log(m))),axis=2)
    mean,std=norm['mean'],norm['std']
    base=(1-t)*((first-mean)/std)+t*((last-mean)/std)
    inputs=np.concatenate((base,phase),axis=2)
    bias=np.where(i<n,0.,-200.).astype('f4')[None]
    delta,=motion(inputs,memory.reshape(1,2,-1),bias,context.reshape(1,-1))
    pose=((base+4*t*(1-t)*delta.reshape(1,m,len(first)))*std+mean)[0,:n]
    bounds=leg_limits()
    pose[1:-1,9:]=np.clip(pose[1:-1,9:],bounds[:,0],bounds[:,1])
    pose[0],pose[-1]=first,last
    indices=np.rint(np.asarray(phases).reshape(3)*(n-1)).astype(int)
    return pose,indices


def holdable(reference, stages, side, *, relaxed=False):
    """Require a near-stationary hold with a planted reference support foot."""
    b,touchdown_start,touchdown=map(int,stages)
    if not 4<=b<touchdown_start-2<touchdown-3<len(reference)-5:
        return False
    part=reference[b-2:b+3]
    _,feet,h=sole_markers(part)
    diff=np.diff(part,axis=0)
    anchored=np.linalg.norm(feet[:,side,:,:2].mean(1)-feet[0,side,:,:2].mean(0),axis=1).max()
    clearance = h.min(2)
    swing = clearance[:,1-side].max()
    swing_ok = (swing<=RELAXED_PREPARATION_SWING_CLEARANCE_M if relaxed
                else swing<PREPARATION_CLEARANCE_M)
    return bool(clearance[:,side].max()<PREPARATION_CLEARANCE_M and swing_ok and
                np.min(h)>-.015 and anchored<.008
                and np.linalg.norm(diff[:,:3],axis=1).max()<.0038 and abs(diff[:,7:19]).max()<.024)


@dataclass(frozen=True)
class PlannedStop:
    start: np.ndarray
    lower: np.ndarray
    stages: np.ndarray | None
    support: int | None
    path: str
    swing_speed_limit: float = .14
    swing_ready_ticks: int = 3
    timing_factor: float = 1.
    source_path: str | None = None

    def playback(self, reference, history):
        if self.stages is None:
            return None
        return PhasePlayback(reference, int(self.stages[0]), history, good_ticks=self.swing_ready_ticks)

    def swing_ready(self, observation, reference):
        return self.support is not None and ready_for_swing(
            observation, reference, self.support, speed_limit=self.swing_speed_limit)


class BrakingProfile:
    """Blend a verified preparation into a nearby Decoder prediction before its swing."""
    def __init__(self, path):
        with np.load(path, allow_pickle=False) as arrays:
            self.pose = arrays['pose']
            self.state = arrays['state']
            self.stages = arrays['phases']
            self.timing_factor = float(arrays['timing_factor'].item()) if 'timing_factor' in arrays else 1.
        if (self.pose.ndim != 2 or self.pose.shape[1] != 21 or self.state.shape != (15,)
                or self.stages.shape != (3,) or not np.isfinite(self.pose).all()
                or not np.isfinite(self.state).all()
                or not 1. <= self.timing_factor <= 3.
                or not 4 <= self.stages[0] < self.stages[1] < self.stages[2] < len(self.pose)
                or self.state[13:15].sum() != 1):
            raise ValueError('Invalid braking calibration')
        self.support = int(np.argmax(self.state[13:15]))
        blend = np.clip((np.arange(len(self.pose))-43)/14, 0., 1.)
        self.weight = (.62*(1-blend**2*(3-2*blend)))[:, None]
        self.fraction = np.linspace(0., 1., len(self.pose))[:, None]

    def matches(self, first, last, state):
        if state[13+self.support] <= .5 or not (state[8:10] > .5).all():
            return False
        start_error = first-self.pose[0]
        goal_error = last-self.pose[-1]
        delta = state-self.state
        return bool(np.max(abs(start_error[:9])) <= .015 and np.max(abs(start_error[9:])) <= .025
                    and np.linalg.norm(goal_error[:2]) <= .005 and np.max(abs(goal_error[2:])) <= .02
                    and np.linalg.norm(delta[:2]) <= .035 and np.linalg.norm(delta[3:6]) <= .08)

    def blend(self, predicted, first, last):
        if predicted.shape != self.pose.shape:
            raise ValueError('Braking profile requires matching decoder duration')
        target = self.retarget(first,last)
        return predicted + self.weight*(target-predicted)

    def retarget(self, first, last):
        return self.pose + (1-self.fraction)*(first-self.pose[0]) + self.fraction*(last-self.pose[-1])


class RK3588DynamicStop:
    """Creates candidate lower references. The caller retains WBC/AMP ownership."""
    def __init__(self, baseline, enhanced, *, sonic035000=False):
        from rknnlite.api import RKNNLite
        import json
        self.base=BoardStopDecoder(baseline)
        self.cores=[]
        self.timing=None
        self.recovery_timing=None
        self.wide_timing=None
        folder=Path(enhanced)
        try:
            with np.load(folder/'normalization.npz') as data:
                self.norm=dict(data)
            entry=json.loads((folder/'abi.json').read_text())
            self.short_lateral=bool(entry.get('routing',{}).get('short_lateral_preparation',False))
            profile_path=folder/'braking-profile.npz'
            self.braking_profile=BrakingProfile(profile_path) if profile_path.is_file() else None
            profile_035000=folder/'braking-profile-sonic035000.npz'
            self.braking_035000=BrakingProfile(profile_035000) if sonic035000 and profile_035000.is_file() else None
            for name in ('endpoints','motion'):
                api=RKNNLite()
                self.cores.append(api)
                if api.load_rknn(str(folder/f'{name}.rknn')) or api.init_runtime(core_mask=RKNNLite.NPU_CORE_2, static_shape=True):
                    raise RuntimeError(f'Unable to initialize enhanced {name}')
            if (folder/'airborne-timing.rknn').is_file():
                self.timing=RKNNLite()
                if (self.timing.load_rknn(str(folder/'airborne-timing.rknn'))
                        or self.timing.init_runtime(core_mask=RKNNLite.NPU_CORE_2, static_shape=True)):
                    raise RuntimeError('Unable to initialize airborne STOP timing')
            if (folder/'wide-timing.rknn').is_file():
                normalization=json.loads((folder/'wide-timing-normalization.json').read_text())
                self.wide_centre=np.asarray(normalization['centre'],dtype='f4')
                self.wide_scale=np.asarray(normalization['scale'],dtype='f4')
                self.wide_timing=RKNNLite()
                if (self.wide_timing.load_rknn(str(folder/'wide-timing.rknn'))
                        or self.wide_timing.init_runtime(core_mask=RKNNLite.NPU_CORE_2, static_shape=True)):
                    raise RuntimeError('Unable to initialize wide STOP timing')
            if sonic035000 and (folder/'recovery-timing.rknn').is_file():
                self.recovery_timing=RKNNLite()
                if (self.recovery_timing.load_rknn(str(folder/'recovery-timing.rknn'))
                        or self.recovery_timing.init_runtime(core_mask=RKNNLite.NPU_CORE_2, static_shape=True)):
                    raise RuntimeError('Unable to initialize STOP recovery timing')
                for selector in np.eye(2,dtype='f4'):
                    value,=self._call(self.recovery_timing,selector[None])
                    if np.asarray(value).size!=2:
                        raise ValueError('Invalid STOP recovery timing output shape')
        except BaseException:
            self.close()
            raise

    @staticmethod
    def _call(api,*xs):
        data=api.inference(inputs=[np.ascontiguousarray(x,dtype='f4') for x in xs],data_format=['nchw']*len(xs))
        if data is None or any(not np.isfinite(x).all() for x in data):
            raise ValueError('Invalid enhanced RKNN output')
        return data

    def predict(self,command,imu_wxyz,gyroscope,joints,dq,*,enable_candidate=False,
                relaxed_preparation_boundary=False,allow_box_braking=True,low_landing=False,
                dance_swing=False,box_late_swing=False,limit_squat_pitch=False,
                prepare_fast_squat=False):
        landing_side=None
        if enable_candidate and (low_landing or dance_swing):
            try:
                _, preliminary=board_observation(command,imu_wxyz,gyroscope,joints,dq)
                landing_side=landing_support(preliminary)
                if dance_swing and (landing_side!=1 or preliminary.clearance[0]>.030):
                    landing_side=None
            except ValueError:
                pass
        start,old=self.base.predict(command,imu_wxyz,joints,support_override=landing_side)
        if not enable_candidate:
            return PlannedStop(start,old,None,None,'baseline')
        # The trained model uses measured gyro and encoder-derived estimates.
        # Calibrated load/contact can be supplied separately to the playback gate.
        try:
            board,obs=board_observation(command,imu_wxyz,gyroscope,joints,dq,support_override=landing_side)
        except ValueError:
            return PlannedStop(start,old,None,None,'state_rejected')
        start,first,last,frame=board
        profile=self.braking_035000
        if (allow_box_braking and profile is not None and obs.support==profile.support
                and profile.matches(first,last,obs.state)):
            target=profile.retarget(first,last)
            limits=leg_limits()
            target[1:-1,9:]=np.clip(target[1:-1,9:],limits[:,0],limits[:,1])
            lower,reference=self._reference(target,start,frame)
            if holdable(reference,profile.stages,obs.support):
                return PlannedStop(start,lower,profile.stages,obs.support,'sonic035000_braking',.30,1,
                                   timing_factor=profile.timing_factor)
        fast=self._airborne_plan(board,obs,old)
        if fast is not None:
            return fast
        recovery=self._recovery_plan(start,obs,old)
        if recovery is not None:
            return recovery
        # Box can be pitched forward during the low recovery. Play the gradual
        # standing reference instead of using its upright swing pause there.
        tilt_cos=1.-2.*np.dot(start[4:6],start[4:6])
        if allow_box_braking and tilt_cos<.9063 and (obs.state[8:10]>.5).all():
            return PlannedStop(start,old,None,obs.support,'tilted_baseline')
        planned=self._guarded_plan(board,obs,old,relaxed_preparation_boundary)
        if planned.stages is not None:
            # Keep the pelvis moving through a low vertical recovery instead of holding a swing pose.
            if start[2]<.365 and obs.state[2]>.30:
                return PlannedStop(start,old,None,obs.support,'rising_baseline')
            descending_to_kneel = start[2]<.425 and obs.state[2]<-.10 and min(start[10],start[16])>1.15
            rising_from_low = (start[2]<.40 and obs.state[2]>.30) or (
                start[2]<.432 and obs.state[2]>.25 and max(start[10],start[16])>1.20)
            backward_box_transfer = False
            if allow_box_braking and obs.state[0]<-.11:
                _, feet, _ = sole_markers(np.stack((first,last)))
                swing = feet[:,1-obs.support,:,:2].mean(axis=1)
                dx,dy = swing[1]-swing[0]
                backward_box_transfer = dx>.28 and abs(dy)<.07
            if descending_to_kneel or rising_from_low or backward_box_transfer:
                continuous=PlannedStop(start,old,None,obs.support,'continuous_recovery')
                return replace(self._wide_plan(continuous,obs),path=continuous.path)
        if (box_late_swing and planned.stages is None and obs.support==0
                and .395<=start[2]<=.465 and obs.state[8]>.5
                and 2.5<=np.linalg.norm(obs.state[3:6])<=3.5
                and .50<=start[10]<=1.00 and 1.15<=start[16]<=1.75):
            box_plan=self._wide_plan(planned,obs,fixed_factor=1.2)
            if box_plan is not planned:
                return replace(box_plan,path='box511_stance_recovery')
        if landing_side is None:
            timed=self._wide_plan(planned,obs)
        elif dance_swing:
            timed=continue_dance_swing(planned,landing_side)
        else:
            timed=fast_low_landing(planned,landing_side)
        limit_pitch=limit_squat_pitch or (prepare_fast_squat and timed.timing_factor==1.)
        return self._stabilize_kneeling_rise(timed,obs,limit_squat_pitch=limit_pitch)

    @staticmethod
    def _stabilize_kneeling_rise(planned, obs, *, limit_squat_pitch=False):
        start, support, state = planned.start, planned.support, obs.state
        if (planned.path not in ('baseline','wide_fast') or planned.stages is not None or
                support not in (0,1) or state[8+support]<=.5 or start[2]>=.345 or
                min(start[10],start[16])<1.55 or np.linalg.norm(state[:2])>=.15 or
                abs(state[2])>=.10 or np.linalg.norm(state[3:6])>=1.25):
            return planned
        start_rotation=Rotation.from_quat(start[3:7],scalar_first=True).as_matrix()
        if start_rotation[2,0]>-.20 or len(planned.lower)<3:
            return planned
        # Correct the forward lean at the start of the rise while preserving the
        # stance sole's XY, its clearance, and the original AMP endpoint.
        lower=planned.lower.copy()
        phase=np.minimum(np.arange(len(lower))/min(36,len(lower)-1),1.)
        # In these deep squats the full upright correction can move the
        # center of mass behind the heel before the legs extend.
        correction_degrees=8. if limit_squat_pitch else 20.
        pitch=-np.deg2rad(correction_degrees)*np.sin(np.pi*phase)**2
        correction=Rotation.from_rotvec(np.c_[np.zeros_like(pitch),pitch,np.zeros_like(pitch)])
        lower[:,3:9]=(Rotation.from_matrix(rotation_matrix(lower))*correction).as_matrix()[:,:2].reshape(-1,6)
        _,reference,ref_clearance=sole_markers(planned.lower)
        _,adjusted,new_clearance=sole_markers(lower)
        delta=reference[:,support].mean(1)-adjusted[:,support].mean(1)
        before=ref_clearance.min(axis=2)
        after=new_clearance.min(axis=2)
        delta[:,2]=np.maximum(before[:,support]-after[:,support],(np.minimum(0.,before)-after).max(axis=1))
        lower[:,:3]+=delta
        lower[[0,-1]]=planned.lower[[0,-1]]
        return replace(planned,lower=lower,path='kneel_supported_recovery',source_path=planned.path)

    def _recovery_plan(self,start,obs,lower):
        if self.recovery_timing is None:
            return None
        mode=recovery_timing_candidate(start,obs)
        if mode is None:
            return None
        selector=(np.arange(2)==mode).astype('f4')[None]
        values,=self._call(self.recovery_timing,selector)
        factor,preparation=np.asarray(values).reshape(-1)
        factor=float(np.clip(factor,1.2,3.2))
        preparation=int(np.clip(round(float(preparation)),4,30))
        mat=Rotation.from_quat(start[3:7],scalar_first=True).as_matrix()
        first=np.r_[start[:3],mat[:2].ravel(),start[7:19]]
        reference=np.vstack((first,lower))
        updated=retime_recovery(reference,mode,obs.support,factor,preparation)
        if len(updated)==len(reference):
            return None
        path='landing_fast' if mode==0 else 'squat_rise_fast'
        return PlannedStop(start,updated[1:],None,obs.support,path,timing_factor=factor)

    def _guarded_plan(self, board, obs, old, relaxed_preparation_boundary):
        start,first,last,frame=board
        raw=np.c_[old[:,:3],Rotation.from_matrix(rotation_matrix(old)).as_quat(scalar_first=True),
                  old[:,9:],np.repeat(start[None,19:],len(old),axis=0)]
        baseline=np.vstack((start,raw))
        if not dynamic_route(obs,baseline,first,last,short_lateral_preparation=self.short_lateral):
            return PlannedStop(start,old,None,obs.support,'baseline')
        if preserve_wide_lateral_stop(obs,first,last):
            return PlannedStop(start,old,None,obs.support,'wide_lateral_bypass')
        cores=tuple(partial(self._call,core) for core in self.cores)
        profile=self.braking_profile
        if profile is not None and profile.matches(first,last,obs.state):
            sequence,_=decode(first,last,obs.state,*cores,self.norm,frames=len(profile.pose))
            corrected=profile.blend(sequence,first,last)
            lower,planned=self._reference(corrected,start,frame)
            if (holdable(planned,profile.stages,obs.support)
                    and not preserve_swing_clearance(baseline,planned,obs.support)):
                return PlannedStop(start,lower,profile.stages,obs.support,'dynamic_braking',.30,1)
        sequence,stages=decode(first,last,obs.state,*cores,self.norm)
        lower,planned=self._reference(sequence,start,frame)
        if preserve_swing_clearance(baseline,planned,obs.support):
            return PlannedStop(start,old,None,obs.support,'swing_clearance_rejected')
        if not holdable(planned,stages,obs.support,relaxed=relaxed_preparation_boundary):
            return PlannedStop(start,old,None,obs.support,'boundary_rejected')
        return PlannedStop(start,lower,stages,obs.support,'dynamic')

    def _wide_plan(self, planned, obs, *, fixed_factor=None):
        if self.wide_timing is None:
            return planned
        reference,feature=self.wide_input(planned,obs)
        if feature is None:
            return planned
        x,span=feature
        if fixed_factor is not None:
            return self.retime_wide_plan(planned,obs,reference,span,fixed_factor)
        factor=float(np.interp(x[2],[.16,.20,.40,.70],[1.2,1.35,2.0,2.6]))
        factor=round(factor*20)/20
        if x[1]>=LEARNED_TIMING_MIN_DISTANCE_M:
            norm=(x-self.wide_centre)/self.wide_scale
            confidence_pair,=self._call(self.wide_timing,norm[None])
            value,confidence=np.ravel(confidence_pair)
            if confidence>=.65:
                # Preserve the same frame rounding in FP16 as in the timing trials.
                factor=float(np.clip(round((1.+value/confidence)*20)/20,1.2,3.))
        compressed=self.retime_wide_plan(planned,obs,reference,span,factor)
        if compressed is planned and factor>1.2:
            return self.retime_wide_plan(planned,obs,reference,span,1.2)
        return compressed

    @staticmethod
    def wide_input(planned, obs):
        mat=Rotation.from_quat(planned.start[3:7],scalar_first=True).as_matrix()
        first=np.r_[planned.start[:3],mat[:2].ravel(),planned.start[7:19]]
        reference=np.vstack((first,planned.lower))
        boundary=None if planned.stages is None else int(planned.stages[0])
        return reference,wide_timing_features(reference,obs,boundary)

    @staticmethod
    def retime_wide_plan(planned, obs, reference, span, factor):
        samples=wide_retiming_samples(len(reference),span,factor)
        adjusted=retime_lower_body(reference,samples)
        stages=planned.stages
        if stages is not None:
            stages=np.rint(np.interp(stages,samples,np.arange(len(samples)))).astype(int)
            full=RK3588DynamicStop._full_reference(planned.start,adjusted[1:])
            if not holdable(full,stages,obs.support):
                return planned
        return replace(planned,lower=adjusted[1:],stages=stages,path='wide_fast',
                       source_path=planned.path,timing_factor=factor)

    def _airborne_plan(self, board, obs, lower):
        if self.timing is None:
            return None
        features=airborne_timing_features(board,obs)
        if features is None:
            return None
        value,=self._call(self.timing,features[None])
        factor=float(np.clip(np.asarray(value).item(),1.,4.2))
        if factor<=1.1:
            return None
        start=board[0]
        mat=Rotation.from_quat(start[3:7],scalar_first=True).as_matrix()
        first=np.r_[start[:3],mat[:2].ravel(),start[7:19]]
        faster=accelerate_airborne_reference(np.vstack((first,lower)),obs.support,factor)
        if len(faster)>=len(lower)+1:
            return None
        return PlannedStop(start,faster[1:],None,obs.support,'airborne_fast',timing_factor=factor)

    @staticmethod
    def _reference(sequence,start,frame):
        lower=finish_board_prediction(sequence,len(sequence),frame)
        return lower,RK3588DynamicStop._full_reference(start,lower)

    @staticmethod
    def _full_reference(start,lower):
        planned=np.c_[lower[:,:3],Rotation.from_matrix(rotation_matrix(lower)).as_quat(scalar_first=True),
                      lower[:,9:],np.repeat(start[None,19:],len(lower),axis=0)]
        return np.vstack((start,planned))

    def close(self):
        if self.recovery_timing is not None:
            self.recovery_timing.release()
            self.recovery_timing=None
        if self.wide_timing is not None:
            self.wide_timing.release()
            self.wide_timing=None
        if self.timing is not None:
            self.timing.release()
            self.timing=None
        for core in self.cores:
            core.release()
        self.cores.clear()
        self.base.close()
