#!/usr/bin/env python3
"""Run the packaged STOP FP16 runtime on a private socket owned by the WBC worker."""
import json
import os
from pathlib import Path
import sys

# Keep library diagnostics off the full-duplex protocol.
reply = os.fdopen(os.dup(sys.stdout.fileno()), 'w', encoding='utf-8', buffering=1)
os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
os.environ['OPENBLAS_NUM_THREADS'] = '1'
os.environ['OMP_NUM_THREADS'] = '1'

root = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(root/'enhanced/scripts/upright_stop'))

import numpy as np
from scipy.spatial.transform import Rotation

from dynamic_stop_rknn import RK3588DynamicStop
from inbetweener_data import rotation_matrix
from kneeling_source import complete_source_rise, complete_source_rows, smooth_anchored_rise
from motion_recovery import RISES, box_stance_transfer, original_rise, pin_stance_sole
from rise_balance import accelerate_squat_rise, balance_rise, deep_squat_recovery
from stop_dynamic_host import board_observation, ready_for_swing


SQUAT_RISE_SPEED = 1.5
SQUAT_RISE_SPEED_BY_MOTION = {'L0_sad_1': 1.45, 'L0_fear_7_A': 1.8}
DEEP_SQUAT_PITCH_LIMIT = frozenset(('L0_sad_1','L0_fear_7_A','L0_crouch'))


def compose(plan, entry, standing, stationary):
    lower = plan.lower
    quats = Rotation.from_matrix(rotation_matrix(lower)).as_quat(scalar_first=True)
    lower = np.vstack((plan.start[:19], np.c_[lower[:,:3], quats, lower[:,9:]]))
    previous, _, following = entry[:,19:]
    start = plan.start[19:]
    finish = standing[12:]
    delta = following-previous
    if stationary:
        u = np.linspace(0.,1.,31)[:,None]
        upper = start+(3*u*u-2*u**3)*(finish-start)+u*(1-u)**2*.60*delta/.04
    else:
        u = np.linspace(0.,1.,5)[:,None]
        a = 2*(u-6*u**3+8*u**4-3*u**5)
        b = 8*u*u*(1-u)**3
        brake = start+a*delta+b*(following+previous-2*start)
        count = int(min(394,np.ceil(max(.8,float(np.max(abs(plan.start[7:]-standing)))*.85)/.02)))
        u = np.linspace(0.,1.,count+1)[:,None]
        upper = np.vstack((brake,start+u**3*(10-15*u+6*u*u)*(finish-start)))
    grid=np.arange(max(len(lower),len(upper)))
    return np.c_[lower[np.minimum(grid,len(lower)-1)],upper[np.minimum(grid,len(upper)-1)]]


def request(model, standing, msg):
    if msg[0]=='plan':
        _,entry,imu,gyro,joints,velocity,stationary,box_braking,*context=msg
        motion_id,frame=context if context else ('',-1)
        entry=np.asarray(entry,dtype=float)
        if entry.shape!=(3,28) or not np.isfinite(entry).all():
            raise ValueError('Invalid STOP entry')
        low_landing=motion_id=='L0_caipanwu_A' and 140<=frame<=145
        dance_swing=motion_id=='L0_caipanwu_A' and frame==138
        box_late_swing=motion_id=='L0_box_1_A' and frame==511
        plan=model.predict(entry[1],imu,gyro,joints,velocity,enable_candidate=True,
                           allow_box_braking=box_braking is True,low_landing=low_landing,
                           dance_swing=dance_swing,box_late_swing=box_late_swing,
                           limit_squat_pitch=motion_id in DEEP_SQUAT_PITCH_LIMIT,
                           prepare_fast_squat=motion_id not in RISES)
        profiles=root/'enhanced/original-rises.npz'
        rise,source=complete_source_rise(plan,entry[1],motion_id,profiles,frame=frame)
        rows=None if source is None else complete_source_rows(compose(rise,entry,standing,bool(stationary)),
                                                             source,standing)
        if rows is None:
            plan=original_rise(plan,entry,motion_id,frame,profiles)
            rows=compose(plan,entry,standing,bool(stationary))
        else:
            plan=rise
        if plan.path in ('original_kneel_rise','box511_stance_recovery') or (
                motion_id=='L0_Approve_19_x2' and frame==98
                and plan.support==0 and plan.stages is None):
            rows=pin_stance_sole(rows,0)
        if motion_id=='L0_Approve_19_x2' and plan.path in ('complete_source_rise','original_kneel_rise'):
            sigma=2.2 if plan.path=='complete_source_rise' else 1.8
            rows=smooth_anchored_rise(rows,sigma)
            if plan.path=='complete_source_rise':
                rows=balance_rise(rows,kneeling=True)
        elif motion_id=='L0_Thanks_20' and plan.path=='complete_source_rise':
            rows=smooth_anchored_rise(rows,1.4)
        if plan.path=='box511_stance_recovery':
            rows=box_stance_transfer(rows)
        kneeling_tracker=motion_id in RISES and (
            plan.path in ('complete_source_rise','original_kneel_rise','kneel_supported_recovery')
            or (entry[1,2]<.435 and max(entry[1,10],entry[1,16])>1.10))
        stage=-1 if plan.stages is None else int(plan.stages[0])
        path=plan.path
        lower_frames=len(plan.lower)+1
        timing_factor=plan.timing_factor
        if not kneeling_tracker and deep_squat_recovery(rows,path,stage):
            descending=entry[2,2]-entry[0,2] < -.0036
            rows=balance_rise(rows,kneeling=False,descending=descending)
            if timing_factor==1. and stage<0:
                speed=SQUAT_RISE_SPEED_BY_MOTION.get(motion_id,SQUAT_RISE_SPEED)
                rows,lower_frames,timing_factor=accelerate_squat_rise(rows,lower_frames,speed)
            path='deep_squat_rise'
        return dict(rows=rows.tolist(), lower_frames=lower_frames, boundary=stage,
                    support=-1 if plan.support is None else int(plan.support),
                    gate_speed=plan.swing_speed_limit, gate_ticks=plan.swing_ready_ticks,
                    path=path, timing_factor=timing_factor, kneeling_tracker=bool(kneeling_tracker))
    if msg[0]=='gate':
        _,command,imu,gyro,joints,velocity,boundary,side,limit,yoga_gate,*options=msg
        if len(options)>2:
            raise ValueError('Invalid Speed10 gate request')
        _,obs=board_observation(command,imu,gyro,joints,velocity,support=side)
        return dict(ready=bool(ready_for_swing(obs,np.asarray(boundary,dtype=float),side,
                                              speed_limit=limit,yoga_gate=yoga_gate is True,
                                              allow_unloaded_swing=bool(options) and options[0] is True,
                                              allow_settled_mismatch=len(options)==2 and options[1] is True)))
    raise ValueError('Unknown Speed15 operation')


def send(data):
    print(json.dumps(data,ensure_ascii=True,allow_nan=False,separators=(',',':')),file=reply,flush=True)


def main():
    model=None
    selector_engine=None
    try:
        from rknnlite.api.rknn_runtime import RKNNRuntime

        package_root=Path(__file__).resolve().parents[1]
        runtime=package_root/'third_party/rknn_runtime/lib/librknnrt.so'
        if not runtime.is_file():
            runtime=package_root/'librknnrt.so'
        runtime=runtime.resolve(strict=True)
        if not callable(getattr(RKNNRuntime,'_get_rknn_api_lib_path',None)):
            raise RuntimeError('RKNNLite cannot select the packaged Speed10 runtime')
        # This RKNNLite build resolves an absolute system path and ignores LD_LIBRARY_PATH.
        RKNNRuntime._get_rknn_api_lib_path=lambda _: str(runtime)
        print(f'Speed10 RKNN runtime: {runtime}',file=sys.stderr,flush=True)
        amp=root/'enhanced/data/upright_interpolation_v1/amp1124_stand.json'
        standing=np.asarray(json.loads(amp.read_text())['representative_frame']['q_stand_rad'])
        # Use the recovery profiles calibrated with 035000 for every deployed WBC.
        model=RK3588DynamicStop(root/'baseline',root/'enhanced',sonic035000=True)
        with np.load(root/'sensor-fixtures.npz',allow_pickle=False) as fixtures:
            for case in ('real-018','real-014'):
                x=fixtures[case]
                model.predict(x[:28],x[28:32],x[32:35],x[35:56],x[56:77],enable_candidate=True)
        repair=None
        repair_mode=os.getenv('L0_STOP_SELECTIVE_REPAIR','active')
        if repair_mode in ('shadow','active'):
            try:
                from stop_repair_policy import from_rknn
                repair,selector_engine=from_rknn(root/'selective_repair',repair_mode,
                    lambda event:print('Speed10 selective repair '+json.dumps(event),file=sys.stderr,flush=True))
            except (OSError,RuntimeError,ValueError,ImportError) as error:
                print(f'Speed10 repair unavailable, using delivered STOP: {error}',file=sys.stderr,flush=True)
        send({'ok':True})
        for row in sys.stdin:
            try:
                if len(row)>8192:
                    raise ValueError('Oversized Speed15 request')
                message=json.loads(row)
                if repair is None:
                    result=request(model,standing,message)
                else:
                    result=repair.request(request,model,standing,message)
                send(dict(ok=True,**result))
            except Exception as exc:
                send(dict(ok=False,error=str(exc)[:400]))
    except Exception as exc:
        send(dict(ok=False,error=str(exc)[:400]))
    finally:
        if selector_engine is not None:
            selector_engine.release()
        if model is not None:
            model.close()


if __name__=='__main__':
    main()
