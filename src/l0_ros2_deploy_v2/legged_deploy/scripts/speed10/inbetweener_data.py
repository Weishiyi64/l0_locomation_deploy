"""Adapt repository labels and reference poses to the endpoint-conditioned decoder."""

import csv
from functools import lru_cache
import hashlib
import json
from pathlib import Path
from xml.etree import ElementTree

import numpy as np

from paths import OUT, ROOT

DATA = OUT.parent
SOURCE = DATA/'upright_interpolation_v1'
STOP_MANIFEST = DATA/'upright_stop_v2/training_manifest_extended.csv'
DECODER_MANIFEST = STOP_MANIFEST.with_name('training_manifest_decoder.csv')
MIN_FRAMES = 10
MAX_FRAMES = 228  # 227 control intervals plus the frame at the STOP event.
ACTION_DIM = 21


@lru_cache(maxsize=1)
def leg_limits():
    names = json.loads((SOURCE/'amp1124_stand.json').read_text())['joint_names'][:12]
    model = ElementTree.parse(ROOT/'l0_v5_description/mjcf/l0_base_hip_collision_split_experimental.xml')
    bounds = [model.find(f".//joint[@name='{name}']").attrib['range'].split() for name in names]
    return np.asarray(bounds,dtype=np.float32)


def rotation_matrix(pose):
    first = pose[..., 3:6]
    first = first / np.linalg.norm(first, axis=-1, keepdims=True)
    second = pose[..., 6:9]
    second = second - (first*second).sum(axis=-1, keepdims=True)*first
    second = second / np.linalg.norm(second, axis=-1, keepdims=True)
    return np.stack((first, second, np.cross(first, second)), axis=-2)


def change_frame(poses, rotation, origin, *, inverse=False):
    poses = np.asarray(poses, dtype=np.float32)
    result = poses.copy()
    if inverse:
        result[..., :3] = poses[..., :3] @ rotation + origin
        matrices = rotation.T @ rotation_matrix(poses)
    else:
        result[..., :3] = (poses[..., :3] - origin) @ rotation.T
        matrices = rotation @ rotation_matrix(poses)
    result[..., 3:9] = matrices[..., :2, :].reshape(result.shape[:-1] + (6,))
    return result


def reference_frame(first):
    matrix = rotation_matrix(first)
    yaw = np.arctan2(matrix[1,0], matrix[0,0])
    c, s = np.cos(yaw), np.sin(yaw)
    rotation = np.array([[c,s,0],[-s,c,0],[0,0,1]], dtype=np.float32)
    origin = np.array([first[0],first[1],0], dtype=np.float32)
    return rotation, origin


@lru_cache(maxsize=1)
def amp_pose():
    from scipy.spatial.transform import Rotation

    record = json.loads((SOURCE/'amp1124_stand.json').read_text())['representative_frame']
    rotation = Rotation.from_quat(record['pelvis_quat_xyzw'])
    tilt = Rotation.from_euler('z', -rotation.as_euler('ZYX')[0])*rotation
    return np.asarray([0, 0, record['pelvis_pos_m'][2],
                       *tilt.as_matrix()[:2].ravel(), *record['q_stand_rad'][:12]], dtype=np.float32)


def stop_endpoints(reference):
    rotation, origin = reference_frame(reference)
    return change_frame(reference, rotation, origin), amp_pose().copy(), rotation, origin


def stop_motion(reference, future):
    """Express the unmodified teacher, including its real terminal pose, in the STOP frame."""
    rotation, origin = reference_frame(reference)
    return change_frame(np.vstack((reference,future)),rotation,origin)


class MotionBank:
    """Keep native 50 Hz trajectories in a contiguous array with one slice per sample."""

    def __init__(self, motion, contact, lengths, *, duration_supervised=None):
        self.motion = motion
        self.contact = contact
        self.lengths = np.asarray(lengths, dtype=np.int64)
        self.duration_supervised = (np.ones(len(self.lengths),dtype=bool) if duration_supervised is None
                                    else np.asarray(duration_supervised,dtype=bool))
        self.offsets = np.r_[0, np.cumsum(self.lengths)]
        self.board_endpoints = None
        self.runtime_endpoints = None
        if (self.offsets[-1]!=len(motion) or contact.shape!=(len(motion),2)
                or self.duration_supervised.shape!=self.lengths.shape or not np.isfinite(motion).all()):
            raise ValueError('Motion data must be finite and match its window lengths')
        if self.lengths.min() < MIN_FRAMES or self.lengths.max() > MAX_FRAMES:
            raise ValueError('Window length is outside the configured frame range')

    @property
    def endpoints(self):
        return self.motion[self.offsets[:-1]], self.motion[self.offsets[1:]-1]

    def __len__(self):
        return len(self.lengths)


def ordinary_bank(split, selection=None):
    index = SOURCE/'shards.csv'
    with index.open() as stream:
        shards = [row for row in csv.DictReader(stream)
                  if row['task']=='between' and row['split']==split]
    masks = None
    if selection is not None:
        metadata = json.loads(selection.with_name('ordinary-ready.json').read_text())
        if hashlib.sha256(index.read_bytes()).hexdigest()!=metadata['source_index_sha256']:
            raise ValueError('Ordinary selection belongs to a different shard index')
        with np.load(selection,allow_pickle=False) as archive:
            masks = {row['file']:archive[Path(row['file']).stem] for row in shards}
        for row in shards:
            mask = masks[row['file']]
            if mask.dtype!=bool or mask.shape!=(int(row['windows']),):
                raise ValueError(f"Invalid ordinary mask for {row['file']}")
            row['windows'] = int(mask.sum())
            row['label_frames'] = metadata['kept_frames'][Path(row['file']).stem]
    size = sum(int(row['windows'])+int(row['label_frames']) for row in shards)
    motion = np.empty((size,ACTION_DIM), dtype=np.float32)
    contacts = np.empty((size,2), dtype=bool)
    lengths = []
    cursor = 0
    for shard in shards:
        with np.load(SOURCE/shard['file'], allow_pickle=False) as archive:
            history = archive['x_hist'][:, -1]
            first = np.column_stack((history[:, :9], history[:, 15:27]))
            future = archive['y']
            future_contacts = archive['contact']
            offsets = archive['offsets']
        selected = (np.arange(len(first)) if masks is None else np.flatnonzero(masks[shard['file']]))
        lengths.extend(np.diff(offsets)[selected]+1)
        for i in selected:
            start,end = offsets[i:i+2]
            last = cursor+1+end-start
            motion[cursor] = first[i]
            motion[cursor+1:last] = future[start:end]
            contacts[cursor] = history[i,-2:] > .5
            contacts[cursor+1:last] = future_contacts[start:end]
            cursor = last
    if cursor!=size:
        raise ValueError('Ordinary selection frame count differs from its index')
    return MotionBank(motion, contacts, lengths)


def decoder_stop_manifest():
    return DECODER_MANIFEST if DECODER_MANIFEST.is_file() else STOP_MANIFEST


def stop_bank(split, manifest=None, *, board_stop_goals=False):
    path = manifest if manifest is not None else decoder_stop_manifest()
    with path.open() as stream:
        rows = [row for row in csv.DictReader(stream) if row['split']==split]
    poses, contacts, endpoints, runtime_endpoints = [], [], [], []
    if board_stop_goals:
        from stop_board_inputs import prepare_board_inputs
        from stop_sole_geometry import place_amp_over_support
    for row in rows:
        with np.load(DATA/row['label'], allow_pickle=False) as archive:
            future = archive['y']
            if len(future) != int(row['n_ref']):
                raise ValueError(f'Label duration differs from manifest: {row["label"]}')
            contact = archive['contact']
            if contact.shape!=(len(future),2):
                raise ValueError(f'Contact duration differs from motion: {row["label"]}')
            motion = stop_motion(archive['reference_at_stop'], future)
            poses.append(motion)
            contacts.append(np.vstack((archive['x_hist'][-1,-2:] > .5,contact.astype(bool))))
            if board_stop_goals:
                first, last = motion[[0,-1]]
                if 'board_command' in archive and 'board_measurement' in archive:
                    measured = archive['board_measurement']
                    _, observed, goal, _ = prepare_board_inputs(archive['board_command'], measured[3:7], measured[7:])
                    # A bad splice or a different support-side target would teach a conflicting path.
                    if abs(observed[2]-first[2])<.04 and np.max(abs(observed[9:]-first[9:]))<.06:
                        first = observed
                else:
                    observed = first
                    goal,_ = place_amp_over_support(first,amp_pose())
                same_destination = (np.linalg.norm(goal[:2]-last[:2])<.025
                                    and np.linalg.norm(goal[3:9]-last[3:9])<.24
                                    and np.max(abs(goal[9:]-last[9:]))<.18)
                endpoints.append(np.stack((first,goal if same_destination else last)))
                runtime_endpoints.append(np.stack((observed,goal)))
    bank = MotionBank(np.concatenate(poses),np.concatenate(contacts),[len(pose) for pose in poses],
                      duration_supervised=[not row['kind'].startswith('retime_') for row in rows])
    if board_stop_goals:
        bank.board_endpoints = np.stack(endpoints)
        bank.runtime_endpoints = np.stack(runtime_endpoints)
        teacher = np.stack(bank.endpoints,axis=1)
        bank.board_goal_count = int(np.any(abs(bank.board_endpoints[:,1]-teacher[:,1])>1e-6,axis=1).sum())
        bank.board_start_count = int(np.any(abs(bank.board_endpoints[:,0]-teacher[:,0])>1e-6,axis=1).sum())
    return bank


def batch_windows(*selections):
    lengths = np.concatenate([bank.lengths[indices] for bank, indices in selections])
    padded = np.zeros((len(lengths), lengths.max(), ACTION_DIM), dtype=np.float32)
    contact = np.zeros((len(lengths), lengths.max(), 2), dtype=bool)
    row = 0
    for bank, indices in selections:
        for i in indices:
            span = slice(bank.offsets[i],bank.offsets[i+1])
            padded[row, :lengths[row]] = bank.motion[span]
            contact[row, :lengths[row]] = bank.contact[span]
            row += 1
    return padded, lengths, contact
