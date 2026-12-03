"""NumPy forward kinematics for the MJCF sole capsules, in WBC joint order."""

from functools import lru_cache
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from inbetweener_data import rotation_matrix

SIDES = ('left', 'right')
LEG = ('hip_pitch', 'hip_roll', 'hip_yaw', 'knee', 'ankle_pitch', 'ankle_roll')
MODEL = Path(__file__).resolve().parents[2]/'l0_v5_description/mjcf/l0_base_hip_collision_split_experimental.xml'


@lru_cache(maxsize=1)
def geometry(model=MODEL):
    robot = ET.parse(model)
    chains = []
    points = []
    for side in SIDES:
        chain = []
        for joint in LEG:
            body = robot.find(f".//body[@name='{side}_{joint}_link']")
            hinge = body.find('joint')
            assert hinge.get('pos','0 0 0') == '0 0 0' and float(hinge.get('ref','0')) == 0
            chain.append((np.fromstring(body.get('pos'), sep=' '),
                          Rotation.from_quat(np.fromstring(body.get('quat','1 0 0 0'), sep=' '),
                                             scalar_first=True).as_matrix(),
                          np.fromstring(hinge.get('axis'), sep=' ')))
        chains.append(chain)
        points.append([np.fromstring(g.get('fromto'), sep=' ')
                       for g in body.findall("geom[@class='foot_capsule']")])
    radius = float(robot.find(".//default[@class='foot_capsule']/geom").get('size'))
    return chains, np.asarray(points).reshape(2, 8, 3), radius


def leg_kinematics(root, orientation, joints, model=MODEL):
    """Return frame positions and rotations of all six joints of each leg."""
    chains, _, _ = geometry(model)
    positions, rotations = [], []
    for side, chain in enumerate(chains):
        p, r = root, orientation
        position, rotation = [], []
        for i, (offset, fixed, axis) in enumerate(chain):
            p = p + r @ offset
            r = r @ fixed @ Rotation.from_rotvec(joints[:, 6*side+i, None]*axis).as_matrix()
            position.append(p)
            rotation.append(r)
        positions.append(np.stack(position, axis=1))
        rotations.append(np.stack(rotation, axis=1))
    return np.stack(positions, axis=1), np.stack(rotations, axis=1)


def sole_markers(pose, model=MODEL):
    """Return world positions of the eight capsule endpoints and sole clearance."""
    rotation = (Rotation.from_quat(pose[:,3:7], scalar_first=True).as_matrix()
                if pose.shape[1] == 28 else rotation_matrix(pose))
    joints = pose[:,7:19] if pose.shape[1] == 28 else pose[:,9:21]
    p, r = leg_kinematics(pose[:,:3], rotation, joints, model)
    _, markers, radius = geometry(model)
    ankle, sole = p[:,:,5], r[:,:,5]
    points = ankle[:,:,None] + np.einsum('tsij,smj->tsmi', sole, markers)
    return ankle, points, points[...,2]-radius


def place_amp_over_support(first, nominal, *, align_heading=True, support_override=None):
    """Translate the local AMP goal to preserve the estimated stance sole's XY."""
    _, markers, clearance = sole_markers(np.stack((first, nominal)))
    height = clearance[0].min(axis=-1)
    grounded = height <= .022
    if not grounded.any():
        return nominal, None
    xy = markers[..., :2].mean(axis=2)
    offsets = xy[0] - xy[1]
    if support_override is None and grounded.all() and np.linalg.norm(offsets[0]-offsets[1]) < .025:
        # Feet already have the standing separation. Keep the existing regular STOP.
        return nominal, None
    if support_override in (0,1) and grounded[support_override]:
        support = support_override
    elif abs(height[0]-height[1]) > .022 or not grounded.all():
        support = int(np.argmin(height))
    else:
        support = int(np.argmin(np.linalg.norm(offsets,axis=1)))
    target = nominal.copy()
    if align_heading:
        # Match the board FK foot heading and the stepping adapter yaw limit.
        poses=np.stack((first,nominal))
        _,rot=leg_kinematics(poses[:,:3],rotation_matrix(poses),poses[:,9:21])
        axes=rot[:,support,5,:,0]
        heading=np.arctan2(axes[:,1],axes[:,0])
        delta=heading[0]-heading[1]
        yaw=np.clip(np.arctan2(np.sin(delta),np.cos(delta)),-.5,.5)
        turn=Rotation.from_euler('z',yaw).as_matrix()
        target[3:9]=(turn@rotation_matrix(nominal))[:2].ravel()
        target[:2]=xy[0,support]-(turn[:2,:2]@xy[1,support])
    else:
        target[:2] += offsets[support]
    return target, support


def lock_support_height(reference, support=None):
    """Project root Z onto the stance sole without moving either endpoint."""
    ankle, _, clearance = sole_markers(reference)
    height = clearance.min(axis=-1)
    projected = reference.copy()
    if len(reference)<3 or np.min(height[0])>.022:
        # With both feet already airborne, let the predicted landing execute.
        return projected
    if support is None:
        excursion = np.linalg.norm(ankle[:,:,:2]-ankle[0,:,:2],axis=-1).max(axis=0)
        support = np.argmin(excursion)
        if height[0,support]>=.012:
            support = np.argmin(height[0])
    progress = np.linspace(0,1,len(reference))
    weight = progress**2*(3-2*progress)
    floor = (1-weight)*height[0,support]+weight*height[-1,support]
    # Use the lower sole if pinning the selected support would penetrate with the other foot.
    floor = np.maximum(floor, np.minimum(0.,height.min(axis=-1))-.003+height[:,support]
                       -height.min(axis=-1))
    projected[1:-1,2] += (floor-height[:,support])[1:-1]
    return projected
