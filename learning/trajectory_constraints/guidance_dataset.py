"""Versioned stage-guidance training data, distinct from legacy schema 3/4."""
from __future__ import annotations
import hashlib
import json
from pathlib import Path
import numpy as np

DATA_CONTRACT = 'stage_replayed_pointcloud_supported_guidance_v5'
KEYS = ('trajectory', 'trajectory_mask', 'points', 'point_mask', 'history_age',
        'history_mask', 'base', 'direction', 'plane_label_mask',
        'guidance_needed_target', 'guidance_label_mask', 'guidance_set_complete')
BOOL_KEYS = {'trajectory_mask', 'point_mask', 'history_mask', 'plane_label_mask',
             'guidance_label_mask', 'guidance_set_complete'}


def digest(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(1024*1024), b''):
            h.update(block)
    return h.hexdigest()


def validate(data):
    missing = set(KEYS) | {'sample_id', 'scene_id'}
    if missing - data.keys():
        raise ValueError('missing guidance arrays: ' + str(missing - data.keys()))
    n = len(data['trajectory'])
    if n < 1 or data['trajectory'].shape != (n, 64, 10):
        raise ValueError('empty or invalid trajectory shape')
    shapes = {'trajectory_mask': (n,64), 'points': (n,5,512,3),
        'point_mask': (n,5,512), 'history_age': (n,5), 'history_mask': (n,5),
        'base': (n,64,8,3), 'direction': (n,64,8,3), 'plane_label_mask': (n,64,8),
        'guidance_needed_target': (n,64), 'guidance_label_mask': (n,64),
        'guidance_set_complete': (n,64)}
    for key, shape in shapes.items():
        if data[key].shape != shape or not np.isfinite(data[key]).all():
            raise ValueError('invalid guidance array: ' + key)
    for key in BOOL_KEYS:
        if data[key].dtype != np.bool_:
            raise ValueError('expected boolean mask: ' + key)
    qm, lm, pm = data['trajectory_mask'], data['guidance_label_mask'], data['plane_label_mask']
    needed, complete = data['guidance_needed_target'], data['guidance_set_complete']
    if (np.any(lm & ~qm) or np.any(pm & ~lm[...,None]) or
            np.any(complete & ~lm) or np.any((needed != 0) & (needed != 1)) or
            np.any(lm & ((needed == 1) != pm.any(-1))) or
            np.any(lm & (needed == 0) & ~complete)):
        raise ValueError('contradictory guidance labels')
    if np.any(np.abs(np.linalg.norm(data['direction'][pm], axis=-1)-1.) > 1e-4):
        raise ValueError('non-unit labelled normal')
    if (np.any(np.diff(qm.astype(int), axis=1) > 0) or np.any(qm.sum(1) < 2) or
            not data['history_mask'][:,0].all() or
            np.any(data['point_mask'] & ~data['history_mask'][...,None]) or
            np.any(data['history_age'] < 0) or np.any(data['history_age'] > 1.000001)):
        raise ValueError('invalid causal masks/history')
    if len(set(data['sample_id'].tolist())) != n:
        raise ValueError('duplicate stage identity')
    if 'optimizer_query_mask' in data:
        opt=data['optimizer_query_mask']
        if opt.shape != qm.shape or opt.dtype != np.bool_ or np.any(lm & ~opt) or opt[:,0].any():
            raise ValueError('supervision outside optimizer obstacle-cost range')


def load_split(directory, split, manifest=None):
    directory = Path(directory)
    manifest = manifest or json.loads((directory/'manifest.json').read_text())
    if manifest.get('data_contract') != DATA_CONTRACT:
        raise ValueError('not a guidance-v5 dataset')
    path = directory/(split+'.npz')
    if digest(path) != manifest['splits'][split]['sha256']:
        raise ValueError('guidance split changed after conversion')
    with np.load(path, allow_pickle=False) as f:
        data = {k: f[k] for k in f.files}
    if manifest.get('cost_supervision_masked') is True and 'optimizer_query_mask' not in data:
        raise ValueError('sealed data missing optimizer query mask')
    if manifest.get('input_frame')=='initial_polynomial_P0_origin_causal_odometry_yaw' and not np.allclose(
        data['trajectory'][:,0,:3],0.,atol=1e-6,rtol=0):
        raise ValueError('dataset initial position differs from ROS input origin')
    validate(data)
    return data
