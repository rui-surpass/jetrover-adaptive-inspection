"""Fixed parking and observation inputs shared by offline and MoveIt trials."""
import numpy as np


CASES = {
    'nominal': (0., 0.),
    'retreat': (.015, 0.),
    'offset': (.030, .035),
}


def trial_pose(cfg, station, case):
    extra_retreat, yaw_change = CASES[case]
    scan_offsets = cfg.get('scan_offsets_rad', (1.20, .97, .82, .70, .50))
    observation = dict(cfg['park_scan_rad'])
    observation['joint1'] += scan_offsets[0 if station == 'low' else 1] + yaw_change
    observation['joint4'] += cfg.get('scan_wrist_offset_rad', .04)
    return extra_retreat, observation


def shift_geometry(model, retreat):
    offset = np.array([retreat, 0., 0.], dtype=np.float32)
    for name in ('steel', 'crack'):
        model[name] += offset
