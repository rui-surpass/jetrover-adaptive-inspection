"""Render a fixed six-case box-girder suite and compare offline IK endpoints."""
import argparse
import json
from pathlib import Path

import numpy as np

from compare_girder_ik import CameraChain, compare_task, read, scaled_urdf
from ik_cases import CASES, shift_geometry, trial_pose
from sensor import capture, save_retake


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs', required=True, type=Path, help='Extracted benchmark-inputs directory')
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    from scipy.optimize import least_squares  # load once before timings

    chain = CameraChain(scaled_urdf((args.inputs / 'camera_chain.urdf').read_text(), .9),
                        'base_link', 'depth_cam_frame')
    starts = read(args.inputs / 'benchmark.json')['search_starts']
    args.output.mkdir(parents=True, exist_ok=False)
    report = dict(scope='Synthetic camera and offline IK with endpoint recapture',
                  starts=starts, tests=[])
    for station, suffix in (('low', '_low'), ('high', '')):
        cfg = read(args.inputs / f'scene{suffix}.json')
        for case in CASES:
            folder = args.output / f'{station}-{case}'
            folder.mkdir()
            extra, start = trial_pose(cfg, station, case)
            with np.load(args.inputs / f'geometry{suffix}.npz', allow_pickle=False) as source:
                model = {key: source[key] for key in ('steel', 'crack')}
            shift_geometry(model, cfg.get('park_retreat_m', 0.) + extra)
            record = dict(case=case, station=station, extra_retreat_m=extra, start_joints=start)
            try:
                task = capture(model, chain.fk(start), folder / 'before', alignment=True,
                               desired_distance=cfg.get('working_distance_m', .49))
            except ValueError as exc:
                record['input_error'] = str(exc)
            else:
                record.update(compare_task(chain, station, start, task, cfg, starts, 1,
                                           raw_seed=False, benchmark=True))
                for method, result in record['results'].items():
                    first = result['first_numerical']
                    result['recapture'] = 'no_accepted_endpoint'
                    if first:
                        try:
                            save_retake(model, chain.fk(first['joints']), folder / method)
                        except ValueError as exc:
                            result['recapture'] = str(exc)
                        else:
                            result['recapture'] = 'visible'
            report['tests'].append(record)
            print(f'{station}/{case}:', record.get('input_error') or
                  {key: value['recapture'] for key, value in record['results'].items()}, flush=True)
            (args.output / 'results.json').write_text(json.dumps(report, ensure_ascii=False, indent=2,
                                                                  allow_nan=False), encoding='utf-8')


if __name__ == '__main__':
    main()
