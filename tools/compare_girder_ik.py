"""Compare three IK methods on the same two archived girder camera tasks."""
import argparse
import json
from pathlib import Path
from statistics import median
import sys
from time import perf_counter

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / 'scenes/girder/left_trial'
sys.path[:0] = [str(ROOT), str(ASSETS)]
from alignment import accepts_retake, station_candidates
from inspection.core import CameraChain, Task
from inspection.ik_methods import METHODS
from sensor import scaled_urdf


def read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def compare(chain, station, archive, cfg, starts, repeats):
    data = read(archive / 'before/task.json')
    task = Task.parse(data)
    observed = np.array(read(archive / 'before/capture.json')['T_base_camera'])
    if station == 'low':
        events = read(archive / 'result.json')['events']
        start = next(event['joints'] for event in reversed(events) if event['stage'] == 'turn_to_observe')
    else:
        # The earlier high run saved captures and a log but no result JSON.
        # Its second search position is reconstructed from the high configuration.
        start = dict(cfg['park_scan_rad'])
        start['joint1'] += cfg.get('scan_offsets_rad', (1.20, .97))[1]
        start['joint4'] += cfg.get('scan_wrist_offset_rad', .04)
    fk_gap = float(np.max(np.abs(chain.fk(start) - observed)))
    if fk_gap > .002:
        raise ValueError(f'{station}: reconstructed start does not match archived camera ({fk_gap})')
    compared = compare_task(chain, station, start, data, cfg, starts, repeats)
    return dict(archive=archive.name, start_joints=start, archived_fk_max_abs_error=fk_gap, **compared)


def compare_task(chain, station, start, data, cfg, starts, repeats, *, raw_seed=True, benchmark=False):
    task = Task.parse(data)
    baseline = task.metrics(chain.fk(start))
    normal_limit = 10. if station == 'low' else None
    joint_limit = cfg.get('max_adaptive_joint_delta_rad', float('inf'))
    distances = cfg.get('adaptive_distances_m', [task.distance, .46, .53])
    results = {}
    for method in METHODS:
        timings = []
        for _ in range(repeats):
            begin = perf_counter()
            passed = []
            candidate_count = 0
            for distance in distances:
                candidates = station_candidates(chain, start, data, task, distance, cfg, starts, method,
                                                allow_raw_seed=raw_seed)
                candidate_count += len(candidates)
                for candidate in candidates:
                    goal = dict(start, **candidate['joints'])
                    change = max(abs(goal[name] - start[name]) for name in start)
                    metrics = task.metrics(chain.fk(goal))
                    if change <= joint_limit and accepts_retake(baseline, metrics, normal_limit,
                                                               benchmark=benchmark):
                        passed.append(dict(source=candidate['source'], search_distance_m=distance,
                                           max_joint_change_deg=float(np.degrees(change)),
                                           joints=goal, metrics=metrics))
            timings.append((perf_counter() - begin) * 1000)
        numerical = [item for item in passed if item['source'] != 'station_seed']
        results[method] = dict(median_ms=median(timings), timing_ms=timings, candidates=candidate_count,
                               accepted_numerical=len(numerical), first_numerical=next(iter(numerical), None),
                               first_accepted=next(iter(passed), None))
    return dict(before=baseline, results=results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs', required=True, type=Path, help='Extracted benchmark-inputs directory')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    from scipy.optimize import least_squares  # warm import before timing

    chain = CameraChain(scaled_urdf((args.inputs / 'camera_chain.urdf').read_text(), .9),
                        'base_link', 'depth_cam_frame')
    starts = read(args.inputs / 'benchmark.json')['search_starts']
    repeats = 3
    report = dict(scope='Offline IK endpoints; no MoveIt trajectory or physical execution', starts=starts,
                  timing_repeats=repeats, stations={})
    for station, suffix in (('low', '_low'), ('high', '')):
        report['stations'][station] = compare(chain, station, args.inputs / 'archived-tasks' / station,
                                               read(args.inputs / f'scene{suffix}.json'), starts, repeats)
    output = json.dumps(report, indent=2, allow_nan=False)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(output + '\n', encoding='utf-8')
    else:
        print(output)


if __name__ == '__main__':
    main()
