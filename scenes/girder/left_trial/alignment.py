"""Report geometric limits and apply one acceptance rule to plan and feedback."""
import math
from copy import deepcopy

import numpy as np

from inspection.core import Task, minimize_bounded, solve
from inspection.ik_methods import pseudoinverse, trust_region_reflective


def station_candidates(chain, start, data, task, distance, cfg, starts, method, *, allow_raw_seed=True):
    optimizer = {'dls': minimize_bounded, 'pinv': pseudoinverse,
                 'trf': trust_region_reflective}[method]
    variant = deepcopy(data)
    variant['imaging']['distance_m'] = distance
    candidates = solve(chain, start, Task.parse(variant), starts=starts, optimizer=optimizer)
    for candidate in candidates:
        candidate['source'] = 'standard'
    if distance != task.distance:
        return candidates

    seed = np.array([cfg['alignment_seed_rad'][name] for name in chain.names])

    def residual(q):
        pose = chain.fk(dict(zip(chain.names, q)))
        delta = task.point - pose[:3, 3]
        length = np.linalg.norm(delta)
        direction = delta / max(length, 1e-8)
        return np.r_[5. * (pose[:3, 2] - direction), direction + task.normal,
                     max(0., length - (task.distance + task.distance_tol)),
                     max(0., task.distance - task.distance_tol - length), .20 * (q - seed)]

    adjusted = optimizer(residual, seed, chain.lo, chain.hi, iterations=40)
    candidates.append(dict(joints=dict(zip(chain.names, map(float, adjusted))), source='station_optimized'))
    if allow_raw_seed:
        candidates.append(dict(joints=dict(zip(chain.names, map(float, seed))), source='station_seed'))
    return candidates


def normal_feasibility(chain, task, normal_limit_deg=10.):
    # The component in the plate's up direction has to be spanned by the
    # camera-to-target ray. Bound camera reach in that direction from above.
    vertical = np.array([0., 0., 1.])
    up = vertical - task.normal * (vertical @ task.normal)
    norm = np.linalg.norm(up)
    if norm < 1e-8:
        return {'proved_unreachable': False, 'reason': 'plate tangent not determined from up'}
    up /= norm
    upper = None
    offset = np.eye(4)
    for matrix, kind, name, _ in chain.chain:
        if upper is None:
            offset = offset @ matrix
            if kind != 'fixed':
                upper = float(offset[:3, 3] @ up)
        else:
            upper += float(np.linalg.norm(matrix[:3, 3]))
        if kind == 'prismatic':
            upper += max(abs(value) for value in chain.limits[name])
    if upper is None:
        upper = float(offset[:3, 3] @ up)
    deficit = max(0.,float(task.point @ up) - upper)
    maximum_distance = task.distance + task.distance_tol
    minimum_incidence = math.degrees(math.asin(min(1.,deficit/maximum_distance)))
    return dict(desired_normal_limit_deg=normal_limit_deg,
                camera_reach_upper_bound_along_plate_m=upper,
                target_along_plate_m=float(task.point @ up),
                unavoidable_offset_along_plate_m=deficit,
                max_working_distance_m=maximum_distance,
                incidence_lower_bound_deg=minimum_incidence,
                proved_unreachable=bool(deficit > maximum_distance*math.sin(math.radians(normal_limit_deg))))


def improves_alignment(before, after, normal_limit_deg=None):
    return (after['accepted']
            and before['aim_error_deg']-after['aim_error_deg']>=8.
            and before['incidence_deg']-after['incidence_deg']>=3.
            and (normal_limit_deg is None or after['incidence_deg']<=normal_limit_deg))


def accepts_retake(before, after, normal_limit_deg=None, *, benchmark=False):
    if benchmark:
        return after['accepted'] and (normal_limit_deg is None or after['incidence_deg'] <= normal_limit_deg)
    return improves_alignment(before, after, normal_limit_deg)
