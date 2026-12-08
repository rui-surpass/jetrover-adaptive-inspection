"""Alternative bounded optimizers for the same camera-task residual."""
import numpy as np


METHODS = ('dls', 'pinv', 'trf')


def pseudoinverse(fun, initial, lo, hi, iterations=100):
    """SVD pseudoinverse with numerical cutoff and projected backtracking."""
    x = np.clip(initial, lo, hi)
    for _ in range(iterations):
        residual = fun(x)
        jacobian = np.empty((len(residual), len(x)))
        for joint in range(len(x)):
            sample = x.copy()
            step = 1e-5 if x[joint] + 1e-5 <= hi[joint] else -1e-5
            sample[joint] += step
            jacobian[:, joint] = (fun(sample) - residual) / step
        direction = -np.linalg.pinv(jacobian, rcond=1e-6) @ residual
        length = np.linalg.norm(direction)
        if length > .3:
            direction *= .3 / length
        previous = residual @ residual
        for scale in (1., .5, .25, .1):
            candidate = np.clip(x + scale * direction, lo, hi)
            error = fun(candidate)
            if error @ error < previous - 1e-12:
                x = candidate
                break
        else:
            break
    return x


def trust_region_reflective(fun, initial, lo, hi, iterations=100):
    try:
        from scipy.optimize import least_squares
    except ImportError as exc:
        raise RuntimeError('TRF requires SciPy in the Python environment running IK.') from exc
    return least_squares(fun, np.clip(initial, lo, hi), bounds=(lo, hi),
                         method='trf', max_nfev=iterations).x
