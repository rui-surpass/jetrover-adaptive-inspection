"""Offline checks for a captured depth frame; does not infer physical units."""
import numpy as np


def depth_summary(depth):
    array = np.asarray(depth)
    if array.ndim != 2 or not array.size:
        raise ValueError('深度图必须为非空二维数组')
    valid = np.isfinite(array) & (array > 0)
    values = array[valid]
    h, w = array.shape
    patch = array[max(0,h//2-10):min(h,h//2+10),max(0,w//2-10):min(w,w//2+10)]
    center = patch[np.isfinite(patch) & (patch > 0)]
    return {'shape':list(array.shape), 'dtype':str(array.dtype),
            'positive_finite_fraction':float(valid.mean()),
            'raw_min':float(values.min()) if values.size else None,
            'raw_median':float(np.median(values)) if values.size else None,
            'raw_max':float(values.max()) if values.size else None,
            'center_raw_median':float(np.median(center)) if center.size else None,
            'units':'raw_unverified', 'depth_scale_verified':False}


def depth_preview(depth):
    array = np.asarray(depth)
    depth_summary(array)
    valid = np.isfinite(array) & (array > 0)
    image = np.zeros(array.shape, dtype=np.uint8)
    if valid.any():
        low, high = np.percentile(array[valid], [1,99])
        if high <= low:
            image[valid] = 200
        else:
            image[valid] = np.clip(30+225*(array[valid]-low)/(high-low),30,255).astype(np.uint8)
    return image
