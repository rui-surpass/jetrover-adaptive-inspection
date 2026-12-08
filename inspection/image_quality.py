"""Descriptive ROI image metrics; no unvalidated crack-quality pass threshold."""
import numpy as np


def describe(rgb,box):
    x,y,w,h=box
    crop=rgb[y:y+h,x:x+w]
    if crop.shape[:2]!=(h,w) or min(w,h)<4:raise ValueError('图像评价选区无效')
    gray=crop.astype(float)@np.array([.299,.587,.114])
    lap=gray[1:-1,:-2]+gray[1:-1,2:]+gray[:-2,1:-1]+gray[2:,1:-1]-4*gray[1:-1,1:-1]
    return {'mean_gray':float(gray.mean()),'gray_std':float(gray.std()),
            'laplacian_variance':float(lap.var()),'dark_fraction':float((gray<=5).mean()),
            'bright_fraction':float((gray>=250).mean()),'roi_pixel_count':int(w*h),
            'quality_pass':None,'note':'仅作曝光、对比度与锐度诊断；没有核定裂纹质量阈值，不自动判定拍摄合格。'}
