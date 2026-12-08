"""Capture-only data format. Pixel boxes are NOT robot targets."""
import json
import time
import uuid
from pathlib import Path
import numpy as np


def normalized_box(a, b, width, height):
    x1,x2=sorted([max(0,min(width,int(round(a[0])))),max(0,min(width,int(round(b[0]))))])
    y1,y2=sorted([max(0,min(height,int(round(a[1])))),max(0,min(height,int(round(b[1]))))])
    if x2-x1 < 4 or y2-y1 < 4:
        raise ValueError('选框太小，请重新框选（至少4×4像素）。')
    return [x1,y1,x2-x1,y2-y1]


def save_capture(output, rgb, boxes, metadata, depth=None):
    from PIL import Image
    if rgb.dtype!=np.uint8 or rgb.ndim!=3 or rgb.shape[2]!=3:
        raise ValueError('需要 uint8 RGB 原图')
    h,w=rgb.shape[:2]
    for name in ('target','plane'):
        if name not in boxes: raise ValueError('请先框选裂纹区域和同一板面的平整区域。')
        x,y,bw,bh=boxes[name]
        if normalized_box((x,y),(x+bw,y+bh),w,h)!=list(boxes[name]):
            raise ValueError('选区超出图像')
    if depth is not None and (depth.shape!=(h,w) or depth.dtype not in (np.dtype('uint16'),np.dtype('float32'))):
        raise ValueError('深度尺寸或类型不符；不会保存不匹配的数据。')
    folder=Path(output)/(time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8])
    folder.mkdir(parents=True,exist_ok=False)
    meta=dict(metadata)
    from .image_quality import describe
    meta['image_quality_diagnostics']=describe(rgb,boxes['target'])
    meta.update(schema='inspection-roi-capture-v1',image_size=[w,h],
                target_roi_xywh=list(boxes['target']),plane_roi_xywh=list(boxes['plane']),
                depth_available=depth is not None,alignment_verified=False,
                geometry_ready=False,robot_motion_requested=False,
                note='Capture only. Pixel boxes do not establish coplanarity, aligned depth, calibration or a robot target.')
    try:
        Image.fromarray(rgb).save(folder/'rgb.png')
        if depth is not None: np.save(folder/'depth_raw.npy',depth,allow_pickle=False)
        (folder/'selection.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf8')
        (folder/'COMPLETE').write_text('capture saved\n',encoding='utf8')
    except BaseException:
        # Partial folders remain without COMPLETE and must not be consumed downstream.
        raise
    return folder
