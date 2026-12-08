#!/usr/bin/env python3
"""Camera-frame-only replay under declared scale/alignment assumptions; never executable."""
import argparse
import json
from pathlib import Path
import sys
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from inspection.target_geometry import compute_target


def analyze(path,scale):
    meta=json.loads(path.read_text(encoding='utf-8'))
    if meta.get('schema')!='inspection-roi-capture-v1':raise ValueError('请选择现场采集的selection.json')
    if not np.isfinite(scale) or scale<=0:raise ValueError('假定尺度必须为正有限数值')
    depth=np.load(path.parent/'depth_raw.npy',allow_pickle=False)
    boxes={'target':meta['target_roi_xywh'],'plane':meta['plane_roi_xywh']}
    settings=json.loads((ROOT/'config/workbench.json').read_text(encoding='utf-8'))
    # This numerical experiment deliberately stays in the camera frame. Never write
    # acceptance flags back into the original recording or production configuration.
    analysis=dict(meta,K=np.asarray(meta['camera_info']['K']).reshape(3,3).tolist(),
        depth_scale_m=scale,T_base_camera=np.eye(4).tolist(),base_frame=meta['rgb_frame'],
        alignment_verified=True,transform_verified=True,raw_model_verified=True,rectified=False)
    task,metrics=compute_target(depth,analysis,boxes,settings['imaging'],settings['quality'])
    return {'status':'camera_frame_analysis_only','real_motion_allowed':False,'geometry_accepted_for_control':False,
        'assumptions':{'depth_scale_m':scale,'alignment':'assumed_for_replay_not_verified'},
        'camera_frame':meta['rgb_frame'],'metrics_under_assumptions':metrics,
        'note':'仅检验算法能否处理本次数据；不是标定结果，不输出实体任务文件。'}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('selection',type=Path);parser.add_argument('--assumed-scale',type=float,required=True)
    parser.add_argument('--out',type=Path,default=ROOT/'runs/replay_analysis');args=parser.parse_args()
    try:result=analyze(args.selection,args.assumed_scale);code=0
    except Exception as error:result={'status':'analysis_rejected','error':str(error),'real_motion_allowed':False};code=2
    args.out.mkdir(parents=True,exist_ok=True)
    (args.out/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    print(json.dumps(result,ensure_ascii=False,indent=2));return code


if __name__=='__main__':raise SystemExit(main())
