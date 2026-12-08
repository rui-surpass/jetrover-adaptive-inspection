"""Explicit synthetic pinhole RGB-D plane; no Gazebo or real camera claims."""
import json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw


def generate_bundle(folder,task,camera_matrix):
    folder=Path(folder);folder.mkdir(parents=True,exist_ok=True)
    t=np.asarray(camera_matrix);r=t[:3,:3];p=t[:3,3]
    normal=r.T@np.asarray(task['normal_toward_camera']);center=r.T@(np.asarray(task['point_m'])-p)
    k=np.array(task['intrinsics']['K']);w=640;h=480
    v,u=np.mgrid[:h,:w];rays=np.stack(((u-k[0,2])/k[0,0],(v-k[1,2])/k[1,1],np.ones_like(u)),axis=-1)
    denominator=rays@normal
    with np.errstate(divide='ignore',invalid='ignore'):depth=(normal@center)/denominator
    depth=np.where((depth>.05)&(depth<2),depth,0).astype(np.float32)
    corners=np.asarray(task['corners_m']);axis=corners[1]-corners[0];axis/=np.linalg.norm(axis)
    up=np.cross(np.asarray(task['normal_toward_camera']),axis)
    points=rays*depth[:,:,None]-center
    on_plate=(np.abs(points@(r.T@axis))<=.07)&(np.abs(points@(r.T@up))<=.05)&(depth>0)
    depth=np.where(on_plate,depth,0).astype(np.float32)
    rgb=np.full((h,w,3),48,np.uint8);rgb[on_plate]=185
    image=Image.fromarray(rgb);draw=ImageDraw.Draw(image)
    pixel=k@center;cx,cy=(pixel[:2]/pixel[2]).astype(int)
    draw.line([(cx-16,cy-23),(cx+1,cy-7),(cx-4,cy+6),(cx+17,cy+24)],fill=(20,25,30),width=2)
    draw.text((12,12),'SYNTHETIC RGB-D / NOT REAL CAMERA',fill=(210,215,220))
    image.save(folder/'rgb.png');np.save(folder/'depth_raw.npy',depth,allow_pickle=False)
    meta={'source':'synthetic_rgbd','synthetic':True,'alignment_verified':True,'rectified':True,
          'transform_verified':True,'depth_scale_m':1.,'T_base_camera':t.tolist(),
          'base_frame':task['frame_id'],'K':k.tolist(),'expected_point_m':task['point_m'],
          'suggested_boxes':{'target':[int(cx)-23,int(cy)-30,46,60],'plane':[int(cx)+35,int(cy)-35,65,70]}}
    (folder/'bundle.json').write_text(json.dumps(meta,indent=2),encoding='utf8')
