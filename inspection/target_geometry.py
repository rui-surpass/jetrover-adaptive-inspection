"""Registered rectified RGB-D ROI -> plane -> camera/base coordinates. No ROS."""
import numpy as np
from .core import Task
from .camera_model import rays,coefficients


def validate_transform(value):
    t=np.asarray(value,float)
    if t.shape!=(4,4) or not np.isfinite(t).all() or not np.allclose(t[3],[0,0,0,1]) or not np.allclose(t[:3,:3].T@t[:3,:3],np.eye(3),atol=1e-5) or not np.isclose(np.linalg.det(t[:3,:3]),1,atol=1e-5):
        raise ValueError('相机到基座的变换不是有效刚体变换')
    return t


def compute_target(depth,meta,boxes,imaging,quality,factory_nominal=False):
    if depth is None:raise ValueError('没有深度数据；普通照片只能练习框选')
    if factory_nominal and (meta.get('source')!='ros_camera' or meta.get('synthetic') or meta.get('replay_only')):
        raise ValueError('厂家参数试运行只接受本轮实机相机数据')
    if not factory_nominal and (not all(meta.get(k) is True for k in ('alignment_verified','transform_verified')) or not (meta.get('rectified') is True or meta.get('raw_model_verified') is True)):
        raise ValueError('深度配准、校正图像或坐标变换尚未核验')
    k=np.asarray(meta['K'],float).reshape(3,3)
    if not np.isfinite(k).all() or k[0,0]<=0 or k[1,1]<=0 or not np.allclose(k[2],[0,0,1]) or abs(k[0,1])+abs(k[1,0])>1e-9:raise ValueError('内参无效')
    scale=float(meta['depth_scale_m']);t=validate_transform(meta['T_base_camera'])
    distortion=[] if meta.get('rectified') else meta['camera_info'].get('D',[])
    model=meta.get('camera_info',{}).get('distortion_model','plumb_bob')
    coefficients(distortion,model)
    def pixel_rays(u,v):return rays(np.stack((u,v),axis=-1),k,distortion,model)
    if not np.isfinite(scale) or scale<=0:raise ValueError('深度尺度无效')
    z=np.asarray(depth,float)*scale
    if z.ndim!=2:raise ValueError('深度必须是二维数组')
    h,w=z.shape
    def roi(name):
        a=boxes[name]
        if len(a)!=4 or any(type(v) is not int for v in a):raise ValueError('选区需要整数像素')
        x,y,bw,bh=a
        if min(x,y)<0 or min(bw,bh)<4 or x+bw>w or y+bh>h:raise ValueError('选区越界或太小')
        return x,y,bw,bh
    x,y,bw,bh=roi('plane');roi('target')
    v,u=np.mgrid[y:y+bh,x:x+bw];zz=z[y:y+bh,x:x+bw]
    valid=np.isfinite(zz)&(zz>float(quality['min_depth_m']))&(zz<float(quality['max_depth_m']))
    ratio=float(valid.mean())
    if ratio<float(quality['min_valid_fraction']) or valid.sum()<40:raise ValueError('板面区域有效深度不足，请重新选区')
    u,v,zz=u[valid],v[valid],zz[valid]
    stride=max(1,len(zz)//4000);u,v,zz=u[::stride],v[::stride],zz[::stride]
    points=pixel_rays(u,v)*zz[:,None]
    threshold=float(quality['plane_threshold_m']);rng=np.random.default_rng(22)
    best=np.zeros(len(points),bool)
    for _ in range(100):
        a,b,c=points[rng.choice(len(points),3,replace=False)];n=np.cross(b-a,c-a);length=np.linalg.norm(n)
        if length<1e-9:continue
        n/=length;mask=np.abs((points-a)@n)<threshold
        if mask.sum()>best.sum():best=mask
    if best.mean()<float(quality['min_inlier_fraction']) or best.sum()<30:raise ValueError('选区不能可靠拟合为平面')
    inliers=points[best];center=inliers.mean(axis=0);_,s,vt=np.linalg.svd(inliers-center,full_matrices=False);n=vt[-1]
    if s[1]/np.sqrt(len(inliers))<.002:raise ValueError('板面区域过窄，无法稳定估计朝向')
    if n@center>0:n=-n
    rms=float(np.sqrt(np.mean(((inliers-center)@n)**2)))
    if rms>float(quality['max_plane_rms_m']):raise ValueError('平面残差过大')
    def intersect(px,py):
        ray=pixel_rays(px,py)
        denominator=float(n@ray)
        if abs(denominator)<.1:raise ValueError('视线过于贴近平面，无法稳定求交')
        distance=float(n@center)/denominator
        if not float(quality['min_depth_m'])<distance<float(quality['max_depth_m']):raise ValueError('目标深度不在有效范围')
        return ray*distance
    x,y,bw,bh=boxes['target'];p=intersect(x+(bw-1)/2,y+(bh-1)/2)
    corners=np.array([intersect(px,py) for px,py in [(x,y),(x+bw-1,y),(x+bw-1,y+bh-1),(x,y+bh-1)]])
    # Check available target depths against the fitted plane; do not bridge two observed faces.
    zz=z[y:y+bh,x:x+bw];vv,uu=np.mgrid[y:y+bh,x:x+bw]
    mask=np.isfinite(zz)&(zz>0)
    if mask.sum()<20:raise ValueError('目标区域有效深度太少，不能核查是否同一板面')
    q=pixel_rays(uu[mask],vv[mask])*zz[mask,None]
    if np.mean(np.abs((q-center)@n)<threshold*2)<.8:raise ValueError('裂纹区域与所选平面不一致，可能跨面或选错板面')
    base=lambda a:a@t[:3,:3].T+t[:3,3]
    task={'schema':'inspection-target-v1','frame_id':meta['base_frame'],'point_m':base(p).tolist(),
          'normal_toward_camera':(t[:3,:3]@n).tolist(),'corners_m':base(corners).tolist(),
          'intrinsics':{'K':k.tolist(),'width':w,'height':h,'rectified':meta.get('rectified') is True,
                        'D':list(distortion),'distortion_model':model,'raw_model_verified':meta.get('raw_model_verified') is True},'imaging':dict(imaging),
          'source':meta.get('source'),'synthetic':meta.get('synthetic',False)}
    if factory_nominal:
        task.update(execution_mode='factory_nominal_trial',calibration_verified=False,
                    assumptions=['厂家深度尺度及RGB-D配准','厂家原始图K/D','厂家名义安装TF；均未独立核验'])
        task['intrinsics']['parameter_basis']='factory_nominal_unverified'
    Task.parse(task)
    return task,{'plane_rms_m':rms,'valid_fraction':ratio,'inlier_fraction':float(best.mean()),'point_camera_m':p.tolist(),'normal_camera':n.tolist()}
