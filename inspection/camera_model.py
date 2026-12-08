"""Raw RGB pixel rays and projection for plumb_bob / rational_polynomial cameras."""
import numpy as np


def nominal_depth_scale(encoding,configured_uint16_scale):
    if encoding=='32FC1':return 1.
    if encoding!='16UC1':raise ValueError('厂家参数试运行不支持此深度编码：'+str(encoding))
    value=float(configured_uint16_scale)
    if not np.isfinite(value) or value<=0:raise ValueError('深度单位配置无效')
    return value


def coefficients(values, model):
    d = np.asarray(values, float).reshape(-1)
    if model not in ('plumb_bob', 'rational_polynomial') or len(d) not in (0, 4, 5, 8) or not np.isfinite(d).all():
        raise ValueError('不支持或无效的相机畸变模型')
    return np.pad(d, (0, 8-len(d)))


def distort(xy, values=(), model='plumb_bob'):
    xy = np.asarray(xy, float)
    if xy.shape[-1] != 2 or not np.isfinite(xy).all():
        raise ValueError('无效的归一化图像坐标')
    k1,k2,p1,p2,k3,k4,k5,k6 = coefficients(values, model)
    x,y = xy[...,0],xy[...,1]
    r2=x*x+y*y
    den=1+k4*r2+k5*r2*r2+k6*r2*r2*r2
    if np.any(np.abs(den)<1e-8):raise ValueError('畸变模型分母接近零')
    radial=(1+k1*r2+k2*r2*r2+k3*r2*r2*r2)/den
    return np.stack((x*radial+2*p1*x*y+p2*(r2+2*x*x),
                     y*radial+p1*(r2+2*y*y)+2*p2*x*y),axis=-1)


def rays(pixels, k, values=(), model='plumb_bob'):
    k=np.asarray(k,float).reshape(3,3)
    if not np.isfinite(k).all() or k[0,0]<=0 or k[1,1]<=0 or not np.allclose(k[2],[0,0,1]) or abs(k[0,1])+abs(k[1,0])>1e-9:
        raise ValueError('相机内参无效')
    pixels=np.asarray(pixels,float)
    observed=(pixels-k[:2,2])/np.array([k[0,0],k[1,1]])
    xy=observed.copy()
    # Newton inversion with numeric 2x2 Jacobians, checked by forward reprojection.
    for _ in range(25):
        predicted=distort(xy,values,model);res=predicted-observed
        if np.max(np.abs(res),initial=0)<1e-11:break
        h=1e-6
        dx=(distort(xy+np.array([h,0]),values,model)-predicted)/h
        dy=(distort(xy+np.array([0,h]),values,model)-predicted)/h
        det=dx[...,0]*dy[...,1]-dy[...,0]*dx[...,1]
        if np.any(np.abs(det)<1e-8):raise ValueError('畸变反算不稳定')
        step=np.stack(((res[...,0]*dy[...,1]-res[...,1]*dy[...,0])/det,
                       (dx[...,0]*res[...,1]-dx[...,1]*res[...,0])/det),axis=-1)
        xy-=np.clip(step,-.2,.2)
    if not np.isfinite(xy).all() or np.max(np.abs(distort(xy,values,model)-observed),initial=0)>1e-7:
        raise ValueError('畸变反算未收敛，不能计算目标')
    return np.concatenate((xy,np.ones(xy.shape[:-1]+(1,))),axis=-1)
