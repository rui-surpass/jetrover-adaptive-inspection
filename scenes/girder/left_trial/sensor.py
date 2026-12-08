"""RGB-D and inspection targets from the original left-bay triangle mesh."""
import json
from pathlib import Path

import numpy as np

from inspection.target_geometry import compute_target

ASSET = Path(__file__).resolve().parent
CONFIG = ASSET.parents[2] / 'config'
SHAPE = 480, 640
K = np.array([[551.111, 0., 320.], [0., 551.111, 240.], [0., 0., 1.]])


def render(triangles, camera, rgb, depth, *, is_crack=False):
    camera_points = (triangles-camera[:3, 3]) @ camera[:3, :3]
    near_z = .015
    front = (camera_points[:,:,2] >= near_z)
    clipped = []
    for triangle in camera_points[front.any(axis=1)&~front.all(axis=1)]:
        poly = []
        for a,b in zip(triangle,np.roll(triangle,-1,axis=0)):
            if a[2]>=near_z:
                poly.append(a)
            if (a[2]>=near_z) != (b[2]>=near_z):
                poly.append(a+(b-a)*(near_z-a[2])/(b[2]-a[2]))
        clipped.extend((poly[0],poly[j],poly[j+1]) for j in range(1,len(poly)-1))
    camera_points = camera_points[front.all(axis=1)]
    if clipped:
        camera_points = np.concatenate((camera_points,np.asarray(clipped)),axis=0)
    z = camera_points[:,:,2]
    xy = camera_points[:,:,:2] / z[..., None] * K.diagonal()[:2] + K[:2,2]
    low = np.maximum(np.ceil(xy.min(axis=1)).astype(int), (0,0))
    high = np.minimum(np.floor(xy.max(axis=1)).astype(int), (SHAPE[1]-1,SHAPE[0]-1))
    for i in np.where((low<=high).all(axis=1))[0]:
        a,b,c=xy[i]
        e1,e2=b-a,c-a
        det=e1[0]*e2[1]-e1[1]*e2[0]
        if abs(det)<1e-8:
            continue
        x0,y0=low[i]
        x1,y1=high[i]+1
        yy,xx=np.ogrid[y0:y1,x0:x1]
        u=((xx-a[0])*e2[1]-(yy-a[1])*e2[0])/det
        v=(e1[0]*(yy-a[1])-e1[1]*(xx-a[0]))/det
        w=1.-u-v
        valid=(u>=0)&(v>=0)&(w>=0)
        inv=w/z[i,0]+u/z[i,1]+v/z[i,2]
        zz=np.divide(1., inv, out=np.full(inv.shape,np.inf),where=valid)
        segment=depth[y0:y1,x0:x1]
        hit=valid&(zz<segment)
        if hit.any():
            segment[hit]=zz[hit]
            if is_crack:
                color=(24,17,14)
            else:
                n=np.cross(camera_points[i,1]-camera_points[i,0],camera_points[i,2]-camera_points[i,0])
                shade=int(75*abs(n[2])/max(1e-12,np.linalg.norm(n)))
                color=(125+shade,134+shade,140+shade)
            rgb[y0:y1,x0:x1][hit]=color


def image_from_pose(model,camera):
    rgb=np.broadcast_to(np.array([52,66,77],dtype=np.uint8), (*SHAPE,3)).copy()
    depth=np.full(SHAPE,np.inf)
    render(model['steel'],camera,rgb,depth)
    render(model['crack'],camera,rgb,depth,is_crack=True)
    depth[~np.isfinite(depth)]=0.
    return rgb,depth


def capture(model,camera,out, *, desired_distance=.40, select_boxes=None, alignment=False):
    from PIL import Image, ImageDraw

    rgb,depth=image_from_pose(model,camera)
    meta=dict(K=K.tolist(),T_base_camera=camera.tolist(),depth_scale_m=1.,
              alignment_verified=True,transform_verified=True,rectified=True,
              synthetic=True,source='original_steel_mesh_software_camera',base_frame='base_link')
    settings=json.loads((CONFIG/'workbench.json').read_text(encoding='utf-8-sig'))
    imaging=dict(settings['imaging'],distance_m=desired_distance,distance_tolerance_m=.030,
                 aim_tolerance_deg=5.,incidence_tolerance_deg=64.)
    if alignment:
        imaging.update(distance_tolerance_m=.10,aim_tolerance_deg=3.,incidence_tolerance_deg=60.)
    dark=(rgb[:,:,0]<36)&(rgb[:,:,1]<29)&(rgb[:,:,2]<24)
    yy,xx=np.where(dark)
    def evaluate(boxes):
        if set(boxes)!={'target','plane'}:
            raise ValueError('请先框选裂纹，再框选旁边的平整钢板。')
        tx,ty,tw,th=boxes['target']
        px,py,pw,ph=boxes['plane']
        if select_boxes is not None and tx<px+pw and px<tx+tw and ty<py+ph and py<ty+th:
            raise ValueError('红框与蓝框有重叠，请把蓝框放在裂纹旁边。')
        if select_boxes is not None and dark[ty:ty+th,tx:tx+tw].sum()<12:
            raise ValueError('红框里的裂纹像素太少，请把裂纹整段框进去。')
        return compute_target(depth,meta,boxes,imaging,settings['quality'])
    out.mkdir(parents=True,exist_ok=True)
    image=Image.fromarray(rgb)
    image.save(out/'rgb.png')
    np.save(out/'depth_m.npy',depth.astype('float32'),allow_pickle=False)
    if select_boxes is not None:
        def suggested_boxes():
            _,boxes,_,_=auto_select((xx,yy),evaluate)
            return boxes
        boxes,(task,metrics)=select_boxes(rgb,evaluate,suggested_boxes)
        detected,plane=boxes['target'],boxes['plane']
    else:
        detected,boxes,task,metrics=auto_select((xx,yy),evaluate)
        plane=boxes['plane']
    draw=ImageDraw.Draw(image)
    for roi,color in ((detected,'#ff5545'),(plane,'#4c99ff')):
        bx,by,bw,bh=roi
        draw.rectangle((bx,by,bx+bw-1,by+bh-1),outline=color,width=2)
    image.save(out/'detection.png')
    mode='manual' if select_boxes is not None else 'automatic'
    (out/'capture.json').write_text(json.dumps(dict(meta,boxes=boxes,crack_pixels=len(xx),plane_metrics=metrics,
                                                   selection_mode=mode),
                                              indent=2,ensure_ascii=False),encoding='utf-8')
    (out/'task.json').write_text(json.dumps(task,indent=2,ensure_ascii=False),encoding='utf-8')
    return task


def save_retake(model,camera,out):
    """Record a new RGB-D frame and crack box after the original target is fitted."""
    from PIL import Image, ImageDraw
    rgb,depth=image_from_pose(model,camera)
    y,x=np.where((rgb[:,:,0]<36)&(rgb[:,:,1]<29)&(rgb[:,:,2]<24))
    if len(x)<26 or min(x.min(),y.min(),rgb.shape[1]-1-x.max(),rgb.shape[0]-1-y.max())<8:
        raise ValueError('复拍画面中裂纹不可见或超出安全边距')
    out.mkdir(parents=True,exist_ok=True)
    image=Image.fromarray(rgb)
    image.save(out/'rgb.png')
    np.save(out/'depth_m.npy',depth.astype('float32'),allow_pickle=False)
    bounds=[int(x.min()),int(y.min()),int(x.max()),int(y.max())]
    ImageDraw.Draw(image).rectangle(bounds,outline='#ff5545',width=2)
    image.save(out/'detection.png')
    (out/'capture.json').write_text(json.dumps(dict(T_base_camera=camera.tolist(),K=K.tolist(),
        crack_pixels=len(x),bounds_xyxy=bounds),indent=2),encoding='utf-8')


def save_comparison(out,before,after):
    """Save the operator's view using only recorded camera frames."""
    from PIL import Image, ImageDraw, ImageFont

    width,height=SHAPE[1],SHAPE[0]
    gap=18
    image_top=58
    sheet=Image.new('RGB',(3*width+4*gap,image_top+height+80),'#141c26')
    draw=ImageDraw.Draw(sheet)
    for font_name in ('DejaVuSans.ttf','segoeui.ttf'):
        try:
            title_font=ImageFont.truetype(font_name,24)
            detail_font=ImageFont.truetype(font_name,20)
            break
        except OSError:
            pass
    else:
        title_font=detail_font=ImageFont.load_default()
    panels=(('01  Parked','search/00_parked.png',None),
            ('02  Before adjustment','before/detection.png',before),
            ('03  After adjustment','after/detection.png',after))
    for index,(title,frame_path,metrics) in enumerate(panels):
        left=gap+index*(width+gap)
        with Image.open(out/frame_path) as frame:
            sheet.paste(frame,(left,image_top))
        draw.text((left,17),title,font=title_font,fill='#f2f6fb')
        if metrics is None:
            continue
        cx,cy=left+int(K[0,2]),image_top+int(K[1,2])
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
            draw.line((cx+14*dx,cy+14*dy,cx+27*dx,cy+27*dy),fill='#061823',width=4)
            draw.line((cx+14*dx,cy+14*dy,cx+27*dx,cy+27*dy),fill='#58e5ed',width=2)
        draw.text((left,image_top+height+12),f'Aim error: {metrics["aim_error_deg"]:.2f} deg',
                  font=detail_font,fill='#dbe7f3')
        draw.text((left,image_top+height+42),f'Incidence angle: {metrics["incidence_deg"]:.1f} deg',
                  font=detail_font,fill='#dbe7f3')
    path=out/'comparison.png'
    sheet.save(path)
    return path


def auto_select(detected_pixels,evaluate):
    xx,yy=detected_pixels
    if len(xx)<26:
        raise ValueError(f'virtual crack detection has only {len(xx)} dark pixels')
    x,y=int(xx.min()),int(yy.min())
    w,h=int(np.ptp(xx))+1,int(np.ptp(yy))+1
    detected=[x,y,w,h]
    target=[max(0,x-2),max(0,y-2),max(5,w+4),max(5,h+4)]
    size=22
    near=[]
    for dy in (-36,-26,-15,0,15,26,36):
        for dx in (-36,-26,-15,0,15,26,36):
            px,py=x+w//2+dx-size//2,y+h//2+dy-size//2
            if not (0<=px<=SHAPE[1]-size and 0<=py<=SHAPE[0]-size):
                continue
            if px<x+w and x<px+size and py<y+h and y<py+size:
                continue
            near.append((abs(dx)+abs(dy),[px,py,size,size]))
    for _,plane in sorted(near):
        boxes={'target':target,'plane':plane}
        try:
            task,metrics=evaluate(boxes)
        except ValueError:
            continue
        break
    else:
        raise ValueError('no valid neighboring steel patch at detected crack')
    return detected,boxes,task,metrics


def scaled_urdf(xml,scale):
    import xml.etree.ElementTree as ET
    root=ET.fromstring(xml)
    for o in root.iter('origin'):
        if o.get('xyz'):
            o.set('xyz',' '.join(str(float(n)*scale) for n in o.get('xyz').split()))
    for mesh in root.iter('mesh'):
        mesh.set('scale',' '.join(str(float(n)*scale) for n in mesh.get('scale','1 1 1').split()))
    for box in root.iter('box'):
        box.set('size',' '.join(str(float(n)*scale) for n in box.get('size').split()))
    for tag in ('cylinder','sphere'):
        for shape in root.iter(tag):
            for key in ('radius','length'):
                if shape.get(key):
                    shape.set(key,str(float(shape.get(key))*scale))
    return ET.tostring(root,encoding='unicode')
