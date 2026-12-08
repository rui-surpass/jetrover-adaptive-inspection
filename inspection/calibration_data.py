"""Calibration acquisition checks. Completeness is never motion acceptance."""
import json
import math
from pathlib import Path
import time
import uuid
import numpy as np

BASIC_SLOTS = [('distance_400_a','1 / 4  平板约400毫米'),('distance_500_a','2 / 4  平板约500毫米'),
               ('distance_600_a','3 / 4  平板约600毫米'),('edge_a','4 / 4  前景板边与远背景')]
DEVELOPMENT_SLOTS = [('dev_front','1 / 3  竖直板面'),
                     ('dev_tilt','2 / 3  竖直板面（不同视角）'),('dev_edge','3 / 3  局部遮挡')]
BOARD_POSES=['中央正对','画面左上','画面右上','画面左下','画面右下','中央较近',
             '中央较远','向左倾斜约20度','向右倾斜约20度','向上倾斜约20度','向下倾斜约20度','画面内旋转约30度']
BOARD_SLOTS = [('board_%02d'%(i+1),'补充棋盘：'+label) for i,label in enumerate(BOARD_POSES)]
SLOTS = BASIC_SLOTS + BOARD_SLOTS

def board_corners(rgb):
    import cv2
    gray=cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY)
    ok,corners=cv2.findChessboardCorners(gray,(9,6))
    if not ok:raise ValueError('未检出完整9×6内角点；让整张棋盘清晰进入画面，避免反光和裁切')
    points=cv2.cornerSubPix(gray,corners,(5,5),(-1,-1),(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,30,.01))
    return points.reshape(-1,2).tolist()

def frame_issues(rgb, depth, meta):
    issues=[]
    if rgb is None or rgb.ndim!=3 or rgb.shape[2]!=3: return ['没有彩色原图']
    h,w=rgb.shape[:2]
    if depth is None or depth.shape!=(h,w) or depth.dtype not in (np.dtype('uint16'),np.dtype('float32')):
        issues.append('缺少同尺寸原始深度')
    elif not np.any(np.isfinite(depth)&(depth>0)):issues.append('深度全无效')
    ci=meta.get('camera_info') or {}
    try:
        k=np.asarray(ci['K'],float).reshape(3,3)
        d=np.asarray(ci['D'],float)
        if not np.isfinite(k).all() or k[0,0]<=0 or k[1,1]<=0 or not np.isfinite(d).all():raise ValueError()
        if (ci['width'],ci['height'])!=(w,h) or ci['frame_id']!=meta['rgb_frame']:raise ValueError()
        if not ci.get('distortion_model'):raise ValueError()
    except (KeyError,ValueError,TypeError):issues.append('内参/畸变/图像坐标系不完整或不匹配')
    try:
        delta=abs(float(meta['rgb_stamp'])-float(meta['depth_stamp']))
        if not math.isfinite(delta) or delta>.05:raise ValueError()
    except (KeyError,ValueError,TypeError):issues.append('RGB-D时间戳缺失或不同步')
    try:
        t=np.asarray(meta['T_base_camera'],float)
        if t.shape!=(4,4) or not np.isfinite(t).all() or not np.allclose(t[3],[0,0,0,1]):raise ValueError()
        r=t[:3,:3]
        if not np.allclose(r.T@r,np.eye(3),atol=1e-4) or not np.isclose(np.linalg.det(r),1,atol=1e-4):raise ValueError()
        if meta['tf_requested_stamp']!=meta['rgb_stamp']:raise ValueError()
    except (KeyError,ValueError,TypeError):issues.append('缺少图像时刻有效TF')
    try:
        j=meta['measured_joint_state'];p=j['positions']
        if any(n not in p or not math.isfinite(float(p[n])) for n in ('joint1','joint2','joint3','joint4','joint5','r_joint')):raise ValueError()
        age=float(meta['rgb_stamp'])-float(j['stamp'])
        if not 0<=age<=.5:raise ValueError()
    except (KeyError,ValueError,TypeError):issues.append('缺少完整、新鲜的真实关节状态')
    if meta.get('source')!='ros_camera':issues.append('不是实机相机原始采集')
    return issues

def save_frame(folder,slot,rgb,depth,meta,measurement,reference_distance_mm=None):
    from PIL import Image
    if slot not in dict(SLOTS+DEVELOPMENT_SLOTS):raise ValueError('未知采集编号')
    issues=frame_issues(rgb,depth,meta)
    development=slot in dict(DEVELOPMENT_SLOTS)
    if issues and not development:raise ValueError('；'.join(issues))
    if rgb is None or rgb.dtype!=np.uint8 or rgb.ndim!=3 or rgb.shape[2]!=3:raise ValueError('没有有效彩色原图')
    if not measurement.strip():raise ValueError('请填写测量说明/照片编号')
    if slot.startswith('distance_'):
        try:
            reference_distance_mm=float(reference_distance_mm)
            if not math.isfinite(reference_distance_mm) or not 100<=reference_distance_mm<=3000:raise ValueError()
        except (TypeError,ValueError):raise ValueError('请填写实际测量距离，单位毫米（100～3000）')
    corners=board_corners(rgb) if slot.startswith('board_') else None
    path=Path(folder)/'frames'/(slot+'_'+uuid.uuid4().hex[:8]);path.mkdir(parents=True,exist_ok=False)
    Image.fromarray(rgb).save(path/'rgb.png')
    if depth is not None:np.save(path/'depth_raw.npy',depth,allow_pickle=False)
    record=dict(meta,schema='inspection-calibration-frame-v1',slot=slot,
                measurement_note=measurement,created_unix=time.time(),calibration_verified=False,
                robot_motion_requested=False)
    if development:
        record.update(dataset_purpose='adaptive_pose_software_development',missing_fields=issues,
                      distance_accuracy_verified=False,depth_parameter_policy='reuse_driver_parameters_unverified')
    if slot.startswith('distance_'):record['reference_distance_mm']=reference_distance_mm
    if corners is not None:record['checkerboard_inner_corners_9x6']=corners
    (path/'metadata.json').write_text(json.dumps(record,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    (path/'COMPLETE').write_text('saved\n',encoding='utf-8')
    return path

def audit(folder,profile='basic'):
    if profile not in ('basic','extended','development'):raise ValueError('未知检查模式')
    required=DEVELOPMENT_SLOTS if profile=='development' else (BASIC_SLOTS if profile=='basic' else SLOTS)
    folder=Path(folder);found={};bad=[];boards=[];optical_frames=set();camera_models=set();stamps={};distances={}
    for p in (folder/'frames').glob('*/metadata.json'):
        try:
            from PIL import Image
            m=json.loads(p.read_text(encoding='utf-8'))
            if m.get('slot') not in dict(required):continue
            if not (p.parent/'COMPLETE').is_file():raise ValueError('保存未完成')
            rgb=np.asarray(Image.open(p.parent/'rgb.png').convert('RGB'))
            depth=np.load(p.parent/'depth_raw.npy',allow_pickle=False) if (p.parent/'depth_raw.npy').exists() else None
            issues=frame_issues(rgb,depth,m)
            if issues:raise ValueError('；'.join(issues))
            if m['slot'].startswith('distance_'):
                distance=float(m.get('reference_distance_mm',0))
                if not math.isfinite(distance) or not 100<=distance<=3000:raise ValueError('实测距离缺失或无效')
                distances.setdefault(m['slot'],[]).append(distance)
            optical_frames.add(m['rgb_frame'])
            ci=dict(m['camera_info']);ci.pop('stamp',None)
            camera_models.add(json.dumps(ci,sort_keys=True))
            if m['slot'].startswith('board_'):
                corners=np.asarray(m.get('checkerboard_inner_corners_9x6',[]),float)
                if corners.shape!=(54,2) or not np.isfinite(corners).all():raise ValueError('棋盘内角点记录不完整')
                boards.append((corners,np.array([rgb.shape[1],rgb.shape[0]],float)))
            found.setdefault(m['slot'],[]).append(str(p.relative_to(folder)))
            stamps.setdefault(m['slot'],set()).add(float(m['rgb_stamp']))
        except Exception as e:bad.append(str(p)+': '+str(e))
    missing=[label+'（需3帧独立时间戳）' for slot,label in required if len(stamps.get(slot,set()))<3]
    if len(distances)==3 and np.ptp([np.median(v) for v in distances.values()])<100:
        missing.append('三个实测距离变化不足100毫米，请按约400/500/600毫米重新摆放并记录')
    if len(camera_models)>1:missing.append('采集过程中相机模式/内参改变，需区分数据集并核对')
    if profile=='extended' and len(boards)>=12:
        centers=np.array([p.mean(axis=0)/size for p,size in boards])
        areas=np.array([np.prod(np.ptp(p,axis=0)/size) for p,size in boards])
        if np.ptp(centers[:,0])<.25 or np.ptp(centers[:,1])<.25:
            missing.append('棋盘位置变化不足：需要覆盖画面四角，不能重复保存中央同一位置')
        if areas.min()<=0 or areas.max()/areas.min()<1.5:
            missing.append('棋盘远近变化不足：需要清晰的较近和较远图像')
    try:snapshot=json.loads((folder/'runtime/result.json').read_text(encoding='utf-8'))
    except (OSError,ValueError):snapshot={}
    try:
        xml=(folder/'runtime/runtime.urdf').read_text(encoding='utf-8')
        from .core import CameraChain
        CameraChain(xml,'base_link',snapshot['camera_frame'])
        static=json.loads((folder/'runtime/tf_static.json').read_text(encoding='utf-8'))
        t=np.asarray(snapshot['T_camera_frame_optical_nominal'],float)
        if snapshot.get('status')!='captured' or not static or t.shape!=(4,4) or not np.isfinite(t).all():raise ValueError()
        if optical_frames and optical_frames!={snapshot['optical_frame']}:raise ValueError('实际图像帧与导出光学帧不同')
    except Exception:missing.append('运行模型/静态TF/名义光学转换导出')
    try:notes=json.loads((folder/'measurements.json').read_text(encoding='utf-8'))
    except (OSError,ValueError):notes={}
    required_notes=[] if profile=='development' else [('reference','测距固定参考点和测量起止点'),('mount','安装照片编号和安装尺寸'),
                      ('scene','试板/台面尺寸及相对机身位置'),('photos','已另存照片/视频的对应编号')]
    for key,label in required_notes:
        if not str(notes.get(key,'')).strip():missing.append(label)
    if profile=='extended':
        try:
            square=float(notes.get('square_mm',0))
            if not math.isfinite(square) or not 5<=square<=50:raise ValueError()
        except (ValueError,TypeError):missing.append('实际打印棋盘单格边长（毫米）')
    report={'schema':'inspection-calibration-audit-v2','profile':profile,
            'parameter_policy':'reuse_current_driver_camera_info_and_runtime_model_without_changing_acceptance',
            'status':'candidate_dataset_complete' if not missing and not bad else 'incomplete',
            'missing':missing,'invalid':bad,'frames':found,'calibration_verified':False,'real_motion_allowed':False,
            'limitations':['文字和照片编号仅是操作者记录，未自动核验物理尺寸和照片内容。',
                          '本资料供深度尺度/配准和厂家名义安装模型核验；不能保证实际安装偏差可由这些数据唯一求解。',
                          '若厂家模型与实物不符，需另做多姿态固定靶标手眼采集；不以小角度点动冒充手眼标定。']}
    if profile=='development':
        report.update(status='development_data_saved' if not missing and not bad else 'development_data_partial',
                      dataset_purpose='adaptive_pose_software_development',distance_accuracy_verified=False)
        report['limitations']=['使用厂家参数的开发资料，不是距离精度、安装关系或实体自动执行验收。',
                              '缺项保留并明确报告；可用于已有部分开发，不保证足够完成实机自动调姿。']
    (folder/('supplement_check.json' if profile=='extended' else 'data_check.json')).write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    return report
