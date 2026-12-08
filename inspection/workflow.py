"""Plan provenance / revision checks, independent of ROS and the UI."""
import hashlib
import json
import math
import time
import numpy as np


def digest(data):
    return hashlib.sha256(json.dumps(data,sort_keys=True,ensure_ascii=False,allow_nan=False).encode()).hexdigest()


def validate_approved_plan(plan,model_hash,scene_hash,config_hash,current,now=None):
    if plan.get('status')!='real_planned_not_executed':raise ValueError('需要本工作流生成的实体规划预览')
    if plan.get('model_sha256')!=model_hash or plan.get('scene_signature')!=scene_hash or plan.get('config_sha256')!=config_hash:
        raise ValueError('模型、环境或配置已改变，请重新预览')
    age=(time.time() if now is None else now)-float(plan['created_unix'])
    if not math.isfinite(age) or not 0<=age<=120:raise ValueError('规划已超过120秒有效期，请重新预览')
    if set(current)!=set(plan['start']) or max(abs(current[n]-plan['start'][n]) for n in current)>.015:
        raise ValueError('机械臂已移动，请重新采集和规划')
    if digest(plan['task'])!=plan.get('task_sha256'):raise ValueError('目标内容改变或规划文件损坏')


def segmented_positions(names,points,start,max_step=.08):
    """Preserve a checked piecewise-linear joint path; reject malformed input."""
    if len(names)!=len(set(names)) or not points or set(names)-set(start) or not 0<max_step<=.15:
        raise ValueError('分段轨迹输入无效')
    prev=np.array([start[n] for n in names],float)
    for values in points:
        end=np.asarray(values,float)
        if end.shape!=prev.shape or not np.isfinite(end).all():raise ValueError('轨迹点无效')
        count=max(1,int(np.ceil(np.max(np.abs(end-prev))/max_step)))
        for alpha in np.linspace(0,1,count+1)[1:]:
            state=dict(start);state.update(zip(names,(prev+alpha*(end-prev)).tolist()))
            yield state
        prev=end
