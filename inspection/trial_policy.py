"""One-session, bounded first adaptive trial. Never changes acceptance flags."""
import json
import math
import hashlib
from pathlib import Path
import time

MAX_TRIAL_DEGREES=10.
TRIAL_DURATION_S=5
MAX_COMMAND_DURATION_S=30
MAX_ADAPTIVE_DEGREES=60.
ADAPTIVE_SPEED_DEG_S=8.
MIN_ADAPTIVE_DURATION_S=2
JOINT_LIMIT_MARGIN_DEG=5.
MANUAL_SPEED_DEG_S=5.
STOP_TRIAL_DEGREES=8.
STOP_TRIAL_TICKS=33


def minimum_manual_duration(delta_deg):
    return max(2.,abs(delta_deg)/MANUAL_SPEED_DEG_S)

def adaptive_duration(start,goal):
    changes=bounded_goal(start,goal,MAX_ADAPTIVE_DEGREES)
    return max(MIN_ADAPTIVE_DURATION_S,math.ceil(max(map(abs,changes.values()))/ADAPTIVE_SPEED_DEG_S-1e-9))

def bounded_goal(start,goal,max_degrees=MAX_TRIAL_DEGREES):
    if set(start)!=set(goal):raise ValueError('目标关节集合变化')
    changes={n:math.degrees(float(goal[n])-float(start[n])) for n in start}
    if any(not math.isfinite(v) or abs(v)>max_degrees+1e-8 for v in changes.values()):
        raise ValueError(f'目标超出本次允许的单关节变化 {max_degrees:g}°，请调整观察起点后重新采图')
    return changes

def wire_ok(record):
    evidence=record.get('command_evidence',{}).get('driver_receipt',{}).get('serial_write') or {}
    return isinstance(evidence.get('written_bytes'),int) and evidence['written_bytes']>0 and evidence['written_bytes']==evidence.get('expected_bytes')

def manual_offset_limit(start,target):
    return min(8,abs(target-start)//2)


def step_evidence_ok(record):
    if not (record.get('schema')=='commission-v3' and not record.get('stop_test') and record.get('motion_requested')
            and record.get('observed_position_change') and record.get('last_two_reads_stable') and wire_ok(record)):
        return False
    if record.get('status')=='first_step_recorded_review_required':return True
    if record.get('status')!='manual_completed_with_offset':return False
    try:
        start=record['confirmation_read'][record['joint']]
        target=record['raw_target'];actual=record['final_raw_median'];samples=record['post_motion_raw'][record['joint']]
        direction=1 if target>start else -1
        return (len(samples)>=4 and max(samples)-min(samples)<=2 and
                0<(target-actual)*direction<=manual_offset_limit(start,target) and
                (actual-start)*direction>=record['minimum_observable_change_ticks'])
    except (KeyError,TypeError,ValueError):return False


def stop_evidence_ok(record):
    return (record.get('schema')=='commission-v3' and record.get('stop_test') is True
            and record.get('status')=='stop_evidence_recorded_review_required'
            and record.get('motion_requested') is True
            and record.get('stop_evidence',{}).get('stop_evidence_supported') is True and wire_ok(record))


def evidence_store(folder):
    folder=Path(folder)
    try:
        machine=Path('/etc/machine-id').read_text(encoding='utf-8').strip()
        imports=json.loads((folder/'factory_imports.json').read_text(encoding='utf-8'))
        robot=json.loads((folder/'config_at_start/robot.json').read_text(encoding='utf-8'))
        config=json.loads((folder.parents[2]/'config/robot.json').read_text(encoding='utf-8'))
        if not machine or robot!=config:return None
        identity=[machine,imports['node']['sha256'],imports['sdk']['sha256'],robot]
    except (OSError,ValueError,KeyError,IndexError):return None
    key=hashlib.sha256(json.dumps(identity,sort_keys=True).encode()).hexdigest()
    return Path.home()/'.local/state/jetrover-adaptive/commission'/key


def evidence_records(folder):
    roots=[Path(folder)/'commission']
    store=evidence_store(folder)
    if store is not None:roots.append(store)
    for root in roots:
        for path in root.glob('*/result.json'):
            try:record=json.loads(path.read_text(encoding='utf-8'))
            except (OSError,ValueError):continue
            yield path,record


def save_reusable_evidence(folder,record):
    if not (step_evidence_ok(record) or stop_evidence_ok(record)):return
    store=evidence_store(folder)
    if store is None:return
    from .test_session import atomic_json
    kind='stop' if record['stop_test'] else 'step'
    target=store/(record['joint']+'_'+kind)/'result.json'
    target.parent.mkdir(parents=True,exist_ok=True)
    atomic_json(target,record)


def commission_identity(folder):
    imports=json.loads((folder/'factory_imports.json').read_text(encoding='utf-8'))
    robot=json.loads((folder/'config_at_start/robot.json').read_text(encoding='utf-8'))
    return {'driver':{name:imports[name]['sha256'] for name in ('node','sdk')},
            'config_sha256':hashlib.sha256(json.dumps(robot,sort_keys=True).encode()).hexdigest()}


def export_reusable_evidence(folder):
    folder=Path(folder)
    try:identity=commission_identity(folder)
    except (OSError,ValueError,KeyError):return None
    records={}
    for _,record in evidence_records(folder):
        if record.get('config_sha256')!=identity['config_sha256']:continue
        if step_evidence_ok(record) or stop_evidence_ok(record):
            records.setdefault((record['joint'],record['stop_test']),record)
    return dict(identity,records=list(records.values()))


def import_packaged_evidence(folder,path):
    """The operator explicitly confirms this is the same physical robot."""
    folder=Path(folder)
    store=evidence_store(folder)
    if store is None:raise ValueError('本机设备或配置身份不可确认')
    bundle=json.loads(Path(path).read_text(encoding='utf-8'))
    identity=commission_identity(folder)
    config_hash=identity['config_sha256']
    if any(bundle.get(key)!=value for key,value in identity.items()):
        raise ValueError('厂家驱动或关节配置与打包记录不符')
    imported=[]
    for record in bundle['records']:
        joint=record['joint']
        label=joint+('停止试验' if record['stop_test'] else '角度试验')
        if record['config_sha256']!=config_hash or label not in required_joint_evidence(folder,[joint]):continue
        if stop_evidence_ok(record) or step_evidence_ok(record):
            save_reusable_evidence(folder,record)
            imported.append(label)
    return imported


def restore_reviewed_evidence(folder,manifest):
    """Restore only reviewed records still present in this robot's own backup."""
    manifest=Path(manifest)
    if not manifest.is_file():return []
    data=json.loads(manifest.read_text(encoding='utf-8'))
    store=evidence_store(folder)
    if store is None:return []
    root=Path(folder).parents[2]
    for project in root.parent.glob('jetrover-adaptive*'):
        source=project/'runs/sessions'/data['session']
        if not source.is_dir() or evidence_store(source)!=store:continue
        restored=[]
        for item in data['records']:
            path=source/'commission'/item['directory']/'result.json'
            if not path.is_file():continue
            payload=path.read_bytes()
            if hashlib.sha256(payload).hexdigest()!=item['sha256']:continue
            record=json.loads(payload)
            if record.get('joint')!=item['joint'] or bool(record.get('stop_test'))!=item['stop_test']:continue
            if not (step_evidence_ok(record) or stop_evidence_ok(record)):continue
            label=item['joint']+('停止试验' if item['stop_test'] else '角度试验')
            if label not in required_joint_evidence(folder,[item['joint']]):continue
            save_reusable_evidence(folder,record)
            restored.append(item['directory'])
        if restored:return restored
    return []


def required_joint_evidence(folder,joints):
    records=[record for _,record in evidence_records(folder)]
    missing=[]
    for joint in joints:
        step=any(r.get('joint')==joint and step_evidence_ok(r) for r in records)
        stop=any(r.get('joint')==joint and stop_evidence_ok(r) for r in records)
        if not step:missing.append(joint+'角度试验')
        if not stop:missing.append(joint+'停止试验')
    return missing

def validate_trial_plan(plan,folder,current,model_hash,scene_hash,config_hash,now=None):
    from .workflow import digest
    if digest({k:v for k,v in plan.items() if k!='trial_sha256'})!=plan.get('trial_sha256'):raise ValueError('试运行预览内容已改变，重新预览')
    if plan.get('status')!='factory_trial_planned':raise ValueError('不是本入口的受限试运行预览')
    age=(time.time() if now is None else now)-float(plan.get('created_unix',0))
    if not 0<=age<=120 or plan.get('session_folder')!=str(folder):raise ValueError('预览过期或会话已改变')
    changed=[name for key,name,current_hash in (
        ('model_sha256','机器人模型',model_hash),('scene_signature','MoveIt碰撞场景',scene_hash),
        ('config_sha256','规划或关节配置',config_hash)) if plan.get(key)!=current_hash]
    if changed:raise ValueError('执行前发现'+'、'.join(changed)+'改变，重新采集预览')
    if set(current)!=set(plan['start']) or any(abs(current[n]-plan['start'][n])>math.radians(1.2) for n in current):
        raise ValueError('实测起点改变，重新采集预览')
    if plan.get('task',{}).get('imaging',{}).get('center_first'):
        if not adaptive_duration(current,plan['goal'])<=plan['duration_s']<=MAX_COMMAND_DURATION_S:
            raise ValueError('实际起点下预计速度超限，请重新规划')
    else:
        bounded_goal(current,plan['goal'])
    missing=required_joint_evidence(folder,plan['moving_joints'])
    if missing:raise ValueError('首次验收还需先做：'+'、'.join(missing))
