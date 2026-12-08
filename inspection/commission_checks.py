"""First-motion prerequisites and result classification. No ROS or robot commands."""
import json
from pathlib import Path
import time
import numpy as np

SETTLE_GRACE_S=3.0
SETTLE_SAMPLES=4


def non_target_margin_ticks(noise):
    return max(4,noise+1)


def endpoint_window(scans,start,goal,noise,*,manual=False):
    """Check the actual command envelope and report whether recent feedback is settled."""
    latest=scans[-1]
    for name,before in start.items():
        target=goal[name]
        margin=max(2,noise[name]) if target!=before else non_target_margin_ticks(noise[name])
        if not min(before,target)-margin<=latest[name]<=max(before,target)+margin:
            if target!=before:
                raise RuntimeError(f'{name} 超出本次运动范围（反向或越过目标）：起点 {before}，目标 {target}，实测 {latest[name]}')
            offset=latest[name]-before
            sign=1 if offset>0 else -1
            recent=[scan[name] for scan in scans[-3:]]
            repeated=sum(sign*(value-before)>margin for value in recent)>=2
            if abs(offset)>margin+2 or repeated:
                raise RuntimeError(f'{name} 非目标关节持续或明显偏移：起点 {before}，最近读数 {recent}')
        if target!=before:
            sign=1 if target>before else -1
            retreat=max(sign*(scan[name]-latest[name]) for scan in scans)
            limit=max(3,noise[name]+1)
            recent=[sign*scan[name] for scan in scans[-3:]]
            drifting=(len(recent)==3 and recent[0]>recent[1]>recent[2] and recent[0]-recent[2]>2)
            if retreat>max(limit,8 if manual else limit) or (retreat>limit and (not manual or drifting)):
                raise RuntimeError(f'{name} 接近目标后反向退回 {retreat} 刻度')
    if len(scans)<SETTLE_SAMPLES:return False
    recent=scans[-SETTLE_SAMPLES:]
    for name,before in start.items():
        values=[scan[name] for scan in recent]
        moving=goal[name]!=before
        margin=max(2,noise[name]) if moving else non_target_margin_ticks(noise[name])
        if not moving and any(abs(value-before)>margin for value in values):return False
        if max(values)-min(values)>margin:return False
        if moving and abs(sum(values[:2])-sum(values[-2:]))>2:return False
    return True


def observe_endpoint(sample,wait,start,goal,noise,earliest,*,stop_test=False,manual=False):
    scans=[]
    for _ in range(32):
        elapsed,raw=sample()
        scans.append(raw)
        stable=endpoint_window(scans,start,goal,noise,manual=manual)
        near=all(abs(raw[n]-goal[n])<=max(2,noise[n]) for n in goal if goal[n]!=start[n])
        if stable and elapsed>=earliest and (near or stop_test):return scans,True
        if elapsed>=earliest+SETTLE_GRACE_S:return scans,stable
        wait(.25)
    return scans,False


def rest_profile(states,mapping,joint):
    """Bounded diagnostic rest check in native ticks, not a precision acceptance."""
    if len(states)<5:raise ValueError('起点至少需要5次完整读回')
    raw=[{n:mapping.to_pulse(n,state[n]) for n in mapping.joints} for state in states]
    stats={};violations=[];median_state={}
    for name in mapping.joints:
        values=[row[name] for row in raw]
        center=int(round(float(np.median(values))))
        span=max(values)-min(values)
        drift=abs(float(np.median(values[-2:]))-float(np.median(values[:2])))
        # Noise is recorded first; the command must separately exceed it.
        span_limit=5
        drift_limit=3
        stats[name]={'raw':values,'median_raw':center,'span_ticks':span,'drift_ticks':drift,
                     'span_limit_ticks':span_limit,'drift_limit_ticks':drift_limit}
        median_state[name]=mapping.to_rad(name,center)
        if span>span_limit or drift>drift_limit:
            violations.append(f'{name}: 刻度{values}，范围{span}/{span_limit}，趋势变化{drift:g}/{drift_limit}')
    return {'raw_scans':raw,'per_joint':stats,'median_state':median_state,
            'permitted_for_bounded_trial':not violations,'violations':violations,
            'note':'仅用于一次受限诊断；阈值不是已验证机械精度，不自动放宽。'}


def confirmation_issues(state,profile,mapping,joint,target,max_step_ticks):
    issues=[]
    for name in mapping.joints:
        raw=mapping.to_pulse(name,state[name]);stats=profile['per_joint'][name]
        limit=max(2,stats['span_ticks']) if name==joint else max(4,stats['span_ticks'])
        if abs(raw-stats['median_raw'])>limit:issues.append(f'{name}: 当前{raw}，起点中位{stats["median_raw"]}，允许差{limit}')
        if name==joint and abs(raw-target)>max_step_ticks:issues.append(f'{joint}: 当前到目标超过本次{max_step_ticks}刻度上限')
    return issues


def active_session(root):
    root=Path(root)
    if (root/'runs/commission_fault.json').exists():raise RuntimeError('本轮运动验收已失败；禁止换目录继续运动。先导出、结束本轮并处理原因。')
    try:
        pointer=json.loads((root/'runs/active_session.json').read_text(encoding='utf-8'))
        folder=Path(pointer['folder']).resolve()
        if not folder.is_relative_to((root/'runs/sessions').resolve()):raise ValueError('会话目录无效')
        report=json.loads((folder/'session.json').read_text(encoding='utf-8'))
    except (OSError,ValueError,KeyError) as error:raise RuntimeError('未找到当前统一会话；先运行 bash start.sh real-test 并等待检查通过。') from error
    if report.get('status') not in ('ready_capture',) or not report.get('startup_checks_passed'):
        raise RuntimeError('当前会话未就绪或已故障：'+report.get('message','未知')+'；不执行首次运动')
    if not 0<=time.time()-report.get('heartbeat_unix',0)<=6:raise RuntimeError('会话心跳已过期，不执行首次运动')
    return folder


def require_prior_step(folder,joint):
    from .trial_policy import evidence_records,step_evidence_ok
    for p,r in evidence_records(folder):
        if r.get('joint')==joint and step_evidence_ok(r):return str(p)
        if (r.get('schema') in ('commission-v2','commission-v3') and r.get('joint')==joint and not r.get('stop_test') and r.get('status')=='first_step_recorded_review_required'
            and r.get('observed_position_change') and r.get('last_two_reads_stable') and r.get('command_evidence',{}).get('driver_receipt')):
            return str(p)
    raise RuntimeError('还没有该关节成功小步记录。先完成一次角度试验并观察确认，再做停止试验。')


def stop_evidence(before,target,final,samples,stop_time,noise_ticks=0):
    posts=[s for s in samples if not s.get('before_stop')]
    values=[s['raw'] for s in posts]
    moved=any(abs(s['raw']-before)>=max(2,noise_ticks+2) for s in samples)
    at_end=bool(posts and posts[-1]['elapsed_s']>=5.5)
    stable=bool(len(values)>=3 and max(values[-3:])-min(values[-3:])<=max(1,noise_ticks))
    between=min(before,target)<final<max(before,target)
    clear_short=abs(final-target)>=max(2,noise_ticks+2)
    return {'observed_position_change':moved,'post_stop_stable_within_one_tick':bool(len(values)>=3 and max(values[-3:])-min(values[-3:])<=1),
            'post_stop_stable_within_noise_bound':stable,'stop_noise_bound_ticks':max(1,noise_ticks),
            'sampled_beyond_original_end':at_end,'stopped_before_target':between and clear_short,
            'stop_request_elapsed_s':stop_time,
            'stop_evidence_supported':bool(moved and stable and at_end and between and clear_short)}
