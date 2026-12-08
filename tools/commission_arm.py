#!/usr/bin/env python3
"""Bounded first-motion evidence. Requires a live healthy managed session."""
import argparse
import json
from pathlib import Path
import sys
import time
import uuid
import hashlib
import math
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from inspection.trial_policy import STOP_TRIAL_DEGREES,STOP_TRIAL_TICKS


def limited_goal(mapping,state,joint,delta,stop_test=False):
    limit=STOP_TRIAL_DEGREES if stop_test else 20.
    if not np.isfinite(delta) or not 0<abs(delta)<=limit:raise ValueError('首次试验步长超出限制')
    if joint not in mapping.config['arm_joints']:raise ValueError('不允许试验抓手或其他关节')
    goal=dict(state);goal[joint]+=math.radians(delta)
    before=mapping.to_pulse(joint,state[joint]);target=mapping.to_pulse(joint,goal[joint])
    maximum=STOP_TRIAL_TICKS if stop_test else 83
    if abs(target-before)>maximum:target=before+(maximum if target>before else -maximum)
    mapping.to_rad(joint,target)
    if not 0<abs(target-before)<=maximum:raise ValueError(f'本次试验最多{maximum}刻度')
    if not stop_test and abs(target-before)<6:raise ValueError('诊断步长不足6刻度，难以区别本机波动；默认2度，不发送过小测试')
    goal[joint]=mapping.to_rad(joint,target)
    return goal,before,target


def new_output(folder,joint,stop_test,requested=None):
    output=requested or Path(folder)/'commission'/((joint+'_stop_' if stop_test else joint+'_step_')+uuid.uuid4().hex[:8])
    if output.exists():
        output=output.with_name(output.name+'_'+uuid.uuid4().hex[:8])
        print('原目录已存在，保留原记录；本次改用：'+str(output),flush=True)
    output.mkdir(parents=True,exist_ok=False)
    return output


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--joint',choices=['joint1','joint2','joint3','joint4','joint5'],default='joint1')
    parser.add_argument('--delta-deg',type=float,default=2.)
    parser.add_argument('--stop-test',action='store_true')
    parser.add_argument('--duration',type=float,default=2.)
    parser.add_argument('--preview-only',action='store_true')
    parser.add_argument('--approved-preview',type=Path)
    parser.add_argument('--out',type=Path)
    args=parser.parse_args()
    report={'schema':'commission-v3','status':'not_started','motion_requested':False,
            'acceptance_flags_changed':False,'joint':args.joint,'stop_test':args.stop_test,'samples':[]}
    arm=None;node=None;initialized=False;out=None;folder=None;scope=None;scope_entered=False
    def save():
        if out:(out/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    def check_cancel():
        progress=globals().get('PROGRESS_PATH')
        parent=progress.parent if progress else out
        if parent is not None and (parent/'cancel.request').exists():
            raise InterruptedError('已请求停止当前手动任务')
    def wait_motion(seconds):
        deadline=time.monotonic()+seconds
        while (remaining:=deadline-time.monotonic())>0:
            check_cancel();time.sleep(min(.1,remaining))
    def phase(message):
        check_cancel()
        path=globals().get('PROGRESS_PATH') or (out/'progress.json' if out else None)
        if path:
            path.parent.mkdir(parents=True,exist_ok=True)
            path.write_text(json.dumps({'stage':message},ensure_ascii=False),encoding='utf-8')
    try:
        from inspection.commission_checks import (active_session,require_prior_step,stop_evidence,rest_profile,
            confirmation_issues,observe_endpoint,non_target_margin_ticks,SETTLE_SAMPLES)
        from inspection.trial_policy import manual_offset_limit,minimum_manual_duration,save_reusable_evidence
        folder=active_session(ROOT)
        out=new_output(folder,args.joint,args.stop_test,args.out)
        if args.stop_test:report['prior_step']=require_prior_step(folder,args.joint)
        import rclpy
        from inspection.robot_control import PhysicalArm
        cfg=json.loads((ROOT/'config/robot.json').read_text(encoding='utf-8'))
        config_hash=hashlib.sha256(json.dumps(cfg,sort_keys=True).encode()).hexdigest()
        approved=None
        if args.approved_preview:
            approved=json.loads(args.approved_preview.read_text(encoding='utf-8'))
            if (approved.get('status')!='manual_preview_ready' or approved.get('session_folder')!=str(folder)
                or approved.get('config_sha256')!=config_hash or not 0<=time.time()-approved.get('preview_unix',0)<=120):
                raise ValueError('手动预览过期、会话或配置改变，请重新预览')
            args.joint=approved['joint'];args.delta_deg=approved['requested_delta_deg'];args.duration=approved['duration_s']
            args.stop_test=bool(approved.get('stop_test'))
            if args.joint not in cfg['arm_joints']:raise ValueError('预览关节无效')
            report.update(joint=args.joint,stop_test=args.stop_test)
            if args.stop_test:report['prior_step']=require_prior_step(folder,args.joint)
        if not np.isfinite(args.duration) or not 2<=args.duration<=10:raise ValueError('诊断运动时间只允许2—10秒')
        if not args.stop_test and args.duration<minimum_manual_duration(args.delta_deg):
            raise ValueError(f'本次最短允许 {minimum_manual_duration(args.delta_deg):.2f} 秒，尚未发送')
        rclpy.init();initialized=True;node=rclpy.create_node('inspection_first_arm_test')
        def wait(future,timeout=8):
            rclpy.spin_until_future_complete(node,future,timeout_sec=timeout)
            if not future.done():
                future.cancel()
                (ROOT/'runs/feedback_fault.txt').write_text('前台验收RPC超时，拒绝后续请求；先结束本轮。',encoding='utf-8')
                raise TimeoutError('读取实际舵机位置超时')
            response=future.result()
            if response is None:raise RuntimeError('舵机响应为空')
            return response
        arm=PhysicalArm(node,cfg,wait,check_cancel,writable=True)
        scope=arm.motion_scope('首次停止验收' if args.stop_test else '首次小步验收');scope.__enter__();scope_entered=True
        print('已独占前台验收；后台持续扫描暂停，完成后恢复。',flush=True)
        states=[];report['pre_motion_reads']=[]
        print('先采5组起点读数（间隔0.35秒），记录每个关节的刻度波动。',flush=True)
        for index in range(5):
            phase('读取起点 %d/5'%(index+1))
            state=arm.read();states.append(state)
            raw={n:arm.mapping.to_pulse(n,v) for n,v in state.items()}
            report['pre_motion_reads'].append({'index':index+1,'raw':raw});save()
            print('起点 %d/5：%s'%(index+1,raw),flush=True)
            if index<4:time.sleep(.35)
        profile=rest_profile(states,arm.mapping,args.joint);report['rest_profile']=profile;save()
        if not profile['permitted_for_bounded_trial']:
            raise ValueError('起点波动超过受限诊断范围；'+'；'.join(profile['violations']))
        fresh=profile['median_state']
        goal,before,target=limited_goal(arm.mapping,fresh,args.joint,args.delta_deg,args.stop_test)
        initial_noise=profile['per_joint'][args.joint]['span_ticks']
        minimum_signal=max(6,2*(initial_noise+2)) if args.stop_test else max(6,2*initial_noise+2)
        report['required_signal_ticks']=minimum_signal;save()
        if abs(target-before)<minimum_signal:
            raise ValueError(f'{args.joint}起点波动{profile["per_joint"][args.joint]["span_ticks"]}刻度，本次目标差{abs(target-before)}不足所需{minimum_signal}；未发送。可确认空间后自行选择较大角度，不自动增大')
        if approved:
            goal=approved['goal'];target=arm.mapping.to_pulse(args.joint,goal[args.joint])
            changed=confirmation_issues(fresh,approved['rest_profile'],arm.mapping,args.joint,target,STOP_TRIAL_TICKS if args.stop_test else 83)
            if changed:raise ValueError('预览后起点已变化：'+'；'.join(changed))
        phase('检查选中舵机健康与控制权')
        report['health_before']=arm.health(args.joint)
        arm.ownership()
        report.update(start=fresh,goal=goal,raw_before=before,raw_target=target,status='waiting_for_TEST')
        report['requested_delta_deg']=args.delta_deg
        report.update(duration_s=4. if args.stop_test else args.duration,session_folder=str(folder),config_sha256=config_hash)
        report['quantized_delta_deg']=(target-before)*(-1 if cfg['joints'][args.joint]['flipped'] else 1)*.24
        save();print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)
        if args.preview_only:
            phase('角度预览已准备，尚未运动')
            report.update(status='manual_preview_ready',preview_unix=time.time());save();return 0
        print('只发送指定关节。输入TEST前请检查空间并录像；其他输入取消。',flush=True)
        if not approved and input('输入 TEST：').strip()!='TEST':
            report['status']='cancelled_without_motion';return 0
        if active_session(ROOT)!=folder:raise RuntimeError('确认期间统一会话已改变，取消旧试验')
        actual=arm.read()
        report['confirmation_read']={n:arm.mapping.to_pulse(n,v) for n,v in actual.items()};save()
        changed=confirmation_issues(actual,profile,arm.mapping,args.joint,target,STOP_TRIAL_TICKS if args.stop_test else 83)
        if changed:raise ValueError('确认期间位置变化：'+'；'.join(changed))
        arm.ownership()
        report['health_at_command']=arm.health(args.joint)
        phase('发送本次单关节命令并等待实测')
        try:arm.command(goal,4. if args.stop_test else args.duration,joints=[args.joint])
        finally:
            report['command_evidence']=getattr(arm,'last_command',{})
            report['motion_requested']=bool(report['command_evidence'].get('publication_attempted'))
            save()
        print('驱动回调已处理命令；这不是固件执行确认，下面必须检查实测位置。',flush=True)
        started=time.monotonic()
        def sample(before_stop=False):
            phase('读取停止前位置' if before_stop else '读取运动终点')
            values=arm.read()
            item={'elapsed_s':time.monotonic()-started,'before_stop':before_stop,'joints':values,
                  'raw':arm.mapping.to_pulse(args.joint,values[args.joint])}
            report['samples'].append(item);save()
            print('%.2fs %s 实测刻度=%d%s'%(item['elapsed_s'],args.joint,item['raw'],'（停止请求前）' if before_stop else ''),flush=True)
            return values
        if args.stop_test:
            wait_motion(2.);sample(True)
            arm.stop(joints=[args.joint])
            report.update(stop_requested=True,stop_joints=[args.joint],stop_reason='stop_trial',stop_request_elapsed_s=time.monotonic()-started);save()
        else:wait_motion(args.duration+.1)
        command_start_raw=report['confirmation_read']
        target_raw=dict(command_start_raw,**{args.joint:target})
        noise_by_joint={n:v['span_ticks'] for n,v in profile['per_joint'].items()}
        last=None
        def scan_endpoint():
            nonlocal last
            last=sample()
            return report['samples'][-1]['elapsed_s'],{n:arm.mapping.to_pulse(n,v) for n,v in last.items()}
        scans,stable=observe_endpoint(scan_endpoint,wait_motion,command_start_raw,target_raw,noise_by_joint,
                                     5.5 if args.stop_test else args.duration,stop_test=args.stop_test,manual=True)
        report['final_raw']=arm.mapping.to_pulse(args.joint,last[args.joint])
        samples=report['samples']
        post={n:[scan[n] for scan in scans[-SETTLE_SAMPLES:]] for n in last}
        medians={n:float(np.median(v)) for n,v in post.items()}
        report['final_raw_median']=medians[args.joint]
        report['post_motion_raw']=post
        report['other_joint_changes_ticks']={n:abs(medians[n]-command_start_raw[n]) for n in last if n!=args.joint}
        noise=profile['per_joint'][args.joint]['span_ticks']
        minimum=2 if args.stop_test else max(3,2*noise+2)
        report['minimum_observable_change_ticks']=minimum
        report['observed_position_change']=abs(medians[args.joint]-before)>=minimum
        report['last_two_reads_stable']=stable
        save()
        unexpected=[n for n,v in report['other_joint_changes_ticks'].items() if v>non_target_margin_ticks(noise_by_joint[n])]
        if unexpected:raise RuntimeError('非目标关节超出起点波动范围：'+str({n:report['other_joint_changes_ticks'][n] for n in unexpected}))
        if args.stop_test:
            report['stop_evidence']=stop_evidence(before,target,int(round(medians[args.joint])),samples,report['stop_request_elapsed_s'],noise_ticks=noise)
            if not stable or not report['stop_evidence']['stop_evidence_supported']:
                report['stop_evidence']['stop_evidence_supported']=False
                evidence=report['stop_evidence']
                reasons=[]
                if not evidence['observed_position_change']:
                    reasons.append(f'位移未超过起点波动（需至少 {max(2,noise+2)} 刻度）')
                if not evidence['sampled_beyond_original_end']:
                    reasons.append('末次采样时间不足')
                if not stable or not evidence['post_stop_stable_within_noise_bound']:
                    reasons.append('停止后未确认读数稳定')
                if not evidence['stopped_before_target']:
                    reasons.append('终点未证明留有足够的提前停止余量')
                raise RuntimeError('未取得有效提前停止证据：'+'；'.join(reasons))
            report['status']='stop_evidence_recorded_review_required'
        else:
            if not report['observed_position_change']:raise RuntimeError('未检测到足够区别于刻度抖动的位置变化；不自动增大步长。检查驱动回执、加载状态及实体')
            if not report['last_two_reads_stable']:
                raise RuntimeError(f'指令结束后等待窗内未确认停稳：{args.joint} 目标 {target}，最近读数 {post[args.joint]}')
            final=medians[args.joint]
            command_start=report['confirmation_read'][args.joint]
            direction=1 if target>command_start else -1
            if (final-command_start)*direction < minimum:
                raise RuntimeError('相对发送前位置，未确认向目标方向有效运动')
            error_ticks=abs(final-target)
            residual_ticks=(target-final)*direction
            report['endpoint_error_ticks']=error_ticks
            report['endpoint_signed_residual_ticks']=residual_ticks
            report['endpoint_error_deg']=round(abs(arm.mapping.to_rad(args.joint,final)-goal[args.joint])*180/math.pi,3)
            if error_ticks<=max(2,noise):
                report['status']='first_step_recorded_review_required'
            else:
                recoverable_limit=manual_offset_limit(command_start,target)
                target_span=max(post[args.joint])-min(post[args.joint])
                if residual_ticks<0:
                    raise RuntimeError(f'{args.joint} 越过目标 {error_ticks:g} 刻度（目标 {target}，实测 {final:g}）；结束本轮运动')
                if not (approved and target_span<=2 and 0<residual_ticks<=recoverable_limit):
                    raise RuntimeError(f'{args.joint} 少转 {error_ticks:g} 刻度（目标 {target}，实测 {final:g}）；结束本轮运动')
                report['status']='manual_completed_with_offset'
                report['manual_recovery_limit_ticks']=recoverable_limit
                print(f'【手动完成，有到位偏差】目标 {target}，实测 {final:g}，差 {error_ticks:g} 刻度。可重新读回后继续手动调整。',flush=True)
        report['note']='仅记录证据，须结合实体观察；未自动修改任何验收字段。'
        try:save_reusable_evidence(folder,report)
        except OSError as error:print('本次证据已保存到会话，跨会话归档失败：'+str(error),flush=True)
        return 0
    except BaseException as error:
        report.update(status='failed',error=str(error))
        print('【验收未通过】'+str(error),flush=True)
        if arm is not None and report['motion_requested']:
            try:arm.stop();report.update(stop_requested=True,stop_reason='failure_cleanup')
            except Exception as stop_error:report['stop_error']=str(stop_error)
            (ROOT/'runs/commission_fault.json').write_text(json.dumps({'error':str(error),'result':str(out),'unix':time.time()},ensure_ascii=False),encoding='utf-8')
        return 2
    finally:
        globals()['LAST_REPORT']=report
        save()
        if folder is not None and out is not None and not out.resolve().is_relative_to((folder/'commission').resolve()):
            mirror=new_output(folder,args.joint,args.stop_test)
            (mirror/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
            print('已同时归入本轮自动结果包：'+str(mirror),flush=True)
        print('【最终状态】'+report['status'],flush=True)
        if out:print('结果目录：'+str(out.resolve()),flush=True)
        if scope_entered:scope.__exit__(None,None,None)
        if arm:arm.close()
        if node:node.destroy_node()
        if initialized and rclpy.ok():rclpy.shutdown()


if __name__=='__main__':raise SystemExit(main())
