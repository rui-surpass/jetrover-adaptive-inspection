#!/usr/bin/env python3
"""Factory-model adaptive preview and one bounded, explicitly confirmed trial."""
import argparse
from contextlib import ExitStack
import hashlib
import json
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import run_inspection as legacy
from run_real_inspection import OpticalChain,RealBridge
from inspection.core import CameraChain,Task,solve
from inspection.target_geometry import validate_transform
from inspection.robot_control import PhysicalArm
from inspection.commission_checks import active_session,rest_profile,observe_endpoint,non_target_margin_ticks,SETTLE_SAMPLES
from inspection.trial_policy import (adaptive_duration,bounded_goal,required_joint_evidence,validate_trial_plan,
    manual_offset_limit,JOINT_LIMIT_MARGIN_DEG,MAX_ADAPTIVE_DEGREES,MAX_TRIAL_DEGREES,TRIAL_DURATION_S)
from inspection.workflow import digest
from inspection.frame_feedback import require_frame_feedback
from inspection.job_diagnostics import StartCollision,planning_failure

VOXEL_M=.04
OBSTACLE_PADDING_M=.01
VISIBLE_PREFIX='inspection_visible_'

def fixed_collision_frames(model):
    joints=model.findall('joint')
    roots={link.get('name') for link in model.findall('link')}-{joint.find('child').get('link') for joint in joints}
    if len(roots)!=1:return set()
    children={}
    for joint in joints:
        if joint.get('type')=='fixed':
            children.setdefault(joint.find('parent').get('link'),[]).append(joint.find('child').get('link'))
    frames=set()
    queue=list(roots)
    while queue:
        frame=queue.pop()
        if frame not in frames:
            frames.add(frame)
            queue.extend(children.get(frame,()))
    return frames

def check_interpolated_path(bridge,start,goal):
    swing=max(abs(np.rad2deg(goal[n]-start[n])) for n in start)
    for a in np.linspace(0,1,max(33,int(np.ceil(swing))+1)):
        legacy.check_cancel()
        if not bridge.valid({n:start[n]+float(a)*(goal[n]-start[n]) for n in start}):return False
    return True

def check_goal_margin(chain,start,goal):
    margin=np.deg2rad(JOINT_LIMIT_MARGIN_DEG)
    for name,lo,hi in zip(chain.names,chain.lo,chain.hi):
        if goal[name]!=start[name] and not lo+margin<=goal[name]<=hi-margin:
            raise ValueError(f'{name} 终点未留出 {JOINT_LIMIT_MARGIN_DEG:g}° 关节边界余量')

def search_candidates(chain,start,task,starts):
    maximum=MAX_ADAPTIVE_DEGREES if task.center_first else MAX_TRIAL_DEGREES
    windows=(10.,30.,maximum) if task.center_first else (maximum,)
    limits=chain.lo.copy(),chain.hi.copy()
    candidates=[]
    try:
        if task.center_first:
            margin=np.deg2rad(JOINT_LIMIT_MARGIN_DEG+.24)
            chain.lo+=margin;chain.hi-=margin
        angles=np.array([start[n] for n in chain.names])
        for window in windows:
            span=np.deg2rad(window)
            if np.any(np.maximum(chain.lo,angles-span)>np.minimum(chain.hi,angles+span)):
                continue
            batch=solve(chain,start,task,starts=starts,joint_window_rad=span,
                        progress=lambda i,n:legacy.phase(f'搜索自适应姿态（{window:g}°范围）',completed=i,total=n))
            if task.center_first and batch:
                smallest=min(batch,key=lambda c:c['joint_change_rad'])
                batch=batch[:2]+([smallest] if smallest not in batch[:2] else batch[2:3])
            candidates.extend(batch)
    finally:
        chain.lo[:],chain.hi[:]=limits
    return candidates,maximum

def obstacle_boxes(points,pixels):
    """Enclose each cell's observed points, retaining the margin on every face."""
    cells,indices=np.unique(np.floor(points/VOXEL_M).astype(int),axis=0,return_inverse=True)
    count=len(cells)
    lower=np.full((count,3),np.inf);upper=np.full((count,3),-np.inf)
    uv_min=np.full((count,2),np.iinfo(np.int32).max,dtype=int);uv_max=np.zeros((count,2),dtype=int)
    np.minimum.at(lower,indices,points);np.maximum.at(upper,indices,points)
    np.minimum.at(uv_min,indices,pixels);np.maximum.at(uv_max,indices,pixels)
    return [{'id':VISIBLE_PREFIX+str(i),'cell':cell.tolist(),
             'center_m':((lo+hi)/2).tolist(),'size_m':(hi-lo+2*OBSTACLE_PADDING_M).tolist(),
             'pixel_bounds':[*u0.tolist(),*u1.tolist()]}
            for i,(cell,lo,hi,u0,u1) in enumerate(zip(cells,lower,upper,uv_min,uv_max))]

def save_start_collision(output,capture,contacts,boxes):
    lookup={box['id']:box for box in boxes}
    sources={name:lookup[name] for pair in contacts for name in pair if name in lookup}
    legacy.save(output/'start_collision_contacts.json',{'contacts':contacts,'source_boxes':sources})
    if sources:
        try:
            from PIL import Image,ImageDraw
            with Image.open(capture/'rgb.png') as image:
                marked=image.convert('RGB')
            draw=ImageDraw.Draw(marked)
            for box in sources.values():
                x0,y0,x1,y1=box['pixel_bounds']
                draw.rectangle((x0-2,y0-2,x1+2,y1+2),outline='red',width=2)
            marked.save(output/'start_collision_rgb.png')
        except (OSError,ValueError):
            pass  # The JSON evidence and the collision decision remain available.
    return sources

def visible_obstacles(bridge,capture,task,output=None):
    """Conservative occupied voxels from this capture, in addition to URDF self collision."""
    from inspection.camera_model import rays
    from moveit_msgs.msg import PlanningScene,CollisionObject,PlanningSceneComponents
    from moveit_msgs.srv import ApplyPlanningScene,GetPlanningScene
    from shape_msgs.msg import SolidPrimitive
    from geometry_msgs.msg import Pose
    meta=json.loads((capture/'selection.json').read_text(encoding='utf-8'))
    depth=np.load(capture/'depth_raw.npy',allow_pickle=False)
    v,u=np.mgrid[:depth.shape[0],:depth.shape[1]];z=depth.astype(float)*float(meta['depth_scale_m'])
    mask=np.isfinite(z)&(z>.12)&(z<1.5)
    if mask[::4,::4].sum()<40:raise ValueError('可见深度障碍数据不足，不生成实体试运行')
    pixels=np.stack((u[mask],v[mask]),axis=-1)
    ci=meta['camera_info']
    distortion=[] if meta.get('rectified') else ci.get('D',[])
    points=rays(pixels,np.asarray(meta['K']).reshape(3,3),distortion,ci.get('distortion_model','plumb_bob'))*z[mask,None]
    transform=validate_transform(meta['T_base_camera']);points=points@transform[:3,:3].T+transform[:3,3]
    boxes=obstacle_boxes(points,pixels)
    if len(boxes)>2000:raise ValueError('可见障碍过多，先选择简洁实验区重新采集')
    if output is not None:legacy.save(Path(output)/'visible_scene_voxels.json',{'base_frame':task.frame,'grid_m':VOXEL_M,'padding_m':OBSTACLE_PADDING_M,'boxes':boxes,'calibration_verified':False})
    scene=PlanningScene();scene.is_diff=True;scene.robot_state.is_diff=True
    query=GetPlanningScene.Request();query.components.components=PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
    existing=bridge.call(GetPlanningScene,'/get_planning_scene',query).scene.world.collision_objects
    for old in existing:
        if old.id.startswith(VISIBLE_PREFIX):
            removal=CollisionObject();removal.id=old.id;removal.header.frame_id=task.frame;removal.operation=CollisionObject.REMOVE
            scene.world.collision_objects.append(removal)
    for box in boxes:
        obj=CollisionObject();obj.id=box['id'];obj.header.frame_id=task.frame
        shape=SolidPrimitive();shape.type=SolidPrimitive.BOX;shape.dimensions=box['size_m']
        pose=Pose();pose.orientation.w=1.;pose.position.x,pose.position.y,pose.position.z=box['center_m']
        obj.primitives=[shape];obj.primitive_poses=[pose];obj.operation=CollisionObject.ADD;scene.world.collision_objects.append(obj)
    req=ApplyPlanningScene.Request();req.scene=scene
    if not bridge.call(ApplyPlanningScene,'/apply_planning_scene',req).success:raise ValueError('可见障碍未加入MoveIt')
    return boxes

def run(args):
    import rclpy
    folder=active_session(ROOT);cfg=json.loads((ROOT/'config/real_planning.json').read_text(encoding='utf-8'))
    robot=json.loads((ROOT/'config/robot.json').read_text(encoding='utf-8'))
    config_hash=digest({'planning':cfg,'robot':robot});rclpy.init();bridge=None;scope=ExitStack();attempted=False
    try:
        legacy.phase('核对实体模型与相机运动链')
        bridge=RealBridge(cfg);bridge.arm=PhysicalArm(bridge.node,robot,bridge.wait,legacy.check_cancel,writable=bool(args.approved_plan))
        scope.enter_context(bridge.arm.motion_scope('受限自适应试运行' if args.approved_plan else '自适应规划采样'))
        xml=bridge.parameter('/robot_state_publisher','robot_description')
        planned_xml=bridge.parameter('/move_group','robot_description')
        if ET.tostring(ET.fromstring(xml))!=ET.tostring(ET.fromstring(planned_xml)):raise ValueError('MoveIt与实际TF模型不同')
        if 'mock_components' in xml:raise ValueError('禁止以mock模型执行实体试运行')
        bridge.collision_fixed_frames=fixed_collision_frames(ET.fromstring(xml))
        model_hash=hashlib.sha256(xml.encode()).hexdigest()
        if args.approved_plan:
            plan=json.loads(args.approved_plan.read_text(encoding='utf-8'));task_data=plan['task']
        else:task_data=json.loads(args.task.read_text(encoding='utf-8'))
        if (task_data.get('execution_mode')!='factory_nominal_trial' or task_data.get('source')!='ros_camera'
            or task_data.get('synthetic') or task_data.get('replay_only')):raise ValueError('只接受明确标记为厂家参数试运行的本轮真实相机目标')
        provenance=task_data.get('provenance',{})
        captured=require_frame_feedback(provenance,robot['joints'])
        if provenance.get('optical_frame')!=cfg['optical_frame'] or task_data.get('frame_id')!=cfg['base_frame']:
            raise ValueError('图像光学帧或目标基座与实体模型不一致')
        if not 0<=time.time()-provenance.get('capture_unix',0)<=180:raise ValueError('图像过期，重新采集')
        mount=CameraChain(xml,cfg['base_frame'],cfg['camera_frame'])
        transform=np.linalg.inv(mount.fk(captured))@validate_transform(provenance['T_base_camera_at_capture'])
        chain=OpticalChain(mount,transform);task=Task.parse(task_data)
        # Solver bounds must also respect the exported servo pulse range.
        for i,name in enumerate(chain.names):
            spec=robot['joints'][name]
            bounds=sorted([bridge.arm.mapping.to_rad(name,spec['min_pulse']),bridge.arm.mapping.to_rad(name,spec['max_pulse'])])
            chain.lo[i]=max(chain.lo[i],bounds[0]);chain.hi[i]=min(chain.hi[i],bounds[1])
        states=[]
        for i in range(5):
            legacy.phase('读取规划起点',completed=i+1,total=5)
            states.append(bridge.arm.read())
            if i<4:time.sleep(.35)
        # Each potentially moving joint must meet the same target-noise bound as manual tests.
        profile=rest_profile(states,bridge.arm.mapping,cfg['joint_names'][0]);start=profile['median_state']
        legacy.save(args.out/'start_readings.json',{'states':states,'profile':profile})
        if max(abs(start[n]-captured[n]) for n in start)>np.deg2rad(1.2):raise ValueError('采图后姿态变化，重新采图')
        bridge.fk_check(chain,start)
        if args.approved_plan:
            legacy.phase('复核预览、场景与关节控制证据')
            scene_now=bridge.scene_signature()
            keys=('model_sha256','scene_signature','config_sha256','scene_components','scene_transform_info')
            comparison={'planned':{key:plan.get(key) for key in keys},
                        'execution':dict(zip(keys,(model_hash,scene_now,config_hash,
                                                   getattr(bridge,'scene_component_hashes',{}),
                                                   getattr(bridge,'scene_transform_info',{}))))}
            legacy.save(args.out/'scene_revalidation.json',comparison)
            validate_trial_plan(plan,folder,start,model_hash,scene_now,config_hash)
            goal=plan['goal'];moving=plan['moving_joints'];duration=plan['duration_s']
            if task.center_first:check_goal_margin(chain,start,goal)
            if not moving:return {'status':'already_at_target','endpoint_metrics':task.metrics(chain.fk(start))}
            for name in moving:
                p=rest_profile(states,bridge.arm.mapping,name)
                if not p['permitted_for_bounded_trial']:raise ValueError('起点波动超限：'+'；'.join(p['violations']))
                signal=abs(bridge.arm.mapping.to_pulse(name,goal[name])-bridge.arm.mapping.to_pulse(name,start[name]))
                if signal<max(6,2*p['per_joint'][name]['span_ticks']+2):raise ValueError('本次计划变化小于可辨波动：'+name+'；重新采图，不自动加角度')
                bridge.arm.health(name)
            # This is the actual factory SDK straight joint interpolation, checked separately from MoveIt.
            if not check_interpolated_path(bridge,start,goal):raise ValueError('实际直线关节路径碰撞，不发送命令')
            checked_scene=bridge.scene_signature()
            if checked_scene!=scene_now:
                comparison['after_path_check']={'scene_signature':checked_scene,
                                               'scene_components':getattr(bridge,'scene_component_hashes',{}),
                                               'scene_transform_info':getattr(bridge,'scene_transform_info',{})}
                legacy.save(args.out/'scene_revalidation.json',comparison)
                raise ValueError('实际路径复核期间 MoveIt 碰撞场景改变，请重新规划')
            legacy.check_cancel()
            bridge.arm.ownership();attempted=True
            legacy.phase('发送本次受限调姿，等待实测')
            try:bridge.arm.command(goal,float(duration),joints=moving)
            finally:legacy.save(args.out/'command_evidence.json',getattr(bridge.arm,'last_command',{}))
            for _ in range(duration*5+1):
                legacy.check_cancel()
                time.sleep(.2)
            samples=[];settle_started=time.monotonic()
            to_raw=lambda values:{n:bridge.arm.mapping.to_pulse(n,v) for n,v in values.items()}
            def scan_endpoint():
                legacy.check_cancel()
                values=bridge.arm.read();samples.append(values)
                legacy.save(args.out/'measured_endpoint.json',{'samples':samples,'command':bridge.arm.last_command})
                return time.monotonic()-settle_started,to_raw(values)
            noise={n:values['span_ticks'] for n,values in profile['per_joint'].items()}
            legacy.phase('只读观察关节停稳')
            initial_raw=to_raw(start);target_raw=to_raw(goal)
            _,stable=observe_endpoint(scan_endpoint,time.sleep,initial_raw,target_raw,noise,0.,manual=True)
            if not stable:raise ValueError('自动调姿等待窗内未确认停稳，请核对终点读回')
            samples_at_rest=samples[-SETTLE_SAMPLES:]
            actual={n:float(np.median([s[n] for s in samples_at_rest])) for n in start}
            legacy.save(args.out/'measured_endpoint.json',{'samples':samples,'actual':actual,'command':bridge.arm.last_command})
            actual_raw=to_raw(actual)
            offsets={n:actual_raw[n]-target_raw[n] for n in moving}
            stable_offsets={}
            for n in moving:
                before=initial_raw[n];after=actual_raw[n];target=target_raw[n]
                if abs(after-before)<max(2,profile['per_joint'][n]['span_ticks']+2) or (after-before)*(target-before)<=0:raise ValueError('未观察到指定方向的有效运动：'+n)
                if abs(offsets[n])>max(3,noise[n]):
                    if offsets[n]*(target-before)>=0 or abs(offsets[n])>manual_offset_limit(before,target):
                        raise ValueError(f'{n} 实测终点偏差 {abs(offsets[n])} 刻度，超出有界终点要求')
                    stable_offsets[n]=offsets[n]
            if any(abs(value-initial_raw[n])>non_target_margin_ticks(noise[n])
                   for n,value in to_raw(actual).items() if n not in moving):raise ValueError('非目标关节明显变化')
            metrics=task.metrics(chain.fk(actual))
            legacy.save(args.out/'endpoint_metrics.json',metrics)
            if not bridge.valid(actual):raise ValueError('实测停稳姿态未通过场景碰撞检查')
            if not metrics['accepted']:raise ValueError('实体已运动，但实测终点未满足拍摄要求；不自动追近重试')
            return {'status':'factory_trial_executed','joints_rad':actual,'endpoint_metrics':metrics,
                    'stable_offsets_ticks':stable_offsets,'calibration_verified':False,
                    'requires_fresh_image':True,'motion_requested':True}
        legacy.phase('从本帧深度建立可见障碍')
        capture=Path(provenance['capture_folder'])
        boxes=visible_obstacles(bridge,capture,task,args.out)
        legacy.phase('检查规划起点碰撞')
        if not bridge.valid(start):
            contacts=getattr(bridge,'last_validity_contacts',[])
            sources=save_start_collision(args.out,capture,contacts,boxes)
            if sources:
                links=sorted({name for pair in contacts if any(n in sources for n in pair) for name in pair if name not in sources})
                part='车身或履带' if set(links)<={'base_link','wheel_link'} else '、'.join(links)
                message=f'当前{part}与相机深度生成的障碍重叠。请检查车身附近的台面和障碍，确认间隙后重新采图。'
                if (args.out/'start_collision_rgb.png').is_file():
                    message+='诊断目录中有红框标出的障碍来源图。'
            else:
                brief='；'.join(f'{a} ↔ {b}' for a,b in contacts[:4])
                message='当前姿态在规划场景中无效'+('（'+brief+'）' if brief else '，MoveIt 未返回接触对')+'。请保存本轮记录。'
            raise StartCollision(message)
        start_metrics=task.metrics(chain.fk(start))
        if start_metrics['accepted'] and start_metrics['incidence_deg']<=task.incidence_tol:
            return {'status':'already_at_target','endpoint_metrics':start_metrics}
        candidates,maximum=search_candidates(chain,start,task,cfg['search_starts'])
        rejected=[]
        prepared={}
        motion_profiles={n:rest_profile(states,bridge.arm.mapping,n) for n in cfg['joint_names']}
        for index,candidate in enumerate(candidates,1):
            legacy.phase('核对候选路径',completed=index,total=len(candidates))
            goal=dict(start);goal.update(candidate['joints'])
            try:
                for n in cfg['joint_names']:goal[n]=bridge.arm.mapping.to_rad(n,bridge.arm.mapping.to_pulse(n,goal[n]))
                bounded_goal(start,goal,maximum)
            except ValueError as error:
                rejected.append({'candidate':index,'reason':str(error)});continue
            moving=[n for n in cfg['joint_names'] if abs(bridge.arm.mapping.to_pulse(n,goal[n])-bridge.arm.mapping.to_pulse(n,start[n]))>=max(6,2*profile['per_joint'][n]['span_ticks']+2)]
            if not moving:
                rejected.append({'candidate':index,'reason':'关节改变量小于可辨波动'});continue
            unstable=[n for n in moving if not motion_profiles[n]['permitted_for_bounded_trial']]
            if unstable:
                rejected.append({'candidate':index,'reason':'候选需要尚未停稳的关节：'+'、'.join(unstable)});continue
            # Omit sub-noise commands, then recheck metrics and exactly what will be sent.
            for n in goal:
                if n not in moving:goal[n]=start[n]
            try:
                if task.center_first:check_goal_margin(chain,start,goal)
                duration=adaptive_duration(start,goal) if task.center_first else TRIAL_DURATION_S
            except ValueError as error:
                rejected.append({'candidate':index,'reason':str(error)});continue
            metrics=task.metrics(chain.fk(goal))
            if not metrics['accepted']:
                rejected.append({'candidate':index,'reason':'量化及省略小步后不满足拍摄要求','metrics':metrics});continue
            key=tuple(goal[n] for n in cfg['joint_names'])
            prepared.setdefault(key,(index,goal,moving,metrics,duration))
        ordered=list(prepared.values())
        if task.center_first:
            ordered.sort(key=lambda entry:(np.ceil(max(0.,entry[3]['incidence_deg']-task.incidence_tol)/5.),
                                           sum((entry[1][n]-start[n])**2 for n in entry[2])))
        # Prefer a candidate that can be executed with the available evidence.
        # Keep the existing imaging order within both groups.
        ordered=[(entry,required_joint_evidence(folder,entry[2])) for entry in ordered]
        ordered.sort(key=lambda item:bool(item[1]))
        for (index,goal,moving,metrics,duration),missing in ordered:
            legacy.phase('检查实际关节插值路径',completed=index,total=len(candidates))
            if not check_interpolated_path(bridge,start,goal):
                rejected.append({'candidate':index,'reason':'实际发送的关节插值路径有碰撞',
                                 'contacts':getattr(bridge,'last_validity_contacts',[])});continue
            legacy.phase('调用 MoveIt 关节路径规划',completed=index,total=len(candidates))
            try:
                response,_=bridge.plan(chain,start,{n:goal[n] for n in cfg['joint_names']})
            except legacy.CandidatePathRejected as error:
                rejected.append({'candidate':index,'reason':str(error)});continue
            from trajectory_msgs.msg import JointTrajectoryPoint
            jt=response.trajectory.joint_trajectory;jt.joint_names=list(cfg['joint_names']);jt.points=[]
            for values,seconds in [(start,0),(goal,duration)]:
                point=JointTrajectoryPoint();point.positions=[values[n] for n in jt.joint_names];point.time_from_start.sec=seconds;jt.points.append(point)
            bridge.preview(response,bridge.markers(task,chain.fk(goal)),3)
            # MoveIt planning may refresh transforms. Seal the scene used by the final SDK-path check.
            scene=bridge.scene_signature()
            if not check_interpolated_path(bridge,start,goal) or bridge.scene_signature()!=scene:
                rejected.append({'candidate':index,'reason':'规划后碰撞场景变化或实际路径已无效'})
                continue
            result={'status':'factory_trial_planned','created_unix':time.time(),'session_folder':str(folder),
                    'start':start,'goal':goal,'moving_joints':moving,'task':task_data,'model_sha256':model_hash,
                    'config_sha256':config_hash,'scene_signature':scene,'scene_components':getattr(bridge,'scene_component_hashes',{}),
                    'scene_transform_info':getattr(bridge,'scene_transform_info',{}),
                    'visible_obstacle_voxels':len(boxes),
                    'pending_joint_tests':missing,'endpoint_metrics':metrics,
                    'calibration_verified':False,'maximum_joint_change_deg':maximum,'duration_s':duration,
                    'limitations':['只覆盖可见深度障碍及URDF自碰撞，未证明未观测空间安全','厂家参数和实际安装精度未独立验证']}
            result['trial_sha256']=digest(result)
            legacy.save(args.out/'candidate_checks.json',{'selected':index,'rejected':rejected})
            legacy.save(args.out/'approved_plan.json',result)
            return result
        legacy.save(args.out/'candidate_checks.json',{'selected':None,'rejected':rejected,'start_metrics':start_metrics})
        if task.center_first and start_metrics['accepted']:
            return {'status':'already_at_target','endpoint_metrics':start_metrics}
        if candidates:
            reasons=list(dict.fromkeys(item['reason'] for item in rejected))
            detail='主要原因：'+'；'.join(reasons[:3])+'。' if reasons else ''
            raise ValueError(f'找到 {len(candidates)} 个成像候选，但没有通过全部路径和执行约束。{detail}请调整观察起点后重采。')
        message='在本次关节范围内未找到符合拍摄要求的姿态。'
        if 'incidence_deg' in start_metrics:
            message+=(f'起点观察斜角 {start_metrics["incidence_deg"]:.1f}°（{"优先目标" if task.center_first else "上限"} {task.incidence_tol:g}°），'
                      f'光轴偏差 {start_metrics["aim_error_deg"]:.1f}°（上限 {task.aim_tol:g}°）。')
        raise ValueError(message+'请先让相机更正对试板、裂纹接近画面中心，再重新采图。')
    except BaseException as error:
        if attempted:
            try:bridge.arm.stop()
            finally:(ROOT/'runs/commission_fault.json').write_text(json.dumps({'error':str(error),'result':str(args.out)}),encoding='utf-8')
        raise
    finally:
        scope.close()
        if bridge:
            if hasattr(bridge,'arm'):bridge.arm.close()
            bridge.node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

def main():
    p=argparse.ArgumentParser();source=p.add_mutually_exclusive_group(required=True)
    source.add_argument('--task',type=Path);source.add_argument('--approved-plan',type=Path)
    p.add_argument('--out',required=True,type=Path);args=p.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    legacy.PROGRESS_PATH=args.out/'progress.json';legacy.CANCEL_PATH=args.out/'cancel.request'
    try:result=run(args);code=0
    except BaseException as e:
        import traceback
        (args.out/'traceback.txt').write_text(traceback.format_exc(),encoding='utf-8')
        try:evidence=json.loads((args.out/'command_evidence.json').read_text(encoding='utf-8'))
        except (OSError,ValueError):evidence={}
        requested=bool(evidence.get('publication_attempted'))
        result=planning_failure(e,args.out,requested);code=2
    legacy.save(args.out/'result.json',result);print(json.dumps(result,ensure_ascii=False,indent=2));return code

if __name__=='__main__':raise SystemExit(main())
