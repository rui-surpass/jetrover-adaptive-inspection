#!/usr/bin/env python3
"""Physical planning / approved trajectory execution, using measured servo feedback."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET
import numpy as np
from contextlib import ExitStack

import run_inspection as legacy
from inspection.core import CameraChain,Task,solve,validate_trajectory
from inspection.target_geometry import validate_transform
from inspection.robot_control import PhysicalArm,require_motion
from inspection.workflow import digest,validate_approved_plan,segmented_positions

ROOT=Path(__file__).resolve().parent
MOTION_POSSIBLE=False


class OpticalChain:
    def __init__(self,mount,transform):
        self.mount=mount;self.transform=validate_transform(transform)
        for name in ('base','camera','names','lo','hi','limits'):
            setattr(self,name,getattr(mount,name))
    def check_state(self,*args):return self.mount.check_state(*args)
    def fk(self,state):return self.mount.fk(state)@self.transform


class RealBridge(legacy.Bridge):
    def current(self):return self.arm.read()
    def fk_check(self,chain,values):
        mount,error=super().fk_check(chain.mount,values)
        return mount@chain.transform,error


def run(args):
    global MOTION_POSSIBLE
    cfg=json.loads((ROOT/'config/real_planning.json').read_text(encoding='utf-8'))
    robot=json.loads((ROOT/'config/robot.json').read_text(encoding='utf-8'))
    if args.task and json.loads(args.task.read_text(encoding='utf-8')).get('execution_mode')=='factory_nominal_trial':
        raise ValueError('厂家参数试运行目标必须使用受限试运行入口，不能进入已验收实体执行')
    if not cfg.get('mount_verified') or cfg.get('T_mount_optical') is None:
        raise ValueError('相机安装矩阵尚未核验；现场快照不足以完成标定')
    if args.approved_plan:require_motion(robot,automatic=True)
    import rclpy
    rclpy.init();bridge=None;motion_scope=ExitStack()
    try:
        bridge=RealBridge(cfg)
        bridge.arm=PhysicalArm(bridge.node,robot,bridge.wait,legacy.check_cancel,writable=bool(args.approved_plan))
        if args.approved_plan:motion_scope.enter_context(bridge.arm.motion_scope('实体轨迹执行'))
        legacy.phase('读取实体模型与独立实测反馈')
        xml=bridge.parameter('/robot_state_publisher','robot_description')
        moveit_xml=bridge.parameter('/move_group','robot_description')
        if any(p.text and 'mock' in p.text for p in ET.fromstring(xml).findall('ros2_control/hardware/plugin')):
            raise ValueError('实体工作流拒绝mock机器人模型')
        if ET.tostring(ET.fromstring(xml))!=ET.tostring(ET.fromstring(moveit_xml)):
            raise ValueError('TF和MoveIt机器人模型不一致')
        chain=OpticalChain(CameraChain(xml,cfg['base_frame'],cfg['camera_frame']),cfg['T_mount_optical'])
        model_hash=hashlib.sha256(xml.encode()).hexdigest();config_hash=digest({'planning':cfg,'robot':robot})
        start=bridge.current();chain.check_state(start,cfg['joint_names'])
        bridge.fk_check(chain,start)
        scene=bridge.scene_signature()
        if args.approved_plan:
            plan=json.loads(args.approved_plan.read_text(encoding='utf-8'))
            validate_approved_plan(plan,model_hash,scene,config_hash,start)
            trajectory=plan['trajectory']['joint_trajectory']
            names=trajectory['joint_names'];points=trajectory['points']
            validate_trajectory(names,[p['positions'] for p in points],
                [p['time_from_start']['sec']+p['time_from_start']['nanosec']*1e-9 for p in points],start,plan['goal'],chain.limits)
            task=Task.parse(plan['task'])
            if task.frame!=chain.base:raise ValueError('规划目标坐标系与实体基座不符')
            previous=start
            try:
                for index,goal in enumerate(segmented_positions(names,[p['positions'] for p in points],start)):
                    legacy.phase('实体分段执行与实测到位',segment=index+1)
                    if bridge.scene_signature()!=scene:raise ValueError('场景已经改变，停止本次执行')
                    # Recheck the exact quantized path to be sent, not only the original plan.
                    rounded=dict(goal)
                    for name in cfg['joint_names']:
                        rounded[name]=bridge.arm.mapping.to_rad(name,bridge.arm.mapping.to_pulse(name,goal[name]))
                    for alpha in np.linspace(0,1,9):
                        sample={n:previous[n]+float(alpha)*(rounded[n]-previous[n]) for n in previous}
                        if not bridge.valid(sample):raise ValueError('实际分段路径碰撞检查未通过')
                    MOTION_POSSIBLE=True
                    previous=bridge.arm.move_verified(rounded,automatic=True,expected_start=previous)
                actual=bridge.current();metrics=task.metrics(chain.fk(actual))
                if not metrics['accepted']:raise ValueError('实测终点不满足拍摄要求')
                return {'status':'real_executed_verified','joints_rad':actual,'endpoint_metrics':metrics,
                        'note':'到位来自舵机读取；图像质量及裂纹可见性需重新采集核验。'}
            except BaseException as error:
                try:bridge.arm.stop()
                except Exception as stop_error:
                    raise RuntimeError(str(error)+'；停止请求未确认：'+str(stop_error)) from error
                raise
        task_data=json.loads(args.task.read_text(encoding='utf-8'))
        if task_data.get('synthetic') or task_data.get('replay_only'):
            raise ValueError('实体自动工作流拒绝合成或离线回放目标')
        provenance=task_data.get('provenance',{})
        age=time.time()-float(provenance.get('capture_unix',0))
        if not 0<=age<=120:raise ValueError('采集已经过期，请停稳重新采集')
        if provenance.get('optical_frame')!=cfg['optical_frame']:raise ValueError('采集与规划的光学坐标系不一致')
        captured=provenance.get('measured_joint_state',{}).get('positions',{})
        if set(captured)!=set(start) or max(abs(captured[n]-start[n]) for n in start)>.015:
            raise ValueError('缺少采集时对应的独立实测关节状态，或采集后机械臂已移动')
        captured_transform=validate_transform(provenance.get('T_base_camera_at_capture'))
        calibrated_transform=chain.fk(captured)
        rotation_error=np.arccos(np.clip((np.trace(captured_transform[:3,:3].T@calibrated_transform[:3,:3])-1)/2,-1,1))
        if np.linalg.norm(captured_transform[:3,3]-calibrated_transform[:3,3])>.005 or rotation_error>np.deg2rad(2):
            raise ValueError('采集TF与经核验的相机安装运动链不一致')
        task=Task.parse(task_data)
        legacy.phase('计算实体拍摄候选姿态')
        if task.metrics(chain.fk(start))['accepted']:
            return {'status':'already_at_target','endpoint_metrics':task.metrics(chain.fk(start))}
        candidates=solve(chain,start,task,starts=cfg['search_starts'],progress=lambda i,n:legacy.phase('搜索拍摄姿态',completed=i,total=n))
        for candidate in candidates:
            goal={n:candidate['joints'][n] for n in cfg['joint_names']}
            full=dict(start);full.update(goal)
            if not bridge.valid(full):continue
            try:response,count=bridge.plan(chain,start,goal)
            except (RuntimeError,ValueError):continue
            final=dict(start);jt=response.trajectory.joint_trajectory
            final.update(zip(jt.joint_names,jt.points[-1].positions))
            metrics=task.metrics(chain.fk(final))
            if not metrics['accepted']:continue
            fresh=bridge.current()
            if bridge.scene_signature()!=scene or max(abs(fresh[n]-start[n]) for n in start)>.015:
                raise ValueError('规划过程中场景或机械臂位置改变')
            from rosidl_runtime_py.convert import message_to_ordereddict
            result={'status':'real_planned_not_executed','created_unix':time.time(),'start':start,'goal':goal,
                    'model_sha256':model_hash,'config_sha256':config_hash,'scene_signature':scene,
                    'task':task_data,'task_sha256':digest(task_data),'trajectory':message_to_ordereddict(response.trajectory),
                    'endpoint_metrics':metrics,'sampled_validity_checks':count,'visibility_checked':False}
            legacy.save(args.out/'approved_plan.json',result)
            bridge.preview(response,bridge.markers(task,chain.fk(final)),3)
            return result
        raise ValueError('未找到满足拍摄要求且路径可行的候选，不发送运动命令')
    finally:
        try:
            if bridge:
                if hasattr(bridge,'arm'):bridge.arm.close()
                bridge.node.destroy_node()
        finally:
            motion_scope.close()
            if rclpy.ok():rclpy.shutdown()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    source=parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--task',type=Path);source.add_argument('--approved-plan',type=Path)
    parser.add_argument('--out',type=Path,required=True);args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    legacy.PROGRESS_PATH=args.out/'progress.json';legacy.CANCEL_PATH=args.out/'cancel.request'
    try:result=run(args);code=0
    except BaseException as error:
        result={'status':'failed','error':str(error),'robot_motion_requested':MOTION_POSSIBLE,
                'motion_state':'requires_measured_stop_check' if MOTION_POSSIBLE else 'not_requested'};code=2
    legacy.save(args.out/'result.json',result)
    print(json.dumps(result,ensure_ascii=False,indent=2))
    return code


if __name__=='__main__':raise SystemExit(main())
