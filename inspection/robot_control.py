"""Physical JetRover adapter; units and message layout match the exported robot source.

The ROS service is independent of the command cache. Its data still needs field
validation before hardware acceptance. No serial port is opened by this module.
"""
import math
import time
import numpy as np
from pathlib import Path
from contextlib import contextmanager,nullcontext

TICK_RAD=math.radians(240)/1000


class JointMap:
    def __init__(self, config):
        self.config=config
        self.joints=config['joints']
        ids=[v['id'] for v in self.joints.values()]
        if len(ids)!=len(set(ids)) or any(type(i) is not int or not 1<=i<=253 for i in ids):
            raise ValueError('关节ID无效或重复')
        for v in self.joints.values():
            if not 0<=v['min_pulse']<v['max_pulse']<=1000 or not v['min_pulse']<=v['init_pulse']<=v['max_pulse'] or type(v['flipped']) is not bool:
                raise ValueError('关节映射无效')

    def to_rad(self,name,pulse):
        spec=self.joints[name]
        if not math.isfinite(pulse) or not spec['min_pulse']<=pulse<=spec['max_pulse']:
            raise ValueError('实测舵机位置越界：'+name)
        return (spec['init_pulse']-pulse if spec['flipped'] else pulse-spec['init_pulse'])*TICK_RAD

    def to_pulse(self,name,angle):
        spec=self.joints[name]
        if not math.isfinite(angle):raise ValueError('目标关节不是有限数值')
        raw=spec['init_pulse']+(-1 if spec['flipped'] else 1)*angle/TICK_RAD
        if not spec['min_pulse']<=raw<=spec['max_pulse']:
            raise ValueError('目标舵机位置越界：'+name)
        return int(round(raw))

    def parse_feedback(self,response):
        if not response.success or len(response.state)!=len(self.joints):
            raise ValueError('舵机读取失败或返回数量不符')
        positions={}
        for (name,spec),state in zip(self.joints.items(),response.state):
            if list(state.present_id)!=[spec['id']] or len(state.position)!=1:
                raise ValueError('舵机ID或位置读取缺失：'+name+'；success=true不能代替完整反馈')
            positions[name]=self.to_rad(name,float(state.position[0]))
        return positions

    def jog_goal(self,state,name,delta_deg):
        if name not in self.config['arm_joints'] or not math.isfinite(delta_deg) or not 0<abs(delta_deg)<=self.config['max_jog_deg']:
            raise ValueError('点动关节或步长无效')
        goal=dict(state);goal[name]+=math.radians(delta_deg)
        self.to_pulse(name,goal[name])
        return goal


def require_motion(config, automatic=False):
    required=['joint_mapping_verified','feedback_verified','stop_verified','exclusive_control_verified']
    if automatic:required+=['automatic_motion_verified','collision_model_verified']
    missing=[k for k in required if config['acceptance'].get(k) is not True]
    if missing:raise ValueError('实机验收未完成：'+', '.join(missing))


class PhysicalArm:
    def __init__(self, node, config, wait, check_cancel=lambda:None, writable=False):
        from ros_robot_controller_msgs.srv import GetBusServoState
        from ros_robot_controller_msgs.msg import ServosPosition,SetBusServoState
        self.node=node;self.config=config;self.mapping=JointMap(config)
        self.wait=wait;self.check_cancel=check_cancel
        self.service_type=GetBusServoState
        self.client=node.create_client(GetBusServoState,config['read_service'])
        self.positions=node.create_publisher(ServosPosition,config['command_topic'],1) if writable else None
        self.stops=node.create_publisher(SetBusServoState,config['stop_topic'],1) if writable else None
        self.control_owned=False
        self.runtime=Path(__file__).resolve().parents[1]/'runs'

    @contextmanager
    def motion_scope(self,operation='前台运动验收'):
        from .feedback_reliability import control_lease,read_fault
        fault=read_fault(self.runtime)
        if fault:raise RuntimeError(fault)
        with control_lease(self.runtime,operation):
            self.control_owned=True
            try:yield
            finally:self.control_owned=False

    def read(self):
        from .feedback_reliability import read_lock,read_fault
        runtime=getattr(self,'runtime',Path(__file__).resolve().parents[1]/'runs')
        fault=read_fault(runtime)
        if fault:raise RuntimeError(fault)
        scope=nullcontext() if getattr(self,'control_owned',False) else read_lock(runtime/'control_operation.lock',timeout=getattr(self,'read_lock_timeout_s',3.))
        with scope:return self._read()

    def _read(self):
        from ros_robot_controller_msgs.msg import GetBusServoCmd
        from .feedback_reliability import read_lock
        started=time.monotonic()
        self.last_read_timing={'phase':'waiting_for_service'}
        runtime=getattr(self,'runtime',Path(__file__).resolve().parents[1]/'runs')
        try:
            if not self.client.wait_for_service(timeout_sec=5):raise TimeoutError('真实舵机读取服务不可用；请保留A终端最新日志')
            self.last_read_timing['service_wait_s']=time.monotonic()-started
            waiting=time.monotonic();self.last_read_timing['phase']='waiting_for_read_slot'
            with read_lock(runtime/'servo_read.lock',getattr(self,'read_lock_timeout_s',3.),self.check_cancel):
                self.last_read_timing['lock_wait_s']=time.monotonic()-waiting
                from .feedback_reliability import read_fault
                fault=runtime/'feedback_fault.txt'
                reason=read_fault(runtime)
                if reason:raise RuntimeError(reason)
                req=self.service_type.Request()
                for spec in self.mapping.joints.values():
                    command=GetBusServoCmd();command.id=spec['id'];command.get_id=1;command.get_position=1
                    req.cmd.append(command)
                requested=time.monotonic();self.last_read_timing['phase']='waiting_for_response'
                try:response=self.wait(self.client.call_async(req),timeout=8)
                except TimeoutError:
                    fault.write_text('RPC timeout; server work may still be pending. Restart dedicated session before more reads.\n',encoding='utf-8')
                    raise
                finally:self.last_read_timing['response_wait_s']=time.monotonic()-requested
                self.last_read_timing['phase']='validating_reply'
                result=self.mapping.parse_feedback(response)
                self.last_read_timing['phase']='complete'
                return result
        finally:self.last_read_timing['total_s']=time.monotonic()-started

    def health(self,name):
        from ros_robot_controller_msgs.msg import GetBusServoCmd
        from .feedback_reliability import read_lock,read_fault
        if not self.control_owned:raise RuntimeError('健康读取必须由前台验收独占执行')
        fault=read_fault(self.runtime)
        if fault:raise RuntimeError(fault)
        with read_lock(self.runtime/'servo_read.lock',timeout=3.):
            req=self.service_type.Request();cmd=GetBusServoCmd();spec=self.mapping.joints[name]
            cmd.id=spec['id'];cmd.get_id=1;cmd.get_position=1;cmd.get_torque_state=1;cmd.get_voltage=1;cmd.get_temperature=1;req.cmd.append(cmd)
            response=self.wait(self.client.call_async(req),timeout=8)
            if not response.success or len(response.state)!=1:raise RuntimeError('健康查询响应不完整')
            state=response.state[0]
            if list(state.present_id)!=[spec['id']] or any(len(getattr(state,k))!=1 for k in ('position','enable_torque','voltage','temperature')):
                raise RuntimeError('健康查询ID/位置/加载/电压/温度缺失；不发送位置命令')
            self.mapping.to_rad(name,float(state.position[0]))
            health={'id':spec['id'],'position_raw':int(state.position[0]),'torque_enabled':int(state.enable_torque[0]),
                    'voltage_raw':int(state.voltage[0]),'temperature_raw':int(state.temperature[0])}
            if health['torque_enabled']!=1:raise RuntimeError('目标舵机未确认处于加载状态；不自动加载，不发送位置命令：'+str(health))
            return health

    def ownership(self):
        expected=self.config['driver_node']
        def names(infos):return [(i.node_namespace.rstrip('/')+'/'+i.node_name) for i in infos]
        subscribers=names(self.node.get_subscriptions_info_by_topic(self.config['command_topic']))
        if subscribers!=[expected]:raise ValueError('底层命令订阅者不是唯一已知驱动：'+str(subscribers))
        own=self.node.get_fully_qualified_name()
        publishers=names(self.node.get_publishers_info_by_topic(self.config['command_topic']))
        other=[n for n in publishers if n!=own]
        if other or publishers.count(own)!=1:raise ValueError('底层控制来源不唯一，请使用独立实机测试会话：'+str(publishers))

    def stop(self,joints=None):
        if self.stops is None:raise ValueError('只读接口没有运动或停止发布权限')
        from ros_robot_controller_msgs.msg import SetBusServoState,BusServoState
        message=SetBusServoState()
        chosen=list(self.mapping.joints) if joints is None else list(joints)
        if not chosen or len(chosen)!=len(set(chosen)) or any(n not in self.mapping.joints for n in chosen):
            raise ValueError('停止指令的关节集合无效')
        for name in chosen:
            spec=self.mapping.joints[name]
            state=BusServoState();state.present_id=[1,spec['id']];state.stop=[1];message.state.append(state)
        # The topic has no acknowledgement. Callers must subsequently verify measured rest.
        if not self.stops.get_subscription_count():raise RuntimeError('停止命令没有订阅者，不能确认已送达')
        self.stops.publish(message)

    def command(self,goal,duration,joints=None):
        if self.positions is None:raise ValueError('只读接口禁止发送运动命令')
        from ros_robot_controller_msgs.msg import ServosPosition,ServoPosition
        if not math.isfinite(duration) or not .2<=duration<=30:raise ValueError('运动时间必须为0.2—30秒')
        self.check_cancel();self.ownership()
        if set(goal)!=set(self.mapping.joints):raise ValueError('目标关节集合不符')
        chosen=self.config['arm_joints'] if joints is None else list(joints)
        if not chosen or len(chosen)!=len(set(chosen)) or set(chosen)-set(self.config['arm_joints']):
            raise ValueError('不允许控制此关节集合')
        message=ServosPosition();message.duration=float(duration)
        for name,value in goal.items():
            if name not in chosen:continue
            point=ServoPosition();point.id=self.mapping.joints[name]['id'];point.position=self.mapping.to_pulse(name,value)
            message.position.append(point)
        from .feedback_reliability import read_fault
        fault=read_fault(getattr(self,'runtime',Path(__file__).resolve().parents[1]/'runs'))
        if fault:raise RuntimeError(fault)
        if (getattr(self,'runtime',Path(__file__).resolve().parents[1]/'runs')/'commission_fault.json').exists():
            raise RuntimeError('本轮运动验收失败已锁定；禁止继续位置命令，先结束本轮。')
        self.last_command={'publication_attempted':False,'driver_receipt':None}
        deadline=time.monotonic()+2.
        while self.positions.get_subscription_count()!=1:
            self.check_cancel()
            if time.monotonic()>=deadline:raise TimeoutError('位置命令未匹配唯一订阅端；尚未发送，不自动重试')
            time.sleep(.02)
        self.last_command['matched_subscriptions']=1
        self.ownership()
        from .driver_trace import receipt_path
        trace_path=receipt_path(self.runtime);self.command_trace_path=trace_path
        self.command_trace_offset=trace_path.stat().st_size if trace_path.exists() else 0
        since=time.monotonic()
        self.last_command['publication_attempted']=True
        self.positions.publish(message)
        payload={'duration_s':float(duration),'positions':[{'id':int(p.id),'position':int(p.position)} for p in message.position]}
        self.last_command['driver_receipt']=self.wait_command_receipt(payload,since)

    def wait_command_receipt(self,payload,since):
        from .driver_trace import await_receipt
        return await_receipt(self.command_trace_path,payload,since,start_offset=self.command_trace_offset)

    def move_verified(self,goal,automatic=False,expected_start=None):
        require_motion(self.config,automatic)
        current=self.read()
        if set(goal)!=set(current):raise ValueError('运动目标必须完整保留其他实测关节')
        if any(abs(goal[n]-current[n])>.005 for n in current if n not in self.config['arm_joints']):
            raise ValueError('本工作流不控制抓手或非机械臂关节')
        if expected_start is not None and max(abs(current[n]-expected_start[n]) for n in current)>.015:
            raise ValueError('实测起点已经改变，请重新规划')
        delta=max(abs(goal[n]-current[n]) for n in current)
        if delta>self.config['max_segment_rad']:raise ValueError('单段关节变化过大')
        duration=max(self.config['minimum_duration_s'],delta/self.config['max_speed_rad_s'])
        try:
            self.command(goal,duration)
            deadline=time.monotonic()+duration+self.config['arrival_timeout_s']
            consecutive=0;previous=None;earliest=time.monotonic()+duration
            while time.monotonic()<deadline:
                self.check_cancel();self.ownership();actual=self.read()
                if time.monotonic()>deadline:raise TimeoutError('到位反馈返回过晚，未按期验收')
                at_goal=max(abs(actual[n]-goal[n]) for n in goal)<=self.config['arrival_tolerance_rad']
                stable=previous is not None and max(abs(actual[n]-previous[n]) for n in goal)<=self.config['rest_tolerance_rad']
                consecutive=consecutive+1 if at_goal and stable and time.monotonic()>=earliest else 0
                if consecutive>=2:return actual
                previous=actual;time.sleep(.05)
            raise TimeoutError('实体未在时限内实测到位')
        except BaseException as error:
            try:self.stop()
            except Exception as stop_error:
                raise RuntimeError(str(error)+'；停止请求也失败，实体状态未知：'+str(stop_error)) from error
            raise

    def close(self):
        self.node.destroy_client(self.client)
        if self.positions is not None:self.node.destroy_publisher(self.positions)
        if self.stops is not None:self.node.destroy_publisher(self.stops)
