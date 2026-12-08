#!/usr/bin/env python3
"""One terminal: preflight -> measured reads -> factory camera -> RGB-D -> GUI.

No arm motion is requested by this launcher. Continuous feedback is opt-in after
capture/reading coexistence has passed; a read failure is never auto-retried.
"""
import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
import uuid

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from inspection.test_session import TestSession,SessionFailure,atomic_json,verify_deployment
from inspection.feedback_reliability import read_lock,ReadBusy,read_fault
from inspection.session_environment import require_camera_environment


def command(args,timeout=8):
    result=subprocess.run(args,capture_output=True,text=True,encoding='utf-8',errors='replace',timeout=timeout)
    return {'command':args,'code':result.returncode,'stdout':result.stdout,'stderr':result.stderr}


def preflight(session,prepare_services):
    if sys.platform!='linux':raise SessionFailure('此入口在实体机器人Ubuntu运行；Windows使用离线回放。')
    if os.environ.get('ROS_VERSION')!='2' or os.environ.get('ROS_DISTRO')!='humble':
        raise SessionFailure('请从机器人原有ROS2 Humble终端运行；不混用ROS1终端。')
    require_camera_environment(os.environ)
    if any(not os.environ.get(k) for k in ('MACHINE_TYPE','LIDAR_TYPE')):
        raise SessionFailure('厂家机器人模型环境缺失MACHINE_TYPE或LIDAR_TYPE；请使用原有ROS2终端，不猜测机型。')
    missing=[n for n in ('ros2','fuser','xacro') if not shutil.which(n)]
    if missing:raise SessionFailure('缺少工具：'+', '.join(missing)+'；不会自动安装或更改系统。')
    if not os.environ.get('DISPLAY'):raise SessionFailure('没有图形桌面；请在NoMachine中的机器人终端启动。')
    try:
        with read_lock(ROOT/'runs/workbench.lock',timeout=0.):pass
    except ReadBusy:raise SessionFailure('已有工作台窗口；先关闭旧工作台，不重复启动设备。')
    try:
        with read_lock(ROOT/'runs/control_operation.lock',timeout=0.):pass
    except ReadBusy:raise SessionFailure('前台机械臂验收仍在运行；先结束原验收，不重复启动驱动。')
    if not Path('/dev/rrc').exists():raise SessionFailure('厂家控制口/dev/rrc不存在；检查控制板供电与连接。')
    # Import the same Python bindings used by probes and GUI before stopping services.
    imports=command([sys.executable,'-c',
        'import rclpy, cv_bridge, message_filters, tf2_ros, tkinter, numpy; from PIL import Image,ImageTk; '
        'from ament_index_python.packages import get_package_share_directory; '
        '[get_package_share_directory(p) for p in ("peripherals","jetrover_description","ros_robot_controller")]; '
        'r=tkinter.Tk(); r.withdraw(); r.update_idletasks(); r.destroy()'],timeout=10)
    atomic_json(session.folder/'python_environment.json',imports)
    if imports['code']:raise SessionFailure('当前Python或厂家ROS包不完整：'+imports['stderr'][-1500:])
    atomic_json(session.folder/'environment.json',{k:os.environ.get(k) for k in
        ('ROS_VERSION','ROS_DISTRO','ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY','RMW_IMPLEMENTATION',
         'MACHINE_TYPE','LIDAR_TYPE','DEPTH_CAMERA_TYPE','need_compile','DISPLAY')})
    active=[];services={}
    for name in ('start_app_node.service','button_scan.service'):
        services[name]=command(['systemctl','is-active',name],timeout=5)
        state=services[name]['stdout'].strip()
        if state in ('active','activating','reloading'):active.append(name)
        elif state not in ('inactive','failed','unknown'):
            raise SessionFailure('无法确认服务状态：'+name+'；'+str(services[name]))
    atomic_json(session.folder/'services_before.json',services)
    if active:
        if not prepare_services:
            raise SessionFailure('厂家服务仍在运行；先执行 sudo systemctl stop '+' '.join(active))
        session.update('prepare','临时停止厂家占用服务；如提示[sudo]密码，请在此终端输入，字符不会显示。')
        # Authentication happens only on the user's terminal. No password is captured.
        result=subprocess.run(['sudo','systemctl','stop',*active],timeout=45)
        if result.returncode:raise SessionFailure('停止厂家服务失败；不启动新的驱动。')
    for name in active:
        check=command(['systemctl','is-active',name],timeout=5)
        if check['stdout'].strip() not in ('inactive','failed'):raise SessionFailure(name+'尚未停止；不启动驱动。')
    owner=command(['fuser','/dev/rrc'],timeout=5);atomic_json(session.folder/'serial_owner_before.json',owner)
    if owner['code']!=1:
        pids=owner['stdout'].split()
        for pid in pids:
            if pid.isdigit():atomic_json(session.folder/('owner_'+pid+'.json'),command(['ps','-p',pid,'-o','pid,ppid,user,args']))
        raise SessionFailure('控制串口仍被占用或无法确认：'+owner['stdout']+' '+owner['stderr']+'；退出厂家Arm或旧测试，不强杀未知进程。')
    graph=command(['ros2','node','list','--no-daemon','--spin-time','1.0']);atomic_json(session.folder/'nodes_before.json',graph)
    if graph['code']:raise SessionFailure('ROS节点盘点失败：'+graph['stderr'])
    blocked=[n for n in graph['stdout'].split() if n in
             ('/ros_robot_controller','/servo_manager','/controller_manager','/arm_controller',
              '/robot_state_publisher','/inspection_feedback_reader','/inspection_roi_camera_readonly','/inspection_first_arm_test','/inspection_manual_arm')
             or n.startswith('/depth_cam/')]
    if blocked:raise SessionFailure('已有旧会话/相机/工作台：'+str(blocked)+'；先退出原窗口，不重复启动。')


def wait_driver(session):
    # No hardware request while ROS discovery is still starting.
    session.run_check('driver_ready',[sys.executable,str(ROOT/'tools/wait_real_driver.py')],18)


def open_workbench(session):
    return session.spawn('workbench',[sys.executable,str(ROOT/'inspection_workbench.py'),'--live'])


def handle_adaptive_request(session):
    path=session.folder/'adaptive_mode.request'
    if not path.exists():return
    request=json.loads(path.read_text(encoding='utf-8'));path.unlink()
    response={'request_id':request.get('request_id')}
    try:
        if session.state['status']!='ready_capture':raise SessionFailure('会话未就绪或已有故障')
        from inspection.feedback_reliability import control_is_active
        if control_is_active(session.root/'runs'):raise SessionFailure('前台运动尚未结束')
        names={child['name'] for child in session.children}
        if 'feedback' not in names:
            session.spawn('feedback',[sys.executable,str(ROOT/'tools/measured_joint_states.py')],required=True)
            session.state['feedback']='running_requested'
        if 'planner' not in names:
            session.spawn('planner',['ros2','launch',str(ROOT/'tools/real_planner.launch.py')],required=True)
        response['status']='started'
    except Exception as e:response.update(status='failed',error=str(e))
    atomic_json(session.folder/'adaptive_mode.response',response)


def run(session,args):
    session.update('1/5','检查环境、厂家服务与设备占用')
    preflight(session,args.prepare_services)
    session.spawn('driver',['ros2','launch',str(ROOT/'tools/real_session.launch.py'),'camera:=false','feedback:=false'],required=True)
    session.update('2/5','等待控制接口就绪，再做三次实测读取；不会点动')
    wait_driver(session)
    session.run_check('baseline_reads',[sys.executable,str(ROOT/'tools/verify_read.py'),'--out',str(session.folder/'baseline_reads')],70)
    session.update('3/5','保持驱动运行，独立启动厂家Dabai相机')
    session.spawn('camera',['ros2','launch',str(ROOT/'tools/camera_only.launch.py')],required=True)
    session.run_check('camera_check',[sys.executable,str(ROOT/'tools/camera_test.py'),'--timeout','20','--out',str(session.folder/'camera_check')],28)
    session.update('4/5','RGB-D已取得，检查相机与位置读回能否共存')
    session.run_check('coexistence_reads',[sys.executable,str(ROOT/'tools/verify_read.py'),'--out',str(session.folder/'coexistence_reads')],70)
    from inspection.trial_policy import required_joint_evidence
    pending = required_joint_evidence(session.folder, ['joint1','joint2','joint3','joint4'])
    atomic_json(session.folder/'reusable_commission.json', {'pending': pending})
    print('Local commissioning: ' + (' / '.join(pending) or 'complete for joint1–joint4'), flush=True)
    if args.feedback:
        session.update('feedback','低频实测反馈与TF检查，并观察30秒；不进行运动',feedback='checking')
        session.spawn('feedback',[sys.executable,str(ROOT/'tools/measured_joint_states.py')],required=True)
        session.run_check('feedback_check',[sys.executable,str(ROOT/'tools/check_live_feedback.py'),'--observe-seconds','30'],47)
        session.state['feedback']='running_checked_at_start'
    session.update('5/5','采集与读取检查通过，自动打开工作台；标定与运动验收仍按记录执行',status='ready_capture',startup_checks_passed=True)
    gui=open_workbench(session)
    last_check=0.
    closing_at=None
    while gui.poll() is None:
        handle_adaptive_request(session)
        fault=read_fault(ROOT/'runs')
        if fault and session.state['status'] not in ('feedback_fault','closing'):
            session.update('feedback_fault',fault,status='feedback_fault',feedback='faulted')
        motion_fault=ROOT/'runs/commission_fault.json'
        if motion_fault.exists() and session.state['status'] not in ('feedback_fault','motion_fault','closing'):
            try:detail=json.loads(motion_fault.read_text(encoding='utf-8'))['error']
            except (OSError,ValueError,KeyError):detail='运动验收失败，查看验收结果'
            session.update('motion_fault','本轮停止继续运动：'+detail,status='motion_fault')
        if session.stop_requested and closing_at is None:
            closing_at=time.monotonic()
            (session.folder/'close.request').write_text('用户请求结束，先让GUI取消任务并确认退出。\n',encoding='utf-8')
            session.update('closing','已请求工作台取消并退出；等待后台结束后再释放设备。',status='closing')
        if closing_at is not None and time.monotonic()-closing_at>210:
            raise SessionFailure('工作台210秒内未确认退出；记录进程并结束本轮，实体是否停稳需现场确认。')
        # Once the GUI is open, a failed camera/sampler must not silently close
        # the operator's interface. Keep logs and saving available, block work.
        if closing_at is None and session.state['status'] not in ('device_fault','feedback_fault','motion_fault'):
            dead=[c for c in session.children if c['required'] and c['process'].poll() is not None]
            if dead:
                child=dead[0]
                session.update('device_fault',child['name']+'已退出；查看'+child['name']+'.log。停止后续调姿，可保存现有采集后关闭工作台。',status='device_fault')
        # A hardware read fault may leave the driver process alive. Report it once;
        # never attempt further reads or restart a device while the GUI is open.
        driver_log=session.folder/'driver.log'
        now=time.monotonic()
        if now-last_check>1:
            last_check=now
            session.heartbeat()
            if driver_log.exists():
                with driver_log.open('rb') as file:
                    file.seek(0,2);size=file.tell();file.seek(max(0,size-24000));tail=file.read().decode('utf-8',errors='replace')
                faults=[line for line in tail.splitlines() if 'INSPECTION READ FAULT:' in line]
                if faults and closing_at is None and session.state['status'] not in ('device_fault','feedback_fault'):
                    session.update('feedback_fault',faults[-1]+'；已禁止继续提交实测请求；保留画面可保存，结束本轮后处理。',status='feedback_fault')
        session.sleep(.2)
    if gui.returncode:raise SessionFailure('工作台异常退出，代码'+str(gui.returncode)+'；查看workbench.log')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prepare-services',action='store_true',help='在用户终端使用sudo临时停止两项厂家服务；不自动恢复')
    parser.add_argument('--feedback',action='store_true',help='额外验收持续实测坐标；首次先省略')
    args=parser.parse_args()
    if sys.platform!='linux':print('请在机器人Ubuntu的原有ROS2终端运行。');return 2
    folder=ROOT/'runs/sessions'/('session_'+time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6])
    session=None;code=0
    try:
        with read_lock(ROOT/'runs/managed_session.lock',timeout=0.):
            session=TestSession(ROOT,folder)
            for name in ('SIGINT','SIGTERM'):
                signal.signal(getattr(signal,name),lambda *_:setattr(session,'stop_requested',True))
            try:
                session.state['program_version']=verify_deployment(ROOT)
                run(session,args)
            except InterruptedError:session.update('ended','用户结束测试；正在退出本轮进程',status='ended');code=130
            except Exception as error:
                failed_stage=session.state['stage']
                session.update('failed','停在'+failed_stage+'：'+str(error),status='failed',failed_stage=failed_stage);code=2
            finally:
                try:session.finish()
                except Exception as error:
                    session.update('cleanup_failed',str(error),status='cleanup_failed');code=2
                if session.state.get('first_fault'):
                    first=session.state['first_fault']
                    session.update('ended_with_fault',first['message'],status=first['status']);code=2
                elif session.state['status'] not in ('failed','ended','feedback_fault','device_fault','motion_fault','cleanup_failed'):
                    session.update('ended','工作台已关闭，本轮进程已退出',status='ended')
                if session.state['status'] in ('feedback_fault','device_fault','motion_fault'):code=2
                try:output=session.export()
                except Exception as error:
                    (session.folder/'export_error.txt').write_text(repr(error)+'\n',encoding='utf-8')
                    raise
                print('\n本轮结果包：'+str(output)+'\n已临时停止的厂家服务不会自动恢复；本程序不修改其开机自启设置。',flush=True)
    except ReadBusy:
        print('本项目统一测试入口已在运行，请使用现有窗口，不重复启动。');return 2
    except Exception as error:
        print('测试收尾异常：'+str(error)+'；保留目录：'+str(folder),flush=True);return 2
    return code


if __name__=='__main__':raise SystemExit(main())
