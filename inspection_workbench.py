#!/usr/bin/env python3
"""Manual observation -> capture -> geometry -> preview -> confirmed execution."""
import json
import os
import queue
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path
import tkinter as tk
from tkinter import ttk,filedialog,messagebox
import numpy as np
from PIL import Image, ImageTk
from inspection.roi_canvas import App as CaptureApp
from inspection.target_geometry import compute_target
from inspection.roi_data import save_capture
from inspection.frame_feedback import require_frame_feedback
from inspection.job_diagnostics import failure_text

ROOT=Path(__file__).resolve().parent


class Workbench(CaptureApp):
    def __init__(self,root):
        self.root=root;self.output=ROOT/'runs/captures';self.camera=None
        self.session_folder=None
        if os.environ.get('JETROVER_SESSION_DIR'):
            candidate=Path(os.environ['JETROVER_SESSION_DIR']).resolve()
            if not candidate.is_relative_to((ROOT/'runs/sessions').resolve()):
                raise ValueError('测试会话目录必须位于本项目runs/sessions内')
            self.session_folder=candidate;self.output=candidate/'captures'
        self.session_report={};self.session_last_poll=0.
        self.session_closing=False
        self.rgb=None;self.depth=None;self.meta={};self.frozen=True;self.boxes={};self.anchor=None
        self.scale=1.;self.offset=(0,0);self.latest=None;self.display=None
        self.busy=False;self.events=queue.Queue();self.task=None;self.task_file=None;self.controls=[]
        self.real_plan_file=None
        self.adaptive_ready=False
        self.plan_pending_checks=False
        self.post_motion_report=None
        self.post_motion_after=None
        self.recording_file=None
        self.stop_pending=False
        self.job_started=0.
        self.active_out=None;self.cancel_requested=False;self.job_pid=None
        self.worker_thread=None
        self.ui_error_path=ROOT/'runs/gui_errors.log'
        root.report_callback_exception=self.report_ui_error
        self.settings=json.loads((ROOT/'config/workbench.json').read_text(encoding='utf8'))
        self.feedback_joints=json.loads((ROOT/'config/robot.json').read_text(encoding='utf-8'))['joints'].keys()
        self.settings['camera'].setdefault('depth_scale_verified',False)
        self.settings['camera'].setdefault('raw_model_verified',False)
        root.title('JetRover 自适应成像工作台');root.geometry('1280x850');root.minsize(1050,700)
        from inspection.theme import apply_theme
        style=apply_theme(root)
        title=ttk.Frame(root,padding=12,style='Header.TFrame');title.pack(fill='x')
        ttk.Label(title,style='Header.TLabel',text='自适应成像工作台',font=('',17,'bold')).pack(side='left')
        self.mode=tk.StringVar(value='未加载数据');ttk.Label(title,style='Header.TLabel',textvariable=self.mode).pack(side='right')
        self.device_status=tk.StringVar(value='')
        if self.session_folder:
            ttk.Label(root,textvariable=self.device_status,padding=(12,4),wraplength=1220).pack(fill='x')
        body=ttk.Frame(root,padding=(10,0));body.pack(fill='both',expand=True)
        left=ttk.Frame(body,width=205);left.pack(side='left',fill='y',padx=(0,10));left.pack_propagate(False)
        def button(parent,text,cmd):
            b=ttk.Button(parent,text=text,command=cmd);b.pack(fill='x',pady=3);self.controls.append(b);return b
        ttk.Label(left,text='1  图像与框选',font=('',12,'bold')).pack(anchor='w',pady=5)
        self.prepare_button=button(left,'准备设备',self.prepare_adaptive) if self.session_folder else None
        button(left,'手动调姿',self.manual_window)
        if not self.session_folder:button(left,'生成仿真 RGB-D',self.prepare_scene)
        self.freeze_button=button(left,'冻结画面',self.toggle)
        self.replay_label=ttk.Label(left,text='回放图像已固定')
        self.kind=tk.StringVar(value='target')
        self.roi_buttons=[]
        for label,value in [('裂纹框（红）','target'),('板面框（蓝）','plane')]:
            roi_button=ttk.Radiobutton(left,text=label,variable=self.kind,value=value)
            roi_button.pack(anchor='w',pady=5)
            self.roi_buttons.append(roi_button)
        button(left,'重选区域',self.clear)
        self.params={}
        for key in ('distance_m','aim_tolerance_deg','incidence_tolerance_deg'):
            value=tk.StringVar(value=str(self.settings['imaging'][key]))
            self.params[key]=value
            value.trace_add('write',lambda *_:self.invalidate())
        tools=tk.Menu(root,tearoff=False)
        tools.add_command(label='离线回放',command=self.open_bundle)
        tools.add_command(label='框选练习',command=self.open_image)
        tools.add_command(label='连接相机',command=self.connect)
        tools.add_command(label='设置',command=self.edit_settings)
        tools.add_command(label='诊断',command=self.show_diagnostics)
        if self.session_folder:
            from inspection.calibration_window import show
            tools.add_command(label='资料采集',command=lambda:show(self))
        menu_button=ttk.Menubutton(title,text='工具',menu=tools);menu_button.pack(side='right',padx=8)
        center=ttk.Frame(body);center.pack(side='left',fill='both',expand=True)
        self.canvas=tk.Canvas(center,bg='#303030',highlightthickness=0);self.canvas.pack(fill='both',expand=True)
        for event,fn in [('<Configure>',lambda _:self.render()),('<ButtonPress-1>',self.begin),('<B1-Motion>',self.drag),('<ButtonRelease-1>',self.end)]:self.canvas.bind(event,fn)
        self.selection=tk.StringVar(value='先加载数据，再拖动鼠标框选。');ttk.Label(center,textvariable=self.selection,wraplength=700,padding=6).pack(fill='x')
        right=ttk.Frame(body,width=225);right.pack(side='right',fill='y',padx=(10,0));right.pack_propagate(False)
        ttk.Label(right,text='2  规划与执行',font=('',12,'bold')).pack(anchor='w',pady=5)
        self.factory_trial=tk.BooleanVar(value=bool(self.session_folder))
        self.trial_distance_mode=tk.StringVar(value='距离不限')
        self.plan_button=button(right,'计算并规划',self.calculate_and_plan)
        self.plan_view_button=button(right,'三维预览',self.show_plan_view) if self.session_folder else None
        if not self.session_folder:button(right,'回放试算（假定尺度）',self.analyze_replay)
        if not self.session_folder:button(right,'执行仿真并核对',self.execute)
        self.execute_button=button(right,'确认执行',self.execute_real)
        button(right,'保存记录',self.save)
        self.cancel_button=ttk.Button(right,text='取消任务',command=self.cancel_job,state='disabled')
        self.stop_button=ttk.Button(right,text='停止机械臂',style='Stop.TButton',command=self.request_stop)
        self.stop_button.pack(fill='x',pady=(9,3))
        self.next_step=tk.StringVar()
        ttk.Label(right,textvariable=self.next_step,wraplength=215).pack(fill='x',pady=(7,0))
        self.results=tk.StringVar()
        ttk.Label(right,textvariable=self.results,wraplength=215,justify='left').pack(fill='x',pady=5)
        ttk.Separator(right).pack(fill='x',pady=8)
        ttk.Label(right,text='拍摄要求',font=('',11,'bold')).pack(anchor='w')
        if self.session_folder:
            self.capture_choices=[]
            for label,choices in [('运行方式',('厂家参数试跑','按正式验收要求')),
                                  ('距离策略',('距离不限','保持当前距离','使用设定距离'))]:
                row=ttk.Frame(right);row.pack(fill='x',pady=3)
                ttk.Label(row,text=label).pack(side='left')
                choice=ttk.Combobox(row,values=choices,state='readonly',width=13)
                choice.pack(side='right')
                def changed(_,widget=choice,kind=label):
                    if kind=='运行方式':
                        self.factory_trial.set(widget.current()==0)
                    else:
                        self.trial_distance_mode.set(widget.get())
                    self.invalidate()
                choice.bind('<<ComboboxSelected>>',changed)
                self.capture_choices.append(choice)
        distance=ttk.Frame(right)
        distance.pack(fill='x',pady=4)
        ttk.Label(distance,text='目标距离（米）').pack(side='left')
        self.distance_input=ttk.Entry(distance,textvariable=self.params['distance_m'],width=7)
        self.distance_input.pack(side='right')
        self.controls.append(self.distance_input)
        self.status=tk.StringVar(value='建议先点“生成仿真 RGB-D”，完整测试中间计算与机械臂规划。')
        if self.session_folder:
            self.status.set('正在自动连接已启动的相机；关闭工作台将结束本轮并生成结果包。')
        ttk.Label(root,textvariable=self.status,wraplength=1220,padding=10).pack(fill='x')
        root.protocol('WM_DELETE_WINDOW',self.close);root.after(80,self.poll)
        self.refresh_workflow()

    def invalidate(self):
        self.task=None;self.task_file=None
        self.real_plan_file=None
        self.plan_pending_checks=False
        if hasattr(self,'results'):
            self.results.set('')
            self.refresh_workflow()

    def refresh_workflow(self):
        use_configured=not (self.session_folder and self.factory_trial.get()) or self.trial_distance_mode.get()=='使用设定距离'
        self.distance_input.configure(state='normal' if use_configured and not self.busy else 'disabled')
        for index,choice in enumerate(getattr(self,'capture_choices',())):
            desired=('厂家参数试跑' if self.factory_trial.get() else '按正式验收要求') if index==0 else self.trial_distance_mode.get()
            if choice.get()!=desired:
                choice.current(choice.cget('values').index(desired))
            choice.configure(state='disabled' if self.busy or (index==1 and not self.factory_trial.get()) else 'readonly')
        if self.busy:
            if not self.cancel_button.winfo_manager():
                self.cancel_button.pack(fill='x',pady=3,before=self.stop_button)
            return
        self.cancel_button.pack_forget()
        executable=self.real_plan_file is not None and not self.plan_pending_checks
        if getattr(self,'plan_view_button',None) is not None:
            nominal=self.real_plan_file is not None and self.task and self.task.get('execution_mode')=='factory_nominal_trial'
            self.plan_view_button.configure(state='normal' if nominal else 'disabled')
        self.execute_button.configure(state='normal' if executable else 'disabled')
        if self.prepare_button is None or not self.session_folder:
            return
        fault=self.session_closing or self.session_report.get('status') in (
            'feedback_fault','device_fault','manager_unavailable','motion_fault','failed')
        foreground=self.session_report.get('foreground_control_active')
        frame_issue=None
        if self.meta.get('source')=='ros_camera' and self.depth is not None:
            try: require_frame_feedback(self.meta,self.feedback_joints)
            except ValueError as error: frame_issue=str(error)
        self.prepare_button.configure(text='设备已就绪' if self.adaptive_ready and not fault else '准备设备',
                                      state='disabled' if self.adaptive_ready or fault else 'normal')
        if fault: hint='设备异常 · 查看工具 → 诊断'
        elif foreground: hint='等待前台验收结束'
        elif self.rgb is None: hint='等待相机画面'
        elif self.adaptive_ready and not self.frozen and frame_issue: hint='等待图像对应的实测关节反馈'
        elif not self.frozen: hint='停稳后冻结画面'
        elif self.adaptive_ready and not self.meta.get('replay_only') and frame_issue: hint=frame_issue
        elif 'target' not in self.boxes: hint='请框选裂纹'
        elif 'plane' not in self.boxes: hint='请框选同侧板面'
        elif self.meta.get('replay_only'): hint='回放模式 · 可保存记录'
        elif self.depth is None: hint='等待同步深度'
        elif not self.adaptive_ready: hint='请先准备设备'
        elif not self.meta.get('synthetic') and 'T_base_camera' not in self.meta: hint='等待坐标后冻结新画面'
        elif frame_issue: hint=frame_issue
        elif self.plan_pending_checks: hint='先补右侧列出的关节记录'
        elif executable: hint='核对预览后确认执行'
        else: hint='可以计算并规划'
        self.next_step.set(hint)
        can_plan=(not fault and not foreground and not frame_issue and self.adaptive_ready and self.rgb is not None and self.depth is not None
                  and self.frozen and {'target','plane'}<=self.boxes.keys() and not self.meta.get('replay_only')
                  and (self.meta.get('synthetic') or 'T_base_camera' in self.meta))
        self.plan_button.configure(state='normal' if can_plan else 'disabled')
        if fault or foreground:
            self.execute_button.configure(state='disabled')

    def clear(self):
        self.invalidate();super().clear()

    def begin(self,event):
        if self.busy:return
        if self.rgb is not None and self.camera and not self.frozen:
            self.toggle()
            self.status.set('已自动暂停画面；按住左键拖动框选，红框后自动切换蓝框。')
        super().begin(event)

    def end(self,event):
        if self.anchor is not None:self.invalidate()
        super().end(event)
        self.refresh_workflow()

    def poll(self):
        try:
            self.poll_session()
            while not self.events.empty():
                action,payload=self.events.get_nowait()
                if action=='stop_notice':
                    self.stop_pending=False
                    self.status.set(payload)
                    self.results.set(payload)
                    continue
                self.busy=False;self.job_pid=None
                for control in self.controls:control.configure(state='normal')
                self.cancel_button.configure(state='disabled')
                if action=='motion_error':
                    message,report=payload
                    self.request_post_motion_frame(report)
                    self.status.set('任务未完成 · '+message.splitlines()[0])
                    self.results.set(message+'\n\n执行后实拍仅供核对 · 停稳未通过')
                elif action=='error':
                    self.status.set('任务未完成 · '+payload.splitlines()[0]);self.results.set(payload+'\n\n工具 → 诊断')
                else:
                    callback,result=payload
                    try:callback(result)
                    except Exception as error:self.status.set('显示结果失败：'+str(error));self.results.set('后台已结束，请查看任务诊断。')
            if self.camera:
                try:
                    while True:self.status.set(self.camera.status.get_nowait())
                except queue.Empty:pass
                try:
                    while True:self.latest=self.camera.frames.get_nowait()
                except queue.Empty:pass
                if self.post_motion_after is not None and self.latest and self.latest[3]>=self.post_motion_after:
                    self.rgb,self.depth,self.meta,_=self.latest
                    self.meta=dict(self.meta,previous_motion_report=str(self.post_motion_report))
                    self.post_motion_after=None
                    self.frozen=True
                    self.mode.set('执行后实拍')
                    if self.status.get()=='运动验收完成，等待执行后实拍。':
                        self.status.set('运动验收完成，已显示执行后实拍。')
                    self.render()
                elif not self.frozen and self.latest and self.post_motion_after is None:
                    self.rgb,self.depth,self.meta,_=self.latest
                    self.mode.set('真实相机 · 仅彩色，缺少同步深度' if self.meta.get('preview_only') else '真实相机 · RGB-D只读')
                    if self.post_motion_report:self.meta['previous_motion_report']=str(self.post_motion_report)
                    self.render()
            if self.busy:
                elapsed=int(time.monotonic()-self.job_started)
                stage='检查连接'
                if self.active_out and (self.active_out/'progress.json').exists():
                    try:
                        p=json.loads((self.active_out/'progress.json').read_text(encoding='utf-8'));stage=p['stage']
                        if 'completed' in p:stage+=f" {p['completed']}/{p['total']}"
                    except (OSError,ValueError,KeyError):pass
                self.status.set(('正在取消，等待后台确认' if self.cancel_requested else stage)+f' · 已用{elapsed}秒（总超时180秒）')
        except Exception as error:
            import traceback
            traceback.print_exc()
            self.busy=bool(self.worker_thread and self.worker_thread.is_alive())
            if not self.busy:
                for control in self.controls:
                    try:control.configure(state='normal')
                    except tk.TclError:pass
            self.report_ui_error(type(error),error,error.__traceback__)
            self.status.set(('任务仍在后台，已保持取消入口：' if self.busy else '界面刷新异常，已恢复按钮：')+str(error))
        finally:
            self.refresh_workflow()
            self.root.after(80,self.poll)

    def job(self,args,out,callback,script='run_inspection.py'):
        if self.busy:return
        requires_arm=(script in ('run_real_inspection.py','tools/factory_adaptive_trial.py','tools/manual_trial.py')
                      or (script=='tools/robot_control.py' and args and args[0] in ('read','jog')))
        if self.session_report.get('foreground_control_active'):
            if requires_arm:
                self.status.set('前台验收正在独占控制；请先在验收终端完成或取消，不另开读取和调姿任务。');return
        if self.session_closing or self.session_report.get('status') in ('feedback_fault','device_fault','manager_unavailable','motion_fault','failed'):
            if requires_arm:
                self.status.set('本轮设备或会话管理异常；不再提交读取、点动或实体规划执行。可保存图像，查看诊断。');return
        self.busy=True
        self.job_started=time.monotonic()
        self.active_out=out;self.cancel_requested=False
        self.cancel_button.configure(state='normal')
        for control in self.controls:control.configure(state='disabled')
        self.status.set('处理中，请等待；不会自动转为真实机器人执行。')
        def worker():
            try:
                out.mkdir(parents=True,exist_ok=True)
                with (out/'console.log').open('w',encoding='utf8') as log:
                    proc=subprocess.Popen([sys.executable,'-u',str(ROOT/script),*args,'--out',str(out)],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
                    self.job_pid=proc.pid
                    try:proc.wait(timeout=180)
                    except subprocess.TimeoutExpired:
                        (out/'cancel.request').write_text('task deadline exceeded\n')
                        try:proc.wait(timeout=12)
                        except subprocess.TimeoutExpired:
                            proc.kill();proc.wait()
                            raise RuntimeError('后台未响应取消，已结束程序；实体停止状态未确认，请检查实机。')
                        raise RuntimeError('任务超时，已请求取消；请查看日志与实体反馈确认停止状态。')
                result=json.loads((out/'result.json').read_text(encoding='utf-8'))
                if proc.returncode or result.get('status')=='failed':
                    message=failure_text(result,out)
                    if args and args[0]=='--approved-plan' and result.get('motion_requested'):
                        self.events.put(('motion_error',(message,out/'result.json')))
                        return
                    raise RuntimeError(message)
                self.events.put(('ok',(callback,result)))
            except subprocess.TimeoutExpired:self.events.put(('error','任务超过180秒，已结束后台等待。若本次包含虚拟执行，运动结果未确认；请查看控制器和本次日志后重新检查状态。'))
            except Exception as error:self.events.put(('error',str(error)))
        self.worker_thread=threading.Thread(target=worker,daemon=True);self.worker_thread.start()

    def report_ui_error(self,typ,error,tb):
        import traceback
        path=self.ui_error_path;path.parent.mkdir(parents=True,exist_ok=True)
        with path.open('a',encoding='utf8') as file:file.write(time.strftime('%Y-%m-%d %H:%M:%S')+'\n'+''.join(traceback.format_exception(typ,error,tb))+'\n')
        if hasattr(self,'status'):self.status.set('界面事件异常已记录：'+str(error)+'；详情见 runs/gui_errors.log')

    def cancel_job(self):
        if self.busy and self.active_out:
            self.active_out.mkdir(parents=True,exist_ok=True)
            (self.active_out/'cancel.request').write_text('cancel requested by user\n')
            self.cancel_requested=True;self.cancel_button.configure(state='disabled')

    def request_stop(self):
        if self.stop_pending:return
        self.cancel_job()
        output=self.new_run('stop_request');output.mkdir(parents=True)
        self.stop_pending=True
        self.status.set('正在请求停止；需核验实体是否已经停稳。')
        def worker():
            try:
                with (output/'console.log').open('w',encoding='utf-8') as log:
                    result=subprocess.run([sys.executable,str(ROOT/'tools/robot_control.py'),'stop','--out',str(output)],stdout=log,stderr=subprocess.STDOUT,timeout=18)
                response=json.loads((output/'result.json').read_text(encoding='utf-8'))
                text=response.get('error') if result.returncode else response.get('message','停止请求已发送，实际停稳未确认。')
            except Exception as error:text='停止请求未确认：'+str(error)
            self.events.put(('stop_notice',text))
        threading.Thread(target=worker,daemon=True).start()

    def show_diagnostics(self):
        from inspection.runtime_health import simulation_processes
        p=simulation_processes();window=tk.Toplevel(self.root);window.title('连接与当前任务诊断');window.geometry('850x550')
        collision_image=self.active_out/'start_collision_rgb.png' if self.active_out else None
        if collision_image and collision_image.is_file():
            def view_collision():
                with Image.open(collision_image) as image:
                    image.thumbnail((820,520))
                    preview=ImageTk.PhotoImage(image)
                viewer=tk.Toplevel(window);viewer.title('碰撞对应的相机区域')
                label=ttk.Label(viewer,image=preview);label.image=preview;label.pack()
            ttk.Button(window,text='查看碰撞来源图',command=view_collision).pack(anchor='w',padx=8,pady=6)
        text=tk.Text(window,wrap='word');text.pack(fill='both',expand=True)
        summary=f"可见窗口与后台服务是不同的：\n规划进程：{len(p['planner'])}；RViz进程：{len(p['viewer'])}；启动进程：{len(p['launcher'])}\n"
        if len(p['planner'])>1:summary+='存在重复规划服务。请在多余启动终端按Ctrl+C，保留一套。\n'
        if not p['planner']:
            summary+=('尚无规划服务。回主台点“准备设备”。\n' if self.session_folder else '尚无规划服务。仿真启动见 docs/simulation.md。\n')
        summary+='\n任务目录：'+str(self.active_out)+'\n\n'
        if self.session_folder:
            summary+='本轮统一会话：'+str(self.session_folder)+'\n'
            summary+=json.dumps(self.session_report,ensure_ascii=False,indent=2)+'\n\n'
            for name in ('driver.log','camera.log','feedback.log'):
                path=self.session_folder/name
                if path.exists():
                    with path.open('rb') as file:
                        file.seek(0,2);size=file.tell();file.seek(max(0,size-6000));summary+=name+'\n'+file.read().decode('utf-8',errors='replace')+'\n\n'
        errors=ROOT/'runs/gui_errors.log'
        if errors.exists():summary+='界面错误记录\n'+errors.read_text(errors='replace')[-5000:]+'\n\n'
        if self.active_out:
            for name in ('progress.json','result.json','console.log'):
                path=self.active_out/name
                if path.exists():summary+=name+'\n'+path.read_text(errors='replace')[-6000:]+'\n\n'
        text.insert('1.0',summary);text.configure(state='disabled')

    def poll_session(self):
        if not self.session_folder or time.monotonic()-self.session_last_poll<1:return
        self.session_last_poll=time.monotonic()
        if (self.session_folder/'close.request').exists():
            if not self.session_closing:
                self.session_closing=True
                if self.busy:self.cancel_job();self.request_stop()
            self.status.set('正在结束本轮：等待当前任务取消与停止请求返回。')
            if not self.busy and not self.stop_pending:self.root.after(0,self.close)
        try:
            self.session_report=json.loads((self.session_folder/'session.json').read_text(encoding='utf-8'))
            feedback=self.session_report.get('feedback')
            text='持续坐标：已取得起始新鲜反馈（未代表标定完成）' if feedback=='running_checked_at_start' else '采集模式：持续坐标未启用，先完成图像与读回测试'
            if feedback=='running_requested':text='持续坐标：采样已启动；等待准备流程确认反馈与图像时刻TF。'
            if self.adaptive_ready:text='规划与实测反馈已连接 · 逐帧核对时间和坐标'
            from inspection.feedback_reliability import control_owner_pid
            owner=control_owner_pid(ROOT/'runs')
            if owner is not None and owner!=self.job_pid:
                text='前台验收进行中：后台采样暂停；本次移动后须重新采集框选。'
                self.session_report['foreground_control_active']=True
                self.clear();self.latest=None;self.frozen=False
            if self.session_report.get('status') in ('feedback_fault','device_fault','motion_fault','failed'):
                text='本轮故障：'+self.session_report.get('message','请查看诊断')
            heartbeat=self.session_report.get('heartbeat_unix',self.session_report.get('updated_unix',0))
            if time.time()-heartbeat>6:
                self.session_report['status']='manager_unavailable'
                text='会话管理超过6秒未更新；暂停调姿，查看启动终端。'
            self.device_status.set(text)
        except (OSError,ValueError):
            self.session_report['status']='manager_unavailable'
            self.device_status.set('本轮会话状态不可读；暂停调姿，请查看启动终端。')

    def new_run(self,name):return (self.session_folder/'workbench' if self.session_folder else ROOT/'runs/workbench')/(time.strftime('%Y%m%d_%H%M%S')+'_'+name+'_'+uuid.uuid4().hex[:6])

    def prepare_scene(self):
        self.job(['--prepare-synthetic'],self.new_run('scene'),lambda r:self.load_bundle(Path(r['bundle'])/'bundle.json'))

    def open_bundle(self):
        path=filedialog.askopenfilename(filetypes=[('RGB-D/采集记录','*.json')])
        if path:
            try:self.load_bundle(Path(path))
            except Exception as error:messagebox.showerror('数据包错误',str(error))

    def load_bundle(self,path):
        meta=json.loads(path.read_text(encoding='utf8'))
        capture_record=meta.get('schema')=='inspection-roi-capture-v1'
        self.recording_file=path if capture_record else None
        with Image.open(path.parent/'rgb.png') as image:rgb=np.array(image.convert('RGB'))
        depth=np.load(path.parent/'depth_raw.npy',allow_pickle=False)
        if depth.shape!=rgb.shape[:2]:raise ValueError('彩色与深度尺寸不一致')
        self.set_image(rgb,meta);self.depth=depth
        if capture_record:
            self.meta.update(replay_only=True)
            self.boxes={'target':meta['target_roi_xywh'],'plane':meta['plane_roi_xywh']};self.render()
            self.selection.set('现场记录已回放，红蓝框已恢复；历史数据不能执行实体运动。')
        self.mode.set('合成数据 · 仿真' if meta.get('synthetic') else '记录回放 · 仅分析')
        if meta.get('synthetic'):
            self.boxes=meta.get('suggested_boxes',{});self.render()
            self.selection.set('参考选区已载入 · 红框：'+str(self.boxes.get('target'))+'；蓝框：'+str(self.boxes.get('plane')))
        self.results.set('RGB-D 已加载\n\n请确认选区，然后点击“计算空间目标”。')
        self.status.set('已加载 RGB-D。仿真参考框可以直接测试，也可以重新拖框；计算始终使用当前选框。')
        if capture_record:
            self.results.set('已恢复现场原图、深度及选框。\n\n可点“回放试算”在假定尺度下检验算法；不会生成实体目标。')
            self.status.set('现场记录只读回放；可重选保存，不代表已完成标定。')

    def open_image(self):
        if super().open_image():
            self.recording_file=None
            self.mode.set('普通图片 · 无深度')

    def toggle(self):
        if self.camera:
            self.invalidate()
        super().toggle()
        self.update_freeze_label()

    def update_freeze_label(self):
        if not self.camera and self.rgb is not None:
            self.freeze_button.pack_forget()
            self.replay_label.configure(text='回放图像已固定' if self.meta.get('replay_only') else '当前图像已固定')
            if not self.replay_label.winfo_manager():
                self.replay_label.pack(anchor='w',pady=8,before=self.roi_buttons[0])
            return
        self.replay_label.pack_forget()
        if not self.freeze_button.winfo_manager():
            self.freeze_button.pack(fill='x',pady=3,before=self.roi_buttons[0])
        self.freeze_button.configure(text='继续实时画面' if self.camera and self.frozen else '冻结画面',
                                     state='normal' if self.camera and not self.busy else 'disabled')

    def render(self):
        self.update_freeze_label()
        super().render()
        if hasattr(self,'next_step'):
            self.refresh_workflow()

    def connect(self):
        self.recording_file=None
        from inspection.ros_camera import RosCamera
        self.disconnect();self.rgb=None;self.depth=None;self.meta={};self.clear();self.frozen=False
        c=self.settings['camera'];self.camera=RosCamera(c['rgb_topic'],c['depth_topic'],c['info_topic'],True,base_frame=c['base_frame'])
        self.mode.set('真实相机 · 只读');self.status.set('等待同步彩色与深度；停止底盘和机械臂后再暂停框选。')

    def calculate(self):
        try:
            if self.session_report.get('foreground_control_active'):raise ValueError('前台验收正在进行，先等待结束并重新采集，不计算旧画面的目标。')
            if self.session_closing or self.session_report.get('foreground_control_active') or self.session_report.get('status') in ('feedback_fault','device_fault','manager_unavailable','motion_fault'):
                raise ValueError('本轮设备或实测反馈已故障，暂停空间计算与调姿；先保存记录并查看诊断。')
            if not self.frozen:raise ValueError('请先暂停实时画面')
            meta=dict(self.meta)
            if not meta.get('synthetic'):
                if self.depth is None or meta.get('preview_only'):
                    raise ValueError('当前只有彩色预览，没有同步深度；请先运行相机检查，不能计算空间目标。')
                c=self.settings['camera'];info=meta.get('camera_info')
                if not meta.get('camera_info_matches_rgb') or not info:raise ValueError('缺少与彩色图匹配的内参')
                if 'T_base_camera' not in meta:raise ValueError('本帧缺少采集时刻的有效TF：'+meta.get('tf_error','请检查独立实测反馈与坐标链'))
                if self.session_folder and meta.get('source')=='ros_camera':
                    require_frame_feedback(meta,self.feedback_joints)
                nominal=self.factory_trial.get()
                if not nominal and not c.get('depth_scale_verified'):raise ValueError('深度尺度尚未实测核验')
                if not nominal and meta.get('stationary_estimate_unverified'):raise ValueError('当前姿态波动只适合受限试运行，不能当作精度验收')
                if c['rectified']:
                    if np.any(np.abs(info['D'])>1e-9):raise ValueError('原始图含非零畸变，不能标为已校正图')
                    p=np.asarray(info['P'],float).reshape(3,4);r=np.asarray(info['R'],float).reshape(3,3)
                    if not np.allclose(r,np.eye(3)) or not np.allclose(p[:,3],0):raise ValueError('校正矩阵约定不符')
                    k=p[:3,:3]
                else:k=np.asarray(info['K'],float).reshape(3,3)
                from inspection.camera_model import nominal_depth_scale
                scale=nominal_depth_scale(meta.get('depth_encoding'),c['depth_scale_m']) if nominal else c['depth_scale_m']
                meta.update(K=k.tolist(),depth_scale_m=scale,alignment_verified=c['alignment_verified'],rectified=c['rectified'],raw_model_verified=c.get('raw_model_verified',False),transform_verified=c['transform_verified'])
            imaging=dict(self.settings['imaging'])
            nominal=bool(self.session_folder and self.factory_trial.get() and not meta.get('synthetic'))
            mode=self.trial_distance_mode.get() if nominal else '使用设定距离'
            imaging.update({k:float(v.get()) for k,v in self.params.items() if k!='distance_m' or mode=='使用设定距离'})
            imaging['distance_unconstrained']=mode=='距离不限'
            imaging['center_first']=nominal and mode=='距离不限'
            task,metrics=compute_target(self.depth,meta,self.boxes,imaging,self.settings['quality'],factory_nominal=nominal)
            if mode=='保持当前距离':
                imaging['distance_m']=float(np.linalg.norm(metrics['point_camera_m']))
                task['imaging']=dict(imaging)
            folder=self.new_run('geometry');folder.mkdir(parents=True)
            capture=save_capture(folder/'input',self.rgb,self.boxes,meta,self.depth)
            task['replay_only']=bool(meta.get('replay_only'))
            task['provenance']={'capture_folder':str(capture),'geometry_method':'RANSAC_SVD_ray_plane_intersection',
                                'capture_unix':meta.get('frozen_at_unix',0),'optical_frame':meta.get('rgb_frame'),
                                'rgb_stamp':meta.get('rgb_stamp'),'tf_requested_stamp':meta.get('tf_requested_stamp'),
                                'measured_joint_state':meta.get('measured_joint_state',{}),
                                'T_base_camera_at_capture':meta.get('T_base_camera')}
            (folder/'settings.json').write_text(json.dumps({**self.settings,'imaging':imaging},ensure_ascii=False,indent=2),encoding='utf8')
            self.task_file=folder/'task.json';self.task_file.write_text(json.dumps(task,ensure_ascii=False,indent=2),encoding='utf8');self.task=task
            (folder/'geometry.json').write_text(json.dumps(metrics,indent=2),encoding='utf8')
            self.results.set('空间目标（基座，米）\n'+np.array2string(np.array(task['point_m']),precision=4)+'\n\n板面法向\n'+np.array2string(np.array(task['normal_toward_camera']),precision=3)+f"\n\n平面残差：{metrics['plane_rms_m']*1000:.3f} mm\n有效深度：{metrics['valid_fraction']:.0%}")
            self.status.set('目标计算完成；这是几何结果，不是裂纹检测精度。下一步预览规划。')
        except Exception as error:self.invalidate();messagebox.showerror('无法计算',str(error))

    def calculate_and_plan(self):
        if self.busy:return
        self.invalidate()
        self.calculate()
        if self.task_file is not None:self.plan()

    def plan(self):
        if self.task_file is None:messagebox.showinfo('提示','请先计算空间目标');return
        if not self.task.get('synthetic'):
            if self.task.get('replay_only'):messagebox.showinfo('提示','历史记录仅用于回放分析，请重新采集后规划实体任务。');return
            out=self.new_run('real_plan')
            task_file=self.task_file
            center_first=self.task['imaging'].get('center_first')
            def done(result):
                if self.task_file!=task_file:
                    self.status.set('规划期间采集已变化，请重新采图和规划。');return
                self.show_result(result)
                self.real_plan_file=out/'approved_plan.json' if result['status'] in ('real_planned_not_executed','factory_trial_planned') else None
                if result['status']=='factory_trial_planned':
                    self.plan_pending_checks=bool(result['pending_joint_tests'])
                    metrics=result['endpoint_metrics']
                    rows=['受限预览（未运动）',f'规划姿态推算距离：{metrics["distance_m"]:.3f} m',
                          f'对准 {metrics["aim_error_deg"]:.2f}° · 斜视 {metrics["incidence_deg"]:.2f}°']
                    if center_first:
                        rows.append(f'中心偏差 {metrics["center_offset_px"]:.1f} px · 预计 {result["duration_s"]} 秒')
                    rows += [f'{n}: {np.degrees(result["start"][n]):.2f}° → {np.degrees(result["goal"][n]):.2f}°（{np.degrees(result["goal"][n]-result["start"][n]):+.2f}°）' for n in result['moving_joints']]
                    rows+=['首次验收待补：'+'、'.join(result['pending_joint_tests']) if result['pending_joint_tests'] else '关节验收记录已具备。']
                    self.results.set('\n'.join(rows))
            script='tools/factory_adaptive_trial.py' if self.task.get('execution_mode')=='factory_nominal_trial' else 'run_real_inspection.py'
            self.job(['--task',str(self.task_file)],out,done,script=script);return
        self.job(['--task',str(self.task_file),'--preview-seconds','10'],self.new_run('plan'),self.show_result)

    def show_result(self,result):
        m=result['endpoint_metrics'];self.status.set('当前姿态已满足拍摄要求，无需运动。' if result['status']=='already_at_target' else '已完成：'+result['status'])
        self.results.set(f"{'无需运动' if result['status']=='already_at_target' else '本次处理完成'}\n\n拍摄距离：{m['distance_m']:.4f} m\n对准误差：{m['aim_error_deg']:.2f}°\n观察斜角：{m['incidence_deg']:.2f}°")

    def execute(self):
        if self.task_file is None or not self.task.get('synthetic'):messagebox.showinfo('提示','只允许已计算的合成目标执行虚拟运动');return
        if not messagebox.askyesno('确认虚拟执行','将重新规划并执行 mock 虚拟机械臂。确认继续？'):return
        self.job(['--task',str(self.task_file),'--execute-sim','--preview-seconds','10'],self.new_run('execute'),self.show_result)

    def analyze_replay(self):
        if not self.recording_file:
            messagebox.showinfo('回放试算','先打开现场采集目录中的selection.json。');return
        # Save current boxes into a separate replay input, preserving original evidence.
        try:
            out=self.new_run('replay_analysis');out.mkdir(parents=True)
            capture=save_capture(out/'input',self.rgb,self.boxes,self.meta,self.depth)
        except Exception as error:messagebox.showerror('无法试算',str(error));return
        self.invalidate()
        def done(result):
            m=result['metrics_under_assumptions']
            self.results.set('仅相机坐标试算\n尺度为假定值，未标定\n\n平面RMS：%.3f mm\n板面有效深度：%.1f%%\n\n不会生成实体目标。'%(m['plane_rms_m']*1000,m['valid_fraction']*100))
            self.status.set('离线试算完成；原始记录与标定标志未改变。')
        self.job([str(capture/'selection.json'),'--assumed-scale',str(self.settings['camera']['depth_scale_m'])],out,done,script='tools/analyze_recording.py')

    def show_plan_view(self):
        if self.busy or not self.real_plan_file:return
        from hashlib import sha256
        from inspection.manual_viewport import MeshViewport
        approved=self.real_plan_file
        plan=json.loads(approved.read_text(encoding='utf-8'))
        if plan.get('status')!='factory_trial_planned':return
        existing=getattr(self,'plan_view_window',None)
        if existing and existing.winfo_exists():existing.destroy()
        def loaded(result):
            if self.real_plan_file!=approved:return
            path=Path(result['model_file'])
            if sha256(path.read_bytes()).hexdigest()!=plan['model_sha256']:
                self.status.set('三维模型与规划模型不同，请重新采图规划。')
                self.real_plan_file=None
                return
            win=tk.Toplevel(self.root);self.plan_view_window=win
            win.title('调姿三维预览');win.geometry('780x590')
            win.transient(self.root)
            bar=ttk.Frame(win,padding=8);bar.pack(fill='x')
            ttk.Label(bar,text=f'实测起点 / 橙色目标 · {plan["duration_s"]:g} 秒').pack(side='left')
            config=json.loads((ROOT/'config/robot.json').read_text(encoding='utf-8'))
            view=MeshViewport(win,config['joints'],lambda _:None);view.pack(fill='both',expand=True)
            try:view.set_model(path)
            except (OSError,ValueError) as error:
                win.destroy();self.status.set('三维预览加载失败：'+str(error));return
            view.update_state(plan['start'],plan['goal'],plan['moving_joints'][0])
            play=ttk.Button(bar,text='播放路径',command=lambda:view.toggle_playback(plan['duration_s']))
            play.pack(side='right')
            view.playback_changed=lambda:play.configure(text='停止播放' if view.playing else '播放路径')
            win.grab_set()
        cached=getattr(self,'plan_model_cache',{}).get(plan['model_sha256'])
        if cached and Path(cached['model_file']).is_file():
            loaded(cached)
        else:
            def cache_and_load(result):
                path=Path(result['model_file'])
                if sha256(path.read_bytes()).hexdigest()==plan['model_sha256']:
                    self.plan_model_cache={plan['model_sha256']:result}
                loaded(result)
            self.job([],self.new_run('plan_model'),cache_and_load,script='tools/manual_model.py')

    def request_post_motion_frame(self,report):
        self.post_motion_report=report
        self.post_motion_after=time.monotonic()
        self.invalidate()
        self.boxes={};self.latest=None;self.rgb=None;self.depth=None;self.meta={};self.frozen=False
        self.mode.set('等待执行后实拍')
        self.render()

    def execute_real(self):
        if self.busy:return
        if not self.real_plan_file or not self.real_plan_file.exists():
            messagebox.showinfo('实体执行','请先由本次真实采集生成实体规划预览。');return
        plan_data=json.loads(self.real_plan_file.read_text(encoding='utf-8'))
        nominal=plan_data.get('status')=='factory_trial_planned'
        if nominal and plan_data.get('pending_joint_tests'):
            messagebox.showinfo('还需关节记录','在手动窗口完成：'+'、'.join(plan_data['pending_joint_tests'])+'。然后重新采图、计算和预览。');return
        if nominal:
            swing=max(abs(np.degrees(plan_data['goal'][n]-plan_data['start'][n])) for n in plan_data['moving_joints'])
            confirmation=(f'本次最大关节变化 {swing:.1f}°，预计 {plan_data["duration_s"]} 秒。\n'
                          '请核对可见障碍之外的空间和线缆，并确认涉及关节的运动及停止记录。是否执行？')
        else:
            confirmation='将执行刚预览的实体轨迹。确认周围空间与控制权已核验？'
        if not messagebox.askyesno('确认实体运动',confirmation):return
        approved=self.real_plan_file
        output=self.new_run('real_execute')
        def done(result):
            self.request_post_motion_frame(output/'result.json')
            self.status.set('运动验收完成，等待执行后实拍。')
            distance=result['endpoint_metrics']['distance_m']
            note=' · 有稳定终点偏差' if result.get('stable_offsets_ticks') else ''
            self.results.set(f'实体运动已结束{note}\n读回姿态推算距离：{distance:.3f} m\n新画面自动替换，可重新框选并保存。')
        self.job(['--approved-plan',str(approved)],output,done,script='tools/factory_adaptive_trial.py' if nominal else 'run_real_inspection.py')

    def prepare_adaptive(self):
        def done(result):
            self.adaptive_ready=True
            self.status.set('设备已就绪')
            self.refresh_workflow()
        self.job([],self.new_run('adaptive_prepare'),done,script='tools/ensure_real_planner.py')

    def manual_window(self):
        from inspection.manual_panel import open_panel
        open_panel(self)

    def edit_settings(self):
        window=tk.Toplevel(self.root);window.title('接口与参数配置');window.geometry('750x650')
        ttk.Label(window,text='保存后需重新加载数据或连接相机。核验记录不能替代实际标定。',padding=10).pack()
        tabs=ttk.Notebook(window);tabs.pack(fill='both',expand=True,padx=12)
        fields={}
        labels={
            'camera':{'rgb_topic':'彩色图话题','depth_topic':'对齐到彩色图的深度话题','info_topic':'彩色图内参话题','base_frame':'机器人基座坐标系','depth_scale_m':'每个深度单位对应多少米','depth_scale_verified':'已实测核验深度尺度','alignment_verified':'已实测确认深度配准','rectified':'输入确为已校正零畸变图','raw_model_verified':'已核验原始图K/D畸变模型','transform_verified':'已完成并验证安装外参 / TF'},
            'imaging':{'distance_m':'拍摄距离（米）','distance_tolerance_m':'距离容差（米）','aim_tolerance_deg':'光轴误差上限（度）','incidence_tolerance_deg':'观察斜角上限（度）','min_margin_px':'画面边缘余量（像素）'},
            'quality':{'min_depth_m':'最小有效深度（米）','max_depth_m':'最大有效深度（米）','min_valid_fraction':'最少有效深度比例（0～1）','min_inlier_fraction':'平面最少内点比例（0～1）','plane_threshold_m':'平面内点阈值（米）','max_plane_rms_m':'平面残差上限（米）'}}
        for group,title in [('camera','相机接口与核验'),('imaging','拍摄要求'),('quality','几何质量检查')]:
            frame=ttk.Frame(tabs,padding=15);tabs.add(frame,text=title);frame.columnconfigure(1,weight=1)
            for row,(key,label) in enumerate(labels[group].items()):
                original=self.settings[group][key]
                if type(original) is bool:
                    value=tk.BooleanVar(value=original);ttk.Checkbutton(frame,text=label,variable=value).grid(row=row,column=0,columnspan=2,sticky='w',pady=9)
                else:
                    ttk.Label(frame,text=label).grid(row=row,column=0,sticky='w',padx=(0,15),pady=9)
                    value=tk.StringVar(value=str(original));ttk.Entry(frame,textvariable=value,width=42).grid(row=row,column=1,sticky='ew')
                fields[(group,key)]=(value,type(original))
        def commit():
            try:
                if self.busy:raise ValueError('请等待当前处理结束后再保存设置')
                data=json.loads(json.dumps(self.settings))
                for (group,key),(value,kind) in fields.items():
                    new=value.get() if kind is bool else (value.get().strip() if kind is str else float(value.get()))
                    if kind is str and (not new or any(c.isspace() for c in new)):raise ValueError('接口名称不能留空或含空格')
                    if kind not in (str,bool) and (not np.isfinite(new) or new<0):raise ValueError('数值必须有限且非负')
                    data[group][key]=new
                c,q,i=data['camera'],data['quality'],data['imaging']
                if c['depth_scale_m']<=0 or not 0<q['min_depth_m']<q['max_depth_m'] or not 0<q['min_valid_fraction']<=1 or not 0<q['min_inlier_fraction']<=1 or min(q['plane_threshold_m'],q['max_plane_rms_m'])<=0:raise ValueError('深度范围、尺度、比例或残差阈值无效')
                if not 0<i['distance_tolerance_m']<i['distance_m'] or not 0<i['aim_tolerance_deg']<45 or not 0<i['incidence_tolerance_deg']<80:raise ValueError('拍摄距离或角度阈值无效')
                self.settings=data;(ROOT/'config/workbench.json').write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf8')
                for key,value in self.params.items():value.set(str(data['imaging'][key]))
                self.disconnect();self.rgb=None;self.depth=None;self.meta={};self.clear();self.mode.set('设置已更新，请重新加载数据');window.destroy()
            except Exception as error:messagebox.showerror('配置错误',str(error),parent=window)
        ttk.Button(window,text='保存配置',command=commit).pack(pady=8)

    def close(self):
        if getattr(self,'calibration_capture_running',False):
            self.status.set('正在保存本项3帧，请等待完成后再关闭。');return
        if getattr(self,'calibration_export_running',False):
            self.status.set('标定运行模型正在导出，最多25秒；请等完成后再关闭工作台。');return
        if getattr(self,'calibration_dialog',None) and self.calibration_dialog.winfo_exists():
            self.status.set('请先关闭标定资料窗口（会保存文字记录），再关闭工作台。');self.calibration_dialog.lift();return
        if self.session_report.get('foreground_control_active'):
            messagebox.showinfo('前台验收尚在运行','请先在验收终端取消确认或等待试验结束，再关闭工作台。');return
        if self.busy or self.stop_pending:
            if messagebox.askyesno('任务仍在运行','是否请求取消当前任务？后台确认后即可关闭。'):self.cancel_job()
            return
        super().close()


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--replay',type=Path)
    parser.add_argument('--live',action='store_true',help='自动订阅已运行的相机，不启动第二个驱动')
    args=parser.parse_args()
    lock=None
    if sys.platform.startswith('linux'):
        import fcntl
        (ROOT/'runs').mkdir(exist_ok=True)
        lock=(ROOT/'runs/workbench.lock').open('a')
        try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            print('工作台已经运行，请使用现有窗口；不会重复启动。');raise SystemExit(0)
    root=tk.Tk();app=Workbench(root)
    if args.replay:app.load_bundle(args.replay)
    elif args.live:root.after(150,app.connect)
    root.mainloop()
