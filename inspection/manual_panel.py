"""Manual observation panel, reusing the workbench task runner."""
import tkinter as tk
from tkinter import ttk,messagebox
import numpy as np
import json
import time
from PIL import Image, ImageTk
from pathlib import Path
from .trial_policy import STOP_TRIAL_DEGREES


def open_panel(app):
    from .manual_viewport import MeshViewport
    from .robot_control import JointMap
    previous=getattr(app,'manual_panel_window',None)
    if previous is not None and previous.winfo_exists():
        previous.lift()
        return
    window=tk.Toplevel(app.root)
    app.manual_panel_window=window
    window.title('手动调姿')
    window.geometry('1180x750')
    window.minsize(920,660)
    outer=ttk.Frame(window,padding=10)
    outer.pack(fill='both',expand=True)
    outer.columnconfigure(0,weight=1)
    outer.rowconfigure(1,weight=1)
    controls=ttk.Frame(outer,width=360)
    controls.grid(row=1,column=1,sticky='ns')
    controls.pack_propagate(False)
    display=ttk.Frame(outer)
    display.grid(row=1,column=0,sticky='nsew',padx=(0,10))
    toolbar=ttk.Frame(outer)
    toolbar.grid(row=0,column=0,sticky='ew',padx=(0,10),pady=(0,5))
    ttk.Label(toolbar,text='三维姿态',font=('',12,'bold')).pack(side='left')
    joint=tk.StringVar(value='joint1')
    step=tk.StringVar(value='2.0')
    duration=tk.StringVar(value='3.0')
    output=tk.StringVar(value='尚未读取位置')
    config=json.loads((Path(__file__).resolve().parents[1]/'config/robot.json').read_text(encoding='utf-8'))
    mapping=JointMap(config)
    measured={'state':None}
    visual=MeshViewport(display,config['joints'],joint.set)
    visual.pack(fill='both',expand=True)
    preview_bar=ttk.Frame(display)
    preview_bar.pack(fill='x',pady=(4,0))
    ttk.Label(preview_bar,text='实测 / 橙色预览').pack(side='left')
    def animate():
        if app.busy:
            return
        try:seconds=float(duration.get())
        except ValueError:seconds=float('nan')
        if not visual.playing and (not np.isfinite(seconds) or not 2<=seconds<=10):
            output.set('动画时间须为 2～10 秒')
            return
        visual.toggle_playback(seconds)
    play_button=ttk.Button(preview_bar,text='播放预览',command=animate,state='disabled')
    play_button.pack(side='right')
    def update_play_button():
        play_button.configure(text='停止预览' if visual.playing else '播放预览',
                              state='normal' if visual.can_play else 'disabled')
    visual.playback_changed=update_play_button
    ttk.Button(toolbar,text='重置视角',command=visual.reset_view).pack(side='right')

    camera_title=tk.StringVar(value='实时相机')
    ttk.Label(outer,textvariable=camera_title,font=('',12,'bold')).grid(row=0,column=1,sticky='w',pady=(0,5))
    camera_view=tk.Canvas(controls,height=158,bg='#303030',highlightthickness=0)
    camera_view.pack(fill='x',pady=(0,4))
    camera_state={'after':None,'snapshot':None,'still':False,'key':None,'image':None,'shown':None,'timer':None}

    def current_frame():
        frame=app.latest
        if app.camera is not None and frame is not None and time.monotonic()-frame[3]<=2:
            return frame
        return None

    def draw_camera():
        live=current_frame()
        after=camera_state['after']
        if after is not None and live is not None and live[3]>after:
            camera_state.update(snapshot=live,after=None)
            still_button.configure(state='normal')
        shown=camera_state['snapshot'] if camera_state['still'] else live
        w,h=camera_view.winfo_width(),camera_view.winfo_height()
        key=(None if shown is None else shown[3],w,h)
        if camera_state['key']!=key and min(w,h)>5:
            camera_state['key']=key
            camera_state['shown']=shown
            camera_view.delete('all')
            if shown is None:
                camera_view.create_text(w/2,h/2,text='等待相机画面',fill='#dedede')
            else:
                img=Image.fromarray(shown[0])
                img.thumbnail((w,h))
                camera_state['image']=ImageTk.PhotoImage(img,master=camera_view)
                camera_view.create_image(w/2,h/2,image=camera_state['image'])
        camera_state['timer']=window.after(125,draw_camera)

    def toggle_still():
        camera_state['still']=not camera_state['still']
        still=camera_state['still']
        camera_title.set('停稳实拍' if still else '实时相机')
        still_button.configure(text='实时画面' if still else '停稳实拍')

    def select_frame():
        if app.busy or app.stop_pending:
            return
        if camera_state['after'] is not None:
            output.set('等待停稳后新画面')
            return
        # Use the displayed frame only while it is fresh. Older after-motion
        # snapshots can still be viewed, but must not become planning inputs.
        frame=camera_state['shown']
        if frame is None or current_frame() is None or time.monotonic()-frame[3]>2:
            output.set('请切回实时相机后框选')
            return
        app.clear()
        app.rgb,app.depth,meta,received_at=frame
        app.meta=dict(meta)
        app.meta['frozen_at_unix']=time.time()-max(0,time.monotonic()-received_at)
        app.recording_file=None
        app.frozen=True
        app.status.set('画面已冻结 · 框选裂纹和板面')
        app.render()
        window.destroy()
        app.root.lift()

    camera_actions=ttk.Frame(controls)
    camera_actions.pack(fill='x',pady=(0,7))
    still_button=ttk.Button(camera_actions,text='停稳实拍',command=toggle_still,state='disabled')
    still_button.pack(side='left')
    ttk.Button(camera_actions,text='用此图框选',command=select_frame).pack(side='right')
    def destroyed(event):
        if event.widget is window:
            window.after_cancel(camera_state['timer'])
            if visual._job is not None:
                window.after_cancel(visual._job)
            app.manual_panel_window=None
    window.bind('<Destroy>',destroyed,add='+')
    camera_state['timer']=window.after(125,draw_camera)

    ttk.Label(controls,text='关节调整',font=('',12,'bold')).pack(anchor='w')
    values=ttk.Treeview(controls,columns=('id','actual','delta','preview'),show='headings',height=5,selectmode='browse')
    for col,label,width in [('id','关节 / ID',105),('actual','实测 °',74),('delta','调整 °',74),('preview','预览 °',74)]:
        values.heading(col,text=label)
        values.column(col,width=width,minwidth=50,anchor='center')
    values.pack(fill='x',pady=(4,5))
    inputs=ttk.Frame(controls)
    inputs.pack(fill='x')
    for col,label in enumerate(('关节','调整量（°）','时间（秒）')):
        inputs.columnconfigure(col,weight=1)
        ttk.Label(inputs,text=label).grid(row=0,column=col,sticky='w',padx=3)
    ttk.Combobox(inputs,textvariable=joint,values=config['arm_joints'],state='readonly',width=8).grid(row=1,column=0,sticky='ew',padx=3)
    ttk.Entry(inputs,textvariable=step,width=7).grid(row=1,column=1,sticky='ew',padx=3)
    ttk.Entry(inputs,textvariable=duration,width=7).grid(row=1,column=2,sticky='ew',padx=3)
    actions=ttk.Frame(controls)
    actions.pack(fill='x',pady=(7,3))
    advanced=ttk.Frame(controls)
    def toggle_debug():
        if advanced.winfo_manager():
            advanced.pack_forget()
        else:
            advanced.pack(fill='x')
    ttk.Label(controls,textvariable=output,wraplength=348,padding=(2,3)).pack(fill='x')
    values.tag_configure('active_joint',background='#ffe5c2')
    def refresh(*_):
        state=measured['state'];goal=None
        try:
            delta=float(step.get())
            if state and np.isfinite(delta) and 1.5<=abs(delta)<=20:
                from tools.commission_arm import limited_goal
                goal,_,_=limited_goal(mapping,state,joint.get(),delta)
        except (ValueError,KeyError):pass
        visual.update_state(state,goal,joint.get())
        for item in values.get_children():values.delete(item)
        for name in config['arm_joints']:
            actual='未读取' if not state else '%.2f'%np.degrees(state[name])
            target='—' if not goal else '%.2f'%np.degrees(goal[name])
            change='—' if not goal else '%+.2f'%np.degrees(goal[name]-state[name])
            values.insert('', 'end',iid=name,tags=('active_joint',) if name==joint.get() else (),values=('%s / ID%d'%(name,config['joints'][name]['id']),actual,change,target))
    def picked(_):
        names=values.selection()
        if names and joint.get()!=names[0]:joint.set(names[0])
    values.bind('<<TreeviewSelect>>',picked)
    joint.trace_add('write',refresh);step.trace_add('write',refresh)
    def model():
        if app.busy:return
        def loaded(r):
            if not window.winfo_exists():return
            try:
                visual.set_model(r['model_file'])
                refresh()
                output.set('模型已加载' if measured['state'] else '模型已加载 · 读取位置')
            except (ValueError,KeyError,OSError) as e:
                visual.model=None;visual.error='模型未显示';refresh();output.set(str(e))
        app.job([],app.new_run('manual_model'),loaded,script='tools/manual_model.py')
    ttk.Button(toolbar,text='加载模型',command=model).pack(side='right',padx=5)
    refresh()
    def diagnostic(stop=False):
        if app.busy:return
        try:
            delta=float(step.get());seconds=4. if stop else float(duration.get())
            limit=STOP_TRIAL_DEGREES if stop else 20
            if not np.isfinite([delta,seconds]).all() or not 1.5<=abs(delta)<=limit or not 2<=seconds<=10:raise ValueError()
            from .trial_policy import minimum_manual_duration
            minimum=minimum_manual_duration(delta)
            if not stop and seconds<minimum:
                output.set(f'本次最短允许 {minimum:.2f} 秒 · 未发送');return
        except ValueError:output.set(f'手动±1.5～±20度，2～10秒；停止试验最多±{STOP_TRIAL_DEGREES:g}度。正负方向需结合实体确认。');return
        def prepared(result):
            if not window.winfo_exists():return
            if result.get('start'):
                measured['state']=dict(result['start']);refresh()
                visual.update_state(result['start'],result.get('goal'),joint.get())
                window.update_idletasks()
            output.set('起点刻度 %s → 目标 %s，实际约%+.2f°，%.1f秒。'%(result['raw_before'],result['raw_target'],result['quantized_delta_deg'],result['duration_s']))
            if not stop:output.set(output.get()+f' 最短 {minimum:.2f} 秒。')
            if not messagebox.askyesno('确认这一次实体试验',output.get()+'\n只发送选中关节。确认空间、线缆和录像已准备？',parent=window):return
            approved=result['trial_result_file'];app.invalidate();app.boxes={};app.latest=None;app.frozen=False
            visual.update_state(measured['state'],None,joint.get())
            camera_state.update(after=None,snapshot=None,still=False,shown=None)
            camera_title.set('实时相机')
            still_button.configure(text='停稳实拍',state='disabled')
            def completed(r):
                if window.winfo_exists():
                    if r.get('post_motion_raw'):
                        measured['state']={n:mapping.to_rad(n,float(np.median(v))) for n,v in r['post_motion_raw'].items()};refresh()
                    visual.update_state(measured['state'],None,joint.get())
                    if r.get('post_motion_raw') and r.get('last_two_reads_stable',False):
                        camera_state['after']=time.monotonic()
                    if r['status']=='manual_completed_with_offset':
                        from .trial_policy import step_evidence_ok
                        name=r['joint']
                        target_deg=np.degrees(r['goal'][name])
                        actual_deg=np.degrees(measured['state'][name])
                        next_step='运动已记录，可做停止试验' if step_evidence_ok(r) else '停稳后可再次调整'
                        output.set(f'目标 {target_deg:.2f}° / 实测 {actual_deg:.2f}°\n偏差 {r["endpoint_error_deg"]:.2f}° · {next_step}')
                    else:
                        label='停止试验已记录' if r.get('stop_test') else '调整完成'
                        output.set(f'{label} · 实测 {r.get("final_raw_median",r.get("final_raw"))} 刻度')
            app.job(['--approved-preview',approved],app.new_run('manual_trial_execute'),completed,script='tools/manual_trial.py')
        app.job(['--joint',joint.get(),'--delta-deg',str(delta),'--duration',str(seconds),'--preview-only']+(['--stop-test'] if stop else []),
                app.new_run('manual_trial_preview'),prepared,script='tools/manual_trial.py')
    ttk.Button(actions,text='确认调整',style='Accent.TButton',command=diagnostic,
               state='normal' if app.session_folder else 'disabled').pack(side='left')
    ttk.Button(actions,text='停止机械臂',style='Stop.TButton',command=app.request_stop).pack(side='right')
    ttk.Button(advanced,text='停止试验',command=lambda:diagnostic(True),
               state='normal' if app.session_folder else 'disabled').pack(side='left')
    ttk.Button(advanced,text='取消任务',command=app.cancel_job).pack(side='right')

    def read_position():
        if app.session_report.get('status') in ('feedback_fault','device_fault','manager_unavailable','motion_fault'):
            output.set('本轮反馈异常 · 请保存记录')
            return
        if app.busy:
            return
        def done(result):
            if not window.winfo_exists():
                return
            if result.get('joints_rad'):
                measured['state']=dict(result['joints_rad'])
                refresh()
                output.set('实测位置已更新')
            else:
                output.set(result.get('message',result['status']))
        app.job(['read'],app.new_run('manual_read'),done,script='tools/robot_control.py')
    ttk.Button(toolbar,text='读取位置',command=read_position).pack(side='right')
    ttk.Button(toolbar,text='调试',command=toggle_debug).pack(side='right',padx=5)
