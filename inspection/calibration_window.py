"""Development data collection; no ruler or calibration acceptance."""
import json
import queue
import subprocess
import sys
import threading
import time
from pathlib import Path
import tkinter as tk
from tkinter import ttk
from .calibration_data import DEVELOPMENT_SLOTS,save_frame,audit,frame_issues

def show(app):
    if getattr(app,'calibration_dialog',None) and app.calibration_dialog.winfo_exists():
        app.calibration_dialog.lift();return
    if not app.session_folder:
        app.status.set('开发资料采集需要实体统一会话，使用 bash start.sh real-test --feedback。');return
    root=Path(__file__).resolve().parents[1];folder=app.session_folder/'calibration';folder.mkdir(exist_ok=True)
    win=tk.Toplevel(app.root);app.calibration_dialog=win;win.title('资料采集');win.geometry('850x560')
    body=ttk.Frame(win,padding=12);body.pack(fill='both',expand=True)
    ttk.Label(body,text='竖直试板停稳后采集，每项保存3帧。',wraplength=820).pack(anchor='w')
    selected=tk.StringVar(value=DEVELOPMENT_SLOTS[0][1])
    combo=ttk.Combobox(body,textvariable=selected,values=[l for _,l in DEVELOPMENT_SLOTS],state='readonly');combo.pack(fill='x',pady=8)
    note=tk.StringVar(value='竖直板面')
    state=tk.StringVar(value='正在准备自动导出模型；缺项会明确提示。相机参数随采集自动保存。')
    ttk.Label(body,textvariable=state,wraplength=820).pack(fill='x',pady=8)
    ttk.Label(body,text='备注（可选）').pack(anchor='w')
    remark=tk.StringVar()
    ttk.Entry(body,textvariable=remark).pack(fill='x',pady=5)
    def slots():return DEVELOPMENT_SLOTS
    def choose(*_):note.set(selected.get())
    selected.trace_add('write',choose)
    def notes():
        record={'dataset_purpose':'adaptive_pose_software_development','remark':remark.get(),
                'distance_accuracy_verified':False,'physical_calibration_requested':False}
        (folder/'measurements.json').write_text(json.dumps(record,ensure_ascii=False,indent=2),encoding='utf-8')
    burst={'running':False,'count':0,'stamp':None}
    def end_burst():
        burst['running']=False;app.calibration_capture_running=False
        capture_button.configure(state='normal');combo.configure(state='readonly')
    def capture():
        if burst['running']:return
        slot=next(s for s,l in slots() if l==selected.get());measurement=note.get()
        burst.update(running=True,count=0,stamp=None);app.calibration_capture_running=True
        capture_button.configure(state='disabled');combo.configure(state='disabled')
        started=time.monotonic()
        def sample():
            try:
                if app.busy or app.session_report.get('foreground_control_active'):raise ValueError('运动/任务未结束；停稳后再采集')
                if app.session_report.get('status')!='ready_capture':raise ValueError('本轮未就绪或已故障；保留资料后结束')
                if not app.camera or not app.latest or not 0<=time.monotonic()-app.latest[3]<=1:raise ValueError('没有1秒内的新相机画面')
                rgb,depth,meta,_=app.latest
                if rgb is None:raise ValueError('没有彩色画面')
                if burst['count'] and meta.get('rgb_stamp')==burst['stamp']:
                    if time.monotonic()-started>4:raise ValueError('未收到独立的新帧，已有帧保留，本项需重新采集')
                    win.after(150,sample);return
                save_frame(folder,slot,rgb.copy(),None if depth is None else depth.copy(),dict(meta),measurement)
                burst['count']+=1;burst['stamp']=meta.get('rgb_stamp');notes()
                camera={'source':'current_ros_camera_info','camera_info':meta.get('camera_info'),
                        'rgb_topic':meta.get('rgb_topic'),'rgb_frame':meta.get('rgb_frame'),
                        'depth_encoding':meta.get('depth_encoding'),'calibration_verified':False}
                (folder/'camera_parameters_from_driver.json').write_text(json.dumps(camera,ensure_ascii=False,indent=2),encoding='utf-8')
                if burst['count']<3:
                    state.set('正在自动采集 %s/3，请保持试板和机械臂不动……'%burst['count']);win.after(350,sample);return
                index=[s for s,_ in slots()].index(slot)
                if index+1<len(slots()):selected.set(slots()[index+1][1])
                issues=frame_issues(rgb,depth,meta)
                state.set('本项3帧已保存。'+('缺项已记录：'+'；'.join(issues) if issues else '图像、深度和姿态字段已取得。')+' 可带回用于开发。');end_burst()
            except Exception as e:
                state.set('本项未完成：'+str(e)+'；已保存帧保留。');end_burst()
        sample()
    capture_button=ttk.Button(body,text='采集此项',command=capture);capture_button.pack(fill='x',pady=6)
    results=queue.Queue();running=[False]
    def export_model():
        if running[0]:return
        if app.busy or app.session_report.get('foreground_control_active'):
            state.set('请先结束运动或任务，再导出。');return
        frame=(app.latest[2] if app.latest else {}).get('rgb_frame')
        if not frame:state.set('先等相机显示，再点重新读取；实际光学帧名称缺失。');return
        running[0]=True;app.calibration_export_running=True;export_button.configure(state='disabled')
        state.set('自动读取厂家运行模型和安装坐标，最多25秒；不操作机械臂。')
        def work():
            out=folder/'runtime'
            try:
                out.mkdir(exist_ok=True);(out/'result.json').write_text('{"status":"pending"}',encoding='utf-8')
                with (out/'console.log').open('w',encoding='utf-8') as log:
                    p=subprocess.run([sys.executable,str(root/'tools/capture_runtime_model.py'),'--optical-frame',frame,'--out',str(out)],stdout=log,stderr=subprocess.STDOUT,timeout=25)
                r=json.loads((out/'result.json').read_text(encoding='utf-8'))
                results.put('厂家运行模型已保存。按3项保存开发画面即可。' if p.returncode==0 else '模型未齐全：'+r.get('error',r['status']))
            except Exception as e:
                out.mkdir(exist_ok=True);(out/'result.json').write_text(json.dumps({'status':'failed','error':str(e)}),encoding='utf-8')
                results.put('模型读取未完成：'+str(e)+'；保留runtime日志，勿改标定开关。')
        threading.Thread(target=work,daemon=True).start()
    export_button=ttk.Button(body,text='读取模型',command=export_model);export_button.pack(fill='x',pady=3)
    def check():
        try:
            if burst['running']:state.set('请等本项3帧采完再检查。');return
            notes();r=audit(folder,'development')
            if r['status']=='development_data_saved':
                state.set('3种画面和厂家模型已保存，可带回开发；距离精度未验证，不解锁自动运动。')
            else:state.set('已有资料已保留，可带回部分开发。缺项：'+'；'.join(r['missing']+r['invalid'])[:1200])
        except Exception as e:state.set('检查未完成：'+str(e))
    ttk.Button(body,text='查看记录',command=check).pack(fill='x',pady=3)
    ttk.Label(body,text='自动进入本轮结果ZIP：'+str(folder)+'\n照片与录像另存。',wraplength=820).pack(anchor='w',pady=5)
    def poll():
        if not win.winfo_exists():return
        try:
            message=results.get_nowait();running[0]=False;app.calibration_export_running=False;export_button.configure(state='normal');state.set(message)
        except queue.Empty:pass
        win.after(100,poll)
    def close():
        notes()
        if running[0] or burst['running']:state.set('请等当前模型读取/3帧采集完成再关闭。');return
        audit(folder,'development')
        win.destroy()
    win.protocol('WM_DELETE_WINDOW',close);poll()
    def auto_export():
        if not win.winfo_exists():return
        try:r=json.loads((folder/'runtime/result.json').read_text(encoding='utf-8'))
        except (OSError,ValueError):r={}
        if r.get('status')=='captured':state.set('本轮厂家模型已保存；按3项保存开发画面即可。')
        else:export_model()
    win.after(200,auto_export)
