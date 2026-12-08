#!/usr/bin/env python3
"""Offline / read-only ROS camera ROI workbench. No robot command interfaces."""
import argparse
import json
import queue
import time
from pathlib import Path
import tkinter as tk
from tkinter import filedialog,messagebox,ttk
import numpy as np
from PIL import Image,ImageTk,ImageDraw
from inspection.roi_data import normalized_box,save_capture


def demo_image():
    image=Image.new('RGB',(1280,720),(203,209,214))
    draw=ImageDraw.Draw(image)
    draw.rectangle((100,100,1180,640),fill=(157,168,178),outline=(65,75,85),width=5)
    draw.line([(470,260),(506,293),(490,320),(540,345),(533,374),(585,411)],fill=(25,27,30),width=4)
    draw.text((130,125),'SYNTHETIC ROI PRACTICE - NO DEPTH - NOT A REAL CRACK',fill=(15,20,25))
    return np.array(image)


class App:
    def __init__(self,root,output):
        self.root=root;self.output=Path(output);self.camera=None
        self.rgb=None;self.depth=None;self.meta={};self.frozen=True;self.boxes={};self.anchor=None
        self.scale=1.;self.offset=(0,0);self.latest=None;self.display=None
        root.title('JetRover 图像框选｜只读采集');root.geometry('1180x850')
        bar=ttk.Frame(root,padding=8);bar.pack(fill='x')
        for text,command in [('打开图片',self.open_image),('模拟图练习',self.practice),('连接ROS相机',self.connect),('暂停 / 继续',self.toggle),('清空选框',self.clear),('保存选区',self.save)]:
            ttk.Button(bar,text=text,command=command).pack(side='left',padx=3)
        options=ttk.Frame(root,padding=(8,0));options.pack(fill='x')
        self.kind=tk.StringVar(value='target')
        ttk.Radiobutton(options,text='① 裂纹观察区域（红框）',variable=self.kind,value='target').pack(side='left')
        ttk.Radiobutton(options,text='② 同一板面的平整区域（蓝框）',variable=self.kind,value='plane').pack(side='left',padx=12)
        ttk.Label(options,text='先暂停，再用鼠标拖框；框的是局部单侧板面。').pack(side='left')
        topics=ttk.LabelFrame(root,text='实机相机话题：以现场检查为准，以下只是厂家示例',padding=5);topics.pack(fill='x',padx=8,pady=6)
        self.fields=[]
        for label,default in [('彩色','/depth_cam/rgb/image_raw'),('深度','/depth_cam/depth/image_raw'),('内参','/depth_cam/rgb/camera_info')]:
            ttk.Label(topics,text=label).pack(side='left')
            value=tk.StringVar(value=default);self.fields.append(value)
            ttk.Entry(topics,textvariable=value,width=29).pack(side='left',padx=3)
        self.with_depth=tk.BooleanVar(value=False)
        ttk.Checkbutton(topics,text='同时采集深度',variable=self.with_depth).pack(side='left')
        self.canvas=tk.Canvas(root,bg='#222831',highlightthickness=0);self.canvas.pack(fill='both',expand=True,padx=8)
        self.canvas.bind('<Configure>',lambda _:self.render())
        self.canvas.bind('<ButtonPress-1>',self.begin)
        self.canvas.bind('<B1-Motion>',self.drag)
        self.canvas.bind('<ButtonRelease-1>',self.end)
        self.status=tk.StringVar(value='打开一张图片，或点击“模拟图练习”。此界面不会让机械臂运动。')
        ttk.Label(root,textvariable=self.status,padding=8,wraplength=1100).pack(fill='x')
        self.selection=tk.StringVar(value='未选择区域')
        ttk.Label(root,textvariable=self.selection,padding=(8,0,8,8)).pack(fill='x')
        root.protocol('WM_DELETE_WINDOW',self.close)
        root.after(80,self.poll)

    def disconnect(self):
        if self.camera: self.camera.stop();self.camera=None
        self.latest=None

    def set_image(self,image,meta):
        self.disconnect();self.rgb=image;self.depth=None;self.meta=meta;self.frozen=True;self.clear()

    def practice(self):
        self.set_image(demo_image(),{'source':'synthetic_practice','synthetic':True})
        self.status.set('模拟图练习：先框裂纹观察区域，再选旁边同一板面的平整区域。无深度，不能计算真实距离。')

    def open_image(self):
        path=filedialog.askopenfilename(filetypes=[('图像','*.png *.jpg *.jpeg *.bmp *.tif *.tiff'),('所有文件','*')])
        if not path:return
        try:
            with Image.open(path) as image: pixels=np.array(image.convert('RGB'))
            self.set_image(pixels,{'source':'offline_image','source_name':Path(path).name})
            self.status.set('离线图片已打开。框选坐标按原图保存；普通照片没有深度。')
            return True
        except Exception as error:messagebox.showerror('打开失败',str(error))

    def connect(self):
        self.disconnect();self.rgb=None;self.depth=None;self.boxes={};self.meta={};self.frozen=False
        from inspection.ros_camera import RosCamera
        self.camera=RosCamera(*(s.get().strip() for s in self.fields),self.with_depth.get())
        self.status.set('正在连接ROS相机……没有画面时检查相机驱动和话题。');self.render()

    def poll(self):
        if self.camera:
            try:
                while True:self.status.set(self.camera.status.get_nowait())
            except queue.Empty:pass
            try:
                while True:self.latest=self.camera.frames.get_nowait()
            except queue.Empty:pass
            if not self.frozen and self.latest:
                self.rgb,self.depth,self.meta,_=self.latest
                self.render()
        self.root.after(80,self.poll)

    def toggle(self):
        if not self.camera:
            self.status.set('离线图片已固定，可直接框选。');return
        if self.frozen:
            self.frozen=False;self.boxes={};self.anchor=None
            self.status.set('实时观察中；点击“暂停 / 继续”后框选。')
        elif not self.latest or time.monotonic()-self.latest[3]>2:
            self.status.set('没有2秒内的新图像，无法暂停采集；请检查相机连接。')
        else:
            rgb,depth,meta,_=self.latest
            self.rgb=rgb.copy();self.depth=None if depth is None else depth.copy();self.meta=dict(meta)
            self.frozen=True;self.clear();self.meta['frozen_at_unix']=time.time()
            self.status.set('画面已暂停：请依次框选裂纹与平整板面。恢复实时画面会清空选区。')

    def clear(self):
        self.boxes={};self.anchor=None;self.kind.set('target');self.selection.set('未选择区域');self.render()

    def pixel(self,event):
        x=(event.x-self.offset[0])/self.scale;y=(event.y-self.offset[1])/self.scale
        return x,y

    def begin(self,event):
        if self.rgb is None:return
        if not self.frozen:self.status.set('请先暂停画面，再框选。');return
        x,y=self.pixel(event);h,w=self.rgb.shape[:2]
        if 0<=x<w and 0<=y<h:self.anchor=(x,y)

    def drag(self,event):
        if self.anchor is None:return
        self.render();x0,y0=self.anchor;x1,y1=self.pixel(event);ox,oy=self.offset
        self.canvas.create_rectangle(ox+x0*self.scale,oy+y0*self.scale,ox+x1*self.scale,oy+y1*self.scale,outline='yellow',width=2)

    def end(self,event):
        if self.anchor is None:return
        try:
            h,w=self.rgb.shape[:2]
            self.boxes[self.kind.get()]=normalized_box(self.anchor,self.pixel(event),w,h)
            self.selection.set('原图像素坐标 [左, 上, 宽, 高]：裂纹 '+str(self.boxes.get('target','未选'))+'；板面 '+str(self.boxes.get('plane','未选')))
            if self.kind.get()=='target':self.kind.set('plane')
        except ValueError as error:self.status.set(str(error))
        self.anchor=None;self.render()

    def render(self):
        if not hasattr(self,'canvas'):return
        self.canvas.delete('all')
        if self.rgb is None:return
        h,w=self.rgb.shape[:2];cw=max(1,self.canvas.winfo_width());ch=max(1,self.canvas.winfo_height())
        self.scale=min(cw/w,ch/h);dw=max(1,int(w*self.scale));dh=max(1,int(h*self.scale))
        self.offset=((cw-dw)/2,(ch-dh)/2)
        self.display=ImageTk.PhotoImage(Image.fromarray(self.rgb).resize((dw,dh),getattr(Image,'Resampling',Image).BILINEAR))
        self.canvas.create_image(*self.offset,image=self.display,anchor='nw')
        for name,(x,y,bw,bh) in self.boxes.items():
            ox,oy=self.offset;s=self.scale;color='#ff4b4b' if name=='target' else '#42bfff'
            self.canvas.create_rectangle(ox+x*s,oy+y*s,ox+(x+bw)*s,oy+(y+bh)*s,outline=color,width=3)
            self.canvas.create_text(ox+x*s+3,oy+y*s+3,text='裂纹区域' if name=='target' else '平整板面',fill=color,anchor='nw')

    def save(self):
        try:
            if not self.frozen or self.rgb is None:raise ValueError('请先打开图片或暂停实时画面。')
            folder=save_capture(self.output,self.rgb,self.boxes,self.meta,self.depth)
            preview=Image.fromarray(self.rgb);draw=ImageDraw.Draw(preview)
            for name,(x,y,w,h) in self.boxes.items():draw.rectangle((x,y,x+w-1,y+h-1),outline='red' if name=='target' else 'blue',width=3)
            preview.save(folder/'selection_preview.png')
            self.status.set('已保存原图与选区：'+str(folder.resolve())+'。保存操作不发送运动指令。')
        except Exception as error:messagebox.showerror('保存失败',str(error))

    def close(self):self.disconnect();self.root.destroy()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',default='runs/captures');args=parser.parse_args()
    root=tk.Tk();app=App(root,args.output);root.mainloop()
