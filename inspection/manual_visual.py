"""Read-only URDF skeleton view. No ROS, serial or motion commands."""
import tkinter as tk
import math
import xml.etree.ElementTree as ET
import numpy as np
from .core import CameraChain

class ArmSkeleton:
    def __init__(self,xml,base,camera,joint_config):
        root=ET.fromstring(xml);self.joints=joint_config;self.chains={}
        for joint in root.findall('joint'):
            name=joint.get('name')
            if name in joint_config and name!='r_joint':
                self.chains[name]=CameraChain(xml,base,joint.find('child').get('link'))
        if set(self.chains)!=set(joint_config)-{'r_joint'}:raise ValueError('模型关节与当前关节配置不完整匹配')
        self.camera=CameraChain(xml,base,camera)
        self.optical=CameraChain(xml,base,'depth_cam_color_optical_frame') if root.find("link[@name='depth_cam_color_optical_frame']") is not None else None
    def points(self,state):
        if not state:raise ValueError('尚未取得实测关节')
        points={}
        # Include all actual intermediate joint origins; no invented link lengths.
        for name,chain in self.chains.items():
            points[name]=chain.fk(state)[:3,3]
        return points,self.camera.fk(state)

class ManualVisual(tk.Canvas):
    def __init__(self,parent,config,select):
        super().__init__(parent,bg='#f5f8fb',highlightthickness=0,width=560,height=440)
        self.config_data=config;self.select=select;self.model=None;self.measured=None;self.preview=None
        self.selected='joint1';self.yaw=.65;self.pitch=.35;self.drag_origin=None;self.error='三维模型未加载'
        self.bind('<Configure>',lambda e:self.draw());self.bind('<ButtonPress-1>',self.press)
        self.bind('<B1-Motion>',self.drag)
    def press(self,event):
        hit=self.find_closest(event.x,event.y)
        for tag in self.gettags(hit):
            if tag.startswith('joint:'):self.select(tag[6:]);return
        self.drag_origin=(event.x,event.y)
    def drag(self,event):
        if self.drag_origin:
            x,y=self.drag_origin;self.yaw+=(event.x-x)*.01;self.pitch=max(-1.3,min(1.3,self.pitch+(event.y-y)*.01))
            self.drag_origin=(event.x,event.y);self.draw()
    def set_model(self,xml):
        self.model=ArmSkeleton(xml,'base_link','depth_cam_link',self.config_data['joints']);self.error='';self.draw()
    def update_state(self,state,preview=None):
        self.measured=dict(state) if state else None;self.preview=dict(preview) if preview else None;self.draw()
    def draw(self):
        self.delete('all');w=max(self.winfo_width(),560);h=max(self.winfo_height(),440)
        self.create_text(16,18,text='蓝色：最近实测快照   橙色虚线：本次预览（未发送）',anchor='w',fill='#25435b')
        if not self.model or not self.measured:
            self.create_text(w/2,110,text=self.error or '先读取真实位置；不显示默认姿态',fill='#50687a')
            # Locator only, explicitly never a kinematic pose.
            self.create_text(w/2,150,text='以下仅为ID索引，非实际姿态',fill='#50687a')
            for i,name in enumerate(self.config_data['arm_joints']):
                x=70+i*(w-140)/4;y=220
                self.create_oval(x-22,y-22,x+22,y+22,fill='#ffd174' if name==self.selected else '#e8f1f5',outline='#247a9b',tags=('joint:'+name,))
                self.create_text(x,y,text='ID'+str(self.config_data['joints'][name]['id']),tags=('joint:'+name,))
                self.create_text(x,y+40,text=name,tags=('joint:'+name,))
            return
        try:
            actual,cam=self.model.points(self.measured)
            target,tcam=self.model.points(self.preview) if self.preview else ({},None)
            allp=[np.zeros(3),*actual.values(),cam[:3,3],*target.values()]
            center=np.mean(allp,axis=0);scale=min(w*.72,h*.62)/max(.15,np.ptp(np.array(allp),axis=0).max())
            cy,sy=math.cos(self.yaw),math.sin(self.yaw);cp,sp=math.cos(self.pitch),math.sin(self.pitch)
            def project(p):
                x,y,z=np.array(p)-center;u=cy*x-sy*y;v=sp*(sy*x+cy*y)-cp*z
                return w/2+u*scale,h*.48+v*scale
            for pts,color,dash in [(actual,'#247a9b',None),(target,'#de8a20',(6,4))]:
                prev=project(np.zeros(3))
                for index,name in enumerate(self.config_data['arm_joints']):
                    if name not in pts:continue
                    cur=project(pts[name]);self.create_line(*prev,*cur,fill=color,width=4,dash=dash);prev=cur
                    if not dash:
                        x,y=cur;tag='joint:'+name
                        self.create_oval(x-7,y-7,x+7,y+7,fill='#ffd174' if name==self.selected else 'white',outline=color,width=2,tags=(tag,))
                        lx=w-150;rank=sorted(actual,key=lambda n:project(actual[n])[1]).index(name);ly=90+rank*60
                        self.create_line(x,y,lx-8,ly,fill='#a6bac5',width=1)
                        self.create_text(lx,ly,text='ID%d  %.1f°'%(self.config_data['joints'][name]['id'],np.degrees(self.measured[name])),anchor='w',fill=color,tags=(tag,))
            for t,color in [(cam,'#247a9b'),(tcam,'#de8a20')]:
                if t is None:continue
                a=project(t[:3,3]);b=project(t[:3,3]+t[:3,2]*.06)
                self.create_rectangle(a[0]-6,a[1]-5,a[0]+6,a[1]+5,outline=color,width=2)
                # This is camera-link Z; optical orientation is not assumed.
                if t is cam:self.create_text(a[0]-12,a[1]+30,text='相机安装位置',anchor='e',fill=color)
            if self.model.optical:
                optical=self.model.optical.fk(self.measured);a=project(optical[:3,3]);b=project(optical[:3,3]+optical[:3,2]*.10)
                self.create_line(*a,*b,arrow='last',fill='#245b7e',width=2)
                self.create_text(b[0],b[1]-12,text='名义光轴',fill='#245b7e')
            self.create_text(16,h-30,anchor='w',text='运行URDF连杆骨架（非碰撞预览）；拖动空白旋转视角。ID10抓手不控制。',fill='#50687a')
        except (ValueError,KeyError) as e:
            self.create_text(w/2,100,text='模型无法显示：'+str(e),fill='#9b422e',width=w-40)
