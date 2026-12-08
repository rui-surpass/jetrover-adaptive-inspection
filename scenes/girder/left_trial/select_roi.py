"""Two manual ROI boxes using the existing inspection canvas behavior."""
import tkinter as tk
from tkinter import messagebox, ttk
from PIL import Image, ImageTk

from inspection.roi_canvas import App


class SelectionWindow(App):
    def __init__(self, root, image, evaluate, suggest, heartbeat):
        self.root=root
        self.rgb=image
        self.frozen=True
        self.anchor=None
        self.scale=1.
        self.offset=(0,0)
        self.boxes={}
        self.result=None
        self.evaluate=evaluate
        self.suggest=suggest
        self.heartbeat=heartbeat
        self.kind=tk.StringVar(value='target')
        self.selection=tk.StringVar(value='未选择区域')
        self.status=tk.StringVar(value='先框住整条黑色裂纹，再框旁边平整的钢板。')
        root.title('JetRover 虚拟相机｜停车后框选裂纹')
        root.geometry(f'{min(1120,root.winfo_screenwidth()-50)}x{min(820,root.winfo_screenheight()-100)}')
        root.minsize(620,460)
        bar=ttk.Frame(root,padding=(8,6))
        bar.pack(fill='x')
        ttk.Radiobutton(bar,text='① 裂纹（红框）',variable=self.kind,value='target').pack(side='left')
        ttk.Radiobutton(bar,text='② 同一板面的平整区域（蓝框）',variable=self.kind,value='plane').pack(side='left',padx=12)
        actions=ttk.Frame(root,padding=(8,3))
        actions.pack(fill='x')
        ttk.Button(actions,text='开始自适应调姿',command=self.submit).pack(side='left',padx=(0,8))
        ttk.Button(actions,text='填入建议框',command=self.apply_suggestion).pack(side='left')
        ttk.Button(actions,text='清空重选',command=self.clear).pack(side='left',padx=8)
        ttk.Label(root,textvariable=self.status,padding=(8,3),wraplength=600).pack(fill='x')
        self.canvas=tk.Canvas(root,bg='#222831',highlightthickness=0)
        self.canvas.pack(fill='both',expand=True,padx=8)
        self.canvas.bind('<Configure>',lambda _:self.render())
        self.canvas.bind('<ButtonPress-1>',self.begin)
        self.canvas.bind('<B1-Motion>',self.drag)
        self.canvas.bind('<ButtonRelease-1>',self.end)
        ttk.Label(root,textvariable=self.selection,padding=(8,0,8,8),wraplength=740).pack(fill='x')
        root.protocol('WM_DELETE_WINDOW',root.destroy)
        root.bind('<Escape>',lambda _:root.destroy())
        root.lift()
        root.after(70,self.tick)

    def tick(self):
        try:
            self.heartbeat()
        except Exception:
            self.root.destroy()
            return
        self.root.after(70,self.tick)

    def submit(self):
        print(f'Manual ROI submitted: {self.boxes}',flush=True)
        try:
            values=self.evaluate(self.boxes)
        except ValueError as exc:
            self.show_error(exc)
            return
        print('Manual ROI accepted. Starting adaptive planning.',flush=True)
        self.result=dict(self.boxes),values
        self.root.destroy()

    def show_error(self,exc):
        print(f'Manual ROI rejected: {exc}',flush=True)
        self.status.set(str(exc))
        messagebox.showwarning('框选需要确认',str(exc),parent=self.root)

    def apply_suggestion(self):
        try:
            boxes=self.suggest()
        except ValueError as exc:
            self.show_error(exc)
            return
        self.boxes=boxes
        self.selection.set('建议的红框和蓝框已填入，可以重画任意一框。')
        self.status.set('确认红框包住裂纹、蓝框位于同一块钢板，再点开始自适应调姿。')
        self.render()


def select(image,evaluate,suggest,heartbeat):
    root=tk.Tk()
    window=SelectionWindow(root,image,evaluate,suggest,heartbeat)
    root.mainloop()
    if window.result is None:
        raise InterruptedError('框选取消，未发送自适应调姿指令。')
    return window.result


def show_review(out,before,after,heartbeat):
    root=tk.Tk()
    root.title('JetRover 虚拟巡检｜入画与调姿对比')
    path=out/'comparison.png'
    ttk.Label(root,text='停车初始视野 → 搜索入画与框选 → 调姿后复拍',padding=10).pack()
    with Image.open(path) as image:
        image.thumbnail((root.winfo_screenwidth()-80,root.winfo_screenheight()-220),
                        Image.Resampling.LANCZOS)
        photo=ImageTk.PhotoImage(image)
    ttk.Label(root,image=photo).pack(padx=10)
    text=(f'中心瞄准偏差：{before["aim_error_deg"]:.2f}° → {after["aim_error_deg"]:.2f}°   '
          f'板面入射角：{before["incidence_deg"]:.1f}° → {after["incidence_deg"]:.1f}°')
    ttk.Label(root,text=text,padding=10).pack()
    ttk.Label(root,text=f'青色标记为画面中心。对比图已保存至 {path}',
              wraplength=root.winfo_screenwidth()-100).pack(padx=10,pady=(0,8))
    ttk.Button(root,text='完成并关闭仿真',command=root.destroy).pack(pady=(0,10))
    def tick():
        heartbeat()
        root.after(80,tick)
    root.after(80,tick)
    root.mainloop()
