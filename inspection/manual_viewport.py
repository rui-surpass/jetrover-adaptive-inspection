"""Read-only rendering of exported vendor URDF meshes in the Tk workbench."""
from pathlib import Path
import json
import math
import re
import struct
import time
import tkinter as tk
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw, ImageTk

from .core import origin, rotation, vector

ORANGE = '#eea543'


def stl_triangles(path):
    data = path.read_bytes()
    count = struct.unpack_from('<I', data, 80)[0] if len(data) >= 84 else 0
    if count and len(data) == 84 + 50 * count:
        dtype = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
        triangles = np.frombuffer(data, dtype=dtype, count=count, offset=84)['vertices'].astype(float)
    else:
        vertices = re.findall(rb'\bvertex\s+(\S+)\s+(\S+)\s+(\S+)', data, re.I)
        triangles = np.asarray(vertices, dtype=float).reshape(-1, 3, 3)
    if not len(triangles) or not np.isfinite(triangles).all():
        raise ValueError('网格数据无效：' + path.name)
    return triangles


def simplify(triangles, budget):
    if len(triangles) <= budget:
        return triangles
    low = triangles.min(axis=(0, 1))
    points = triangles.reshape(-1, 3)
    extent = np.ptp(points, axis=0)
    # Give narrow axes enough cells to retain thin panels and curved links.
    extent = np.maximum(extent, max(float(extent.max())*.25, 1e-9))
    # Merge nearby vertices and remove collapsed and duplicate faces.
    for resolution in (64, 48, 36, 28, 22, 17, 13, 10, 7, 5, 3):
        cell = extent / resolution
        keys = np.rint((triangles - low) / cell).astype(np.int32)
        unique, inverse = np.unique(keys.reshape(-1, 3), axis=0, return_inverse=True)
        faces = inverse.reshape(-1, 3)
        valid = (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])
        faces = faces[valid]
        _, keep = np.unique(np.sort(faces, axis=1), axis=0, return_index=True)
        if 0 < len(keep) <= budget:
            # Keep the mesh close to the actual surface instead of snapping it to grid corners.
            counts = np.bincount(inverse)
            centers = np.column_stack([np.bincount(inverse, weights=points[:,i])/counts for i in range(3)])
            return centers[faces[keep]]
    return triangles[np.linspace(0, len(triangles) - 1, budget, dtype=int)]


class DisplayModel:
    """Forward transforms for visual links, including URDF mimic joints."""

    def __init__(self, path):
        path = Path(path)
        robot = ET.parse(path).getroot()
        manifest = json.loads(path.with_name('mesh_manifest.json').read_text(encoding='utf-8'))
        self.parts = []
        self.joints = {}
        tree = {}
        for element in robot.findall('joint'):
            name = element.attrib['name']
            parent = element.find('parent').attrib['link']
            child = element.find('child').attrib['link']
            axis = element.find('axis')
            mimic = element.find('mimic')
            record = (name, child, element.attrib['type'], origin(element.find('origin')),
                      vector(axis.get('xyz').split(), 3, name) if axis is not None else np.array([1., 0., 0.]),
                      None if mimic is None else (mimic.attrib['joint'], float(mimic.get('multiplier', 1)), float(mimic.get('offset', 0))))
            tree.setdefault(parent, []).append(record)
            self.joints[name] = record
        self.chain = []
        pending = ['base_link']
        seen = set()
        while pending:
            parent = pending.pop()
            if parent in seen:
                raise ValueError('三维模型连杆树无效')
            seen.add(parent)
            for record in tree.get(parent, []):
                self.chain.append((parent, record))
                pending.append(record[1])
        colors = self.materials(robot)
        cached = {}
        for link in robot.findall('link'):
            name = link.attrib['name']
            if name not in seen:
                continue
            for visual in link.findall('visual'):
                mesh = visual.find('geometry/mesh')
                if mesh is None:
                    continue
                uri = mesh.attrib['filename']
                source = (path.parent / manifest[uri]).resolve()
                if not source.is_relative_to(path.parent.resolve()) or source.suffix.lower() != '.stl':
                    raise ValueError('三维视口需要导出的 STL 网格')
                if uri not in cached:
                    budget = 3000 if name == 'base_link' else 1250
                    cached[uri] = simplify(stl_triangles(source), budget)
                scale = vector(mesh.get('scale', '1 1 1').split(), 3, 'mesh scale')
                transform = origin(visual.find('origin'))
                points = (cached[uri] * scale) @ transform[:3, :3].T + transform[:3, 3]
                material = visual.find('material')
                color = self.color(material, colors)
                self.parts.append((name, points, color))
        if not self.parts:
            raise ValueError('三维模型没有可显示的网格')

    @staticmethod
    def materials(robot):
        colors = {}
        for material in robot.findall('material'):
            color = material.find('color')
            if color is not None:
                colors[material.attrib['name']] = np.clip(vector(color.attrib['rgba'].split(), 4, 'rgba')[:3], 0, 1)
        return colors

    @staticmethod
    def color(material, colors):
        if material is not None:
            inline = material.find('color')
            if inline is not None:
                return np.clip(vector(inline.attrib['rgba'].split(), 4, 'rgba')[:3], 0, 1)
            if material.get('name') in colors:
                return colors[material.get('name')]
        return np.array([.65, .67, .69])

    def transforms(self, state):
        links = {'base_link': np.eye(4)}
        joint_points = {}
        for parent, (name, child, kind, offset, axis, mimic) in self.chain:
            transform = links[parent] @ offset
            joint_points[name] = transform[:3, 3].copy()
            if mimic:
                reference, factor, intercept = mimic
                angle = factor * state.get(reference, 0.) + intercept
            elif kind in ('revolute', 'prismatic'):
                angle = state[name]
            else:
                angle = state.get(name, 0.)  # Unmeasured continuous wheel rotation.
            if kind in ('revolute', 'continuous'):
                transform[:3, :3] = transform[:3, :3] @ rotation(axis, angle)
            elif kind == 'prismatic':
                transform[:3, 3] += transform[:3, :3] @ (axis * angle)
            links[child] = transform
        return links, joint_points


class MeshViewport(tk.Canvas):
    def __init__(self, parent, joint_config, select):
        super().__init__(parent, bg='#303030', highlightthickness=0)
        self.config_data = joint_config
        self.select = select
        self.model = self.state = self.goal = None
        self.selected = 'joint1'
        self.error = '加载模型后显示三维'
        self._job = self._image = self._drag = None
        self._playback = None
        self.playback_changed = lambda: None
        self._hits = []
        self.reset_view()
        self.bind('<Configure>', lambda _: self.redraw())
        self.bind('<ButtonPress-1>', self.press)
        self.bind('<B1-Motion>', self.drag)
        self.bind('<MouseWheel>', lambda e: self.zoom_by(1.12 if e.delta > 0 else 1 / 1.12))
        self.bind('<Button-4>', lambda _: self.zoom_by(1.12))
        self.bind('<Button-5>', lambda _: self.zoom_by(1 / 1.12))

    def reset_view(self):
        self.yaw, self.pitch, self.zoom = -.65, .45, 1.
        self.redraw()

    def set_model(self, path):
        self.model = DisplayModel(path)
        self.error = ''
        self.redraw()

    def update_state(self, state, goal, selected):
        self._playback = None
        self.state = dict(state) if state else None
        self.goal = dict(goal) if goal else None
        self.selected = selected
        self.playback_changed()
        self.redraw()

    @property
    def playing(self):
        return self._playback is not None

    @property
    def can_play(self):
        return bool(self.model and self.state and self.goal)

    def toggle_playback(self, duration):
        if self.playing:
            self._playback = None
        elif self.can_play and math.isfinite(duration) and 2 <= duration <= 10:
            self._playback = (time.monotonic(),duration)
        self.playback_changed()
        self.redraw()

    def preview_pose(self, now):
        if not self.playing:
            return self.goal
        started, duration = self._playback
        fraction = min(1.,max(0.,(now-started)/duration))
        if fraction==1.:
            self._playback = None
            self.playback_changed()
            return self.goal
        return {name:self.state[name]+fraction*(goal-self.state[name]) for name,goal in self.goal.items()}

    def redraw(self, delay=25):
        if self._job is None:
            self._job = self.after(delay, self.draw)

    def press(self, event):
        self._drag = None
        for name, x, y in self._hits:
            if abs(x-event.x) <= 23 and abs(y-event.y) <= 13:
                self.select(name)
                return
        self._drag = event.x, event.y

    def drag(self, event):
        if self._drag is not None:
            x, y = self._drag
            self.yaw += (event.x-x)*.012
            self.pitch = np.clip(self.pitch+(event.y-y)*.012, -.6, 1.4)
            self._drag = event.x, event.y
            self.redraw()

    def zoom_by(self, factor):
        self.zoom = np.clip(self.zoom*factor, .6, 2.5)
        self.redraw()

    def draw(self):
        if self._job is not None:
            self.after_cancel(self._job)
        self._job = None
        self.delete('all')
        self._hits = []
        width, height = self.winfo_width(), self.winfo_height()
        if min(width, height) < 10:
            return
        if not self.model or not self.state:
            self.create_text(width/2, height/2, text=self.error or '读取关节位置', fill='#dedede')
            return
        try:
            links, joints = self.model.transforms(self.state)
            pose = self.preview_pose(time.monotonic())
            preview = self.model.transforms(pose)[0] if pose else None
            self.draw_meshes(width, height, links, joints, preview)
            if self.playing:
                self.redraw(75)
        except (ValueError, KeyError) as error:
            self.create_text(width/2, height/2, text=f'三维显示失败：{error}', fill=ORANGE, width=width-30)

    def draw_meshes(self, width, height, links, joints, preview):
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        basis = np.array([[cy, -sy, 0], [-sp*sy, -sp*cy, -cp], [cp*sy, cp*cy, -sp]])
        center = np.array([0., 0., .16])
        scale = min(width, height) * 1.23 * self.zoom
        def project(points):
            view = (points-center) @ basis.T
            perspective = .9 / np.maximum(.22, .9 + view[..., 2])
            xy = view[..., :2] * (scale * perspective[..., None]) + [width/2, height*.50]
            return xy, view[..., 2]
        aa = 1.5
        render_size = (round(width*aa),round(height*aa))
        image = Image.new('RGB', render_size, '#303030')
        painter = ImageDraw.Draw(image, 'RGBA')
        ghost_layer = Image.new('RGBA', render_size)
        ghost_painter = ImageDraw.Draw(ghost_layer)
        for shift in np.arange(-.55, .56, .05):
            for points in (([-.55,shift,0],[.55,shift,0]), ([shift,-.55,0],[shift,.55,0])):
                xy, _ = project(np.array(points));painter.line([tuple(p) for p in xy*aa], fill='#505050')
        faces = []
        for is_preview, pose in ((False, links),(True, preview)):
            if pose is None:
                continue
            for link, points, color in self.model.parts:
                transform = pose[link]
                if is_preview and np.allclose(transform, links[link]):
                    continue
                world = points @ transform[:3,:3].T + transform[:3,3]
                xy, depth = project(world)
                normals = np.cross(world[:,1]-world[:,0], world[:,2]-world[:,0])
                shade = .48 + .52*np.abs(normals @ np.array([.35,-.4,.845])) / np.maximum(np.linalg.norm(normals,axis=1),1e-12)
                rgb = np.clip((.15+color[None,:]*shade[:,None]*.85)*255,0,255).astype(int)
                faces.extend(zip(depth.mean(axis=1),xy*aa,rgb,shade,[is_preview]*len(xy)))
        for _, poly, color, shade, ghost in sorted(faces,key=lambda f:f[0], reverse=True):
            polygon=[tuple(p) for p in poly]
            if ghost:
                ghost_painter.polygon(polygon,fill=(245,int(128+60*shade),45,120))
            else:
                painter.polygon(polygon,fill=(*map(int,color),255))
                # A nearer solid surface occludes earlier preview triangles.
                ghost_painter.polygon(polygon,fill=(0,0,0,0))
        image.paste(ghost_layer,mask=ghost_layer.getchannel('A'))
        image = image.resize((width,height),getattr(Image,'Resampling',Image).LANCZOS)
        self._image = ImageTk.PhotoImage(image, master=self)
        self.create_image(0,0,anchor='nw',image=self._image)
        for index, (name, spec) in enumerate(self.config_data.items()):
            if name == 'r_joint' or name not in joints:
                continue
            (x,y), _ = project(joints[name])
            label_x = float(np.clip(x + (-55 if index%2 else 55), 25, width-25))
            label_y = float(np.clip(y + (-24 if index%2 else 15), 15, height-15))
            while any(abs(label_x-hx)<46 and abs(label_y-hy)<25 for _,hx,hy in self._hits):
                label_y += 27
                if label_y > height-15:
                    break
            if label_y > height-15:
                continue
            selected = name == self.selected
            self.create_line(x,y,label_x,label_y,fill=ORANGE if selected else '#aaaaaa')
            self.create_oval(x-3,y-3,x+3,y+3,fill=ORANGE if selected else 'white',outline='')
            self.create_rectangle(label_x-22,label_y-12,label_x+22,label_y+12,fill=ORANGE if selected else '#e7e7e7',outline='')
            self.create_text(label_x,label_y,text=f'ID {spec["id"]}',fill='#222222')
            self._hits.append((name,label_x,label_y))
