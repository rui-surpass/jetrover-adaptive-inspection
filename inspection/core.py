"""Metres, radians; T_A_B maps points from B to A. Optical +Z looks forward.

Finite multistart numerical search, not a proof of feasibility/infeasibility.
Collision checking belongs to the ROS/MoveIt adapter, never to this module.
"""
from dataclasses import dataclass, field
import math
import xml.etree.ElementTree as ET
import numpy as np


def vector(value, size, name):
    a = np.asarray(value, dtype=float)
    if a.shape != (size,) or not np.isfinite(a).all():
        raise ValueError(f'{name}: expected {size} finite numbers')
    return a


def unit(value):
    a = vector(value, 3, 'direction')
    if np.linalg.norm(a) < 1e-10:
        raise ValueError('zero direction')
    return a / np.linalg.norm(a)


def rotation(axis, angle):
    x, y, z = unit(axis)
    s = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle)*s + (1-math.cos(angle))*(s@s)


def origin(element):
    t = np.eye(4)
    if element is not None:
        t[:3, 3] = vector(element.get('xyz', '0 0 0').split(), 3, 'xyz')
        r, p, y = vector(element.get('rpy', '0 0 0').split(), 3, 'rpy')
        t[:3, :3] = rotation([0, 0, 1], y) @ rotation([0, 1, 0], p) @ rotation([1, 0, 0], r)
    return t


class CameraChain:
    def __init__(self, xml, base, camera):
        root = ET.fromstring(xml)
        if root.tag != 'robot' or '${' in xml or '$(env' in xml:
            raise ValueError('expected expanded runtime URDF, not xacro')
        self.root, self.base, self.camera = root, base, camera
        links = [e.get('name') for e in root.findall('link')]
        if len(links) != len(set(links)) or base not in links or camera not in links or base == camera:
            raise ValueError('invalid/duplicate base or camera link')
        by_child = {}
        self.limits = {}
        for j in root.findall('joint'):
            child = j.find('child').get('link')
            if child in by_child:
                raise ValueError('URDF child has multiple parents')
            by_child[child] = j
            if j.get('type') in ('revolute', 'prismatic') and j.find('mimic') is None:
                lim = j.find('limit')
                lo, hi = float(lim.get('lower')), float(lim.get('upper'))
                if not np.isfinite([lo, hi]).all() or lo >= hi:
                    raise ValueError('invalid joint limits')
                self.limits[j.get('name')] = (lo, hi)
        chain, seen, link = [], set(), camera
        while link != base:
            if link in seen or link not in by_child:
                raise ValueError('no unique base-to-camera chain')
            seen.add(link)
            j = by_child[link]
            chain.append(j)
            link = j.find('parent').get('link')
        self.chain = []
        self.names = []
        for j in reversed(chain):
            typ, name = j.get('type'), j.get('name')
            if typ != 'fixed' and (name not in self.limits or j.find('mimic') is not None):
                raise ValueError('unsupported camera-chain joint: '+name)
            axis_e = j.find('axis')
            axis = unit(axis_e.get('xyz', '1 0 0').split() if axis_e is not None else [1, 0, 0]) if typ != 'fixed' else None
            self.chain.append((origin(j.find('origin')), typ, name, axis))
            if typ != 'fixed':
                self.names.append(name)
        self.lo = np.array([self.limits[n][0] for n in self.names])
        self.hi = np.array([self.limits[n][1] for n in self.names])

    def check_state(self, state, names=None):
        for name in self.names if names is None else names:
            if name not in state or name not in self.limits:
                raise ValueError('missing/unbounded joint: '+name)
            value = float(state[name])
            lo, hi = self.limits[name]
            if not math.isfinite(value) or value < lo-1e-9 or value > hi+1e-9:
                raise ValueError('invalid/out-of-limit joint: '+name)

    def fk(self, state):
        self.check_state(state)
        t = np.eye(4)
        for initial, typ, name, axis in self.chain:
            t = t @ initial
            if typ == 'fixed':
                continue
            m = np.eye(4)
            if typ == 'revolute':
                m[:3, :3] = rotation(axis, float(state[name]))
            else:
                m[:3, 3] = axis * float(state[name])
            t = t @ m
        return t


@dataclass
class Task:
    frame: str
    point: np.ndarray
    normal: np.ndarray
    corners: np.ndarray
    distance: float | None
    distance_tol: float | None
    aim_tol: float
    incidence_tol: float
    k: np.ndarray
    width: int
    height: int
    margin: float
    distortion: list = field(default_factory=list)
    distortion_model: str = 'plumb_bob'
    center_first: bool = False

    @classmethod
    def parse(cls, data):
        if data.get('schema') != 'inspection-target-v1':
            raise ValueError('unknown task schema')
        point = vector(data['point_m'], 3, 'point_m')
        normal = unit(data['normal_toward_camera'])
        corners = np.asarray(data['corners_m'], dtype=float)
        if corners.shape != (4, 3) or not np.isfinite(corners).all():
            raise ValueError('exactly four finite ROI corners required')
        if np.max(np.abs((corners-point) @ normal)) > 0.002:
            raise ValueError('ROI corners not on local plane (2 mm tolerance)')
        if np.linalg.matrix_rank(corners-point, tol=1e-8) != 2:
            raise ValueError('degenerate ROI')
        # Enforce ordered convex polygon and point inside it, not four arbitrary points.
        edge = np.roll(corners, -1, axis=0)-corners
        cross = np.cross(edge, np.roll(edge, -1, axis=0)) @ normal
        if not (np.all(cross > 1e-10) or np.all(cross < -1e-10)):
            raise ValueError('ROI must be a convex ordered quadrilateral')
        inside = np.cross(edge, point-corners) @ normal
        if not (np.all(inside >= -1e-10) or np.all(inside <= 1e-10)):
            raise ValueError('target point outside ROI')
        camera = data['intrinsics']
        k = np.asarray(camera['K'], dtype=float)
        if k.shape != (3, 3) or not np.isfinite(k).all() or not np.allclose(k[2], [0, 0, 1]) or k[0, 0] <= 0 or k[1, 1] <= 0 or abs(k[0, 1])+abs(k[1, 0]) > 1e-9:
            raise ValueError('expected rectified pinhole camera K')
        width, height = camera['width'], camera['height']
        if type(width) is not int or type(height) is not int or min(width, height) < 2:
            raise ValueError('integer image dimensions required')
        distortion=[]
        distortion_model=camera.get('distortion_model','plumb_bob')
        if camera.get('rectified') is not True:
            from .camera_model import coefficients
            nominal=(data.get('execution_mode')=='factory_nominal_trial' and camera.get('parameter_basis')=='factory_nominal_unverified')
            if camera.get('raw_model_verified') is not True and not nominal:
                raise ValueError('raw camera model has not been verified')
            distortion=list(camera.get('D',[]))
            coefficients(distortion,distortion_model)
        settings = data['imaging']
        free_distance = settings.get('distance_unconstrained', False)
        if type(free_distance) is not bool or (free_distance and data.get('execution_mode')!='factory_nominal_trial'):
            raise ValueError('距离不限只适用于厂家参数试跑')
        d, dt = (None,None) if free_distance else (float(settings['distance_m']),float(settings['distance_tolerance_m']))
        if not free_distance and (not np.isfinite([d,dt]).all() or not 0 < dt < d):
            raise ValueError('拍摄距离或距离容差无效')
        a, inc, margin = [float(settings[n]) for n in ('aim_tolerance_deg', 'incidence_tolerance_deg', 'min_margin_px')]
        if not np.isfinite([a, inc, margin]).all() or not 0 < a < 45 or not 0 < inc < 80 or not 0 <= margin < min(width, height)/2:
            raise ValueError('invalid imaging tolerances')
        frame = data['frame_id']
        if not isinstance(frame, str) or not frame or frame.startswith('/'):
            raise ValueError('invalid frame_id')
        center_first = settings.get('center_first', False)
        if type(center_first) is not bool or (center_first and not free_distance):
            raise ValueError('居中优先仅用于厂家距离不限试跑')
        return cls(frame, point, normal, corners, d, dt, a, inc, k, width, height, margin,distortion,distortion_model,center_first)

    def image_center_ray(self):
        from .camera_model import rays
        center=np.array([[(self.width-1)/2,(self.height-1)/2]])
        return unit(rays(center,self.k,self.distortion,self.distortion_model)[0])

    def metrics(self, t):
        v = self.point-t[:3, 3]
        distance = float(np.linalg.norm(v))
        if distance < 1e-10:
            return {'accepted': False, 'reason': 'camera at target'}
        direction = v/distance
        aim = math.degrees(math.acos(float(np.clip(direction @ t[:3, 2], -1, 1))))
        incidence = math.degrees(math.acos(float(np.clip(-direction @ self.normal, -1, 1))))
        camera_direction=direction @ t[:3,:3]
        pc = (self.corners-t[:3, 3]) @ t[:3, :3]
        if np.min(pc[:, 2]) <= 1e-6:
            return {'accepted': False, 'reason': 'ROI behind camera'}
        homogeneous = pc @ self.k.T
        pix = homogeneous[:, :2]/homogeneous[:, 2, None]
        center_projection=camera_direction[:2]/camera_direction[2]
        if self.distortion:
            from .camera_model import distort
            # Distortion curves projected polygon edges; inspect intermediate points too.
            edge=np.roll(pc,-1,axis=0)-pc
            boundary=np.concatenate([pc+alpha*edge for alpha in np.linspace(0,1,17)])
            pix=distort(boundary[:,:2]/boundary[:,2,None],self.distortion,self.distortion_model)*np.array([self.k[0,0],self.k[1,1]])+self.k[:2,2]
            center_projection=distort(center_projection[None,:],self.distortion,self.distortion_model)[0]
        center_px=center_projection*np.array([self.k[0,0],self.k[1,1]])+self.k[:2,2]
        offset=float(np.linalg.norm(center_px-[(self.width-1)/2,(self.height-1)/2]))
        center_limit=min(self.k[0,0],self.k[1,1])*math.tan(math.radians(self.aim_tol))
        margin = float(min(pix[:, 0].min(), pix[:, 1].min(), self.width-1-pix[:, 0].max(), self.height-1-pix[:, 1].max()))
        distance_error = None if self.distance is None else abs(distance-self.distance)
        viewing_ok=(incidence<90 and offset<=center_limit) if self.center_first else incidence<=self.incidence_tol
        return {'distance_m': distance, 'distance_error_m': distance_error,
                'aim_error_deg': aim, 'incidence_deg': incidence, 'center_offset_px':offset,'margin_px': margin,
                'accepted': bool((distance_error is None or distance_error <= self.distance_tol)
                                 and aim <= self.aim_tol and viewing_ok and margin >= self.margin)}


def minimize_bounded(fun, initial, lo, hi, iterations=100):
    """Damped finite-difference least squares with projected line search."""
    x = np.clip(np.asarray(initial, float), lo, hi)
    damping = 1e-3
    for _ in range(iterations):
        r = fun(x)
        jac = np.empty((len(r), len(x)))
        for j in range(len(x)):
            y = x.copy()
            h = 1e-5 if x[j]+1e-5 <= hi[j] else -1e-5
            y[j] += h
            jac[:, j] = (fun(y)-r)/h
        step = np.linalg.solve(jac.T@jac+damping*np.eye(len(x)), -jac.T@r)
        length = np.linalg.norm(step)
        if length > .3:
            step *= .3/length
        old = float(r@r)
        improved = False
        for scale in (1., .5, .25, .1):
            y = np.clip(x+scale*step, lo, hi)
            residual = fun(y)
            if float(residual@residual) < old-1e-12:
                improved = True
                break
        if improved:
            delta = np.linalg.norm(y-x)
            x = y
            damping = max(1e-7, damping*.5)
            if delta < 1e-7:
                break
        else:
            damping *= 10
            if damping > 1e6:
                break
    return x


def solve(chain, state, task, starts=24, progress=None, *, optimizer=minimize_bounded, joint_window_rad=None):
    if task.frame != chain.base:
        raise ValueError('task frame differs from robot base; transform before solving')
    if type(starts) is not int or not 1 <= starts <= 100:
        raise ValueError('starts must be 1..100')
    chain.check_state(state)
    q0 = np.array([state[n] for n in chain.names])
    lo,hi=chain.lo,chain.hi
    if joint_window_rad is not None:
        if not np.isfinite(joint_window_rad) or joint_window_rad<=0:
            raise ValueError('关节搜索范围无效')
        lo=np.maximum(lo,q0-joint_window_rad)
        hi=np.minimum(hi,q0+joint_window_rad)
    ideal = None if task.distance is None else task.point + task.distance*task.normal
    center_ray=task.image_center_ray() if task.center_first else None
    def residual(x,incidence_weight=0.):
        q = dict(state)
        q.update(zip(chain.names, x))
        t = chain.fk(q)
        # Roll is intentionally unconstrained: the 4-DOF camera chain cannot do arbitrary 6-D poses.
        if ideal is None:
            ray=task.point-t[:3, 3]
            ray=ray/max(float(np.linalg.norm(ray)),1e-9)
            if center_ray is not None:
                return np.r_[t[:3,:3]@center_ray-ray,incidence_weight*(ray+task.normal)]
            return np.r_[t[:3,2]-ray,ray+task.normal]
        return np.r_[(t[:3, 3]-ideal)/task.distance, t[:3, 2]+task.normal]
    rng = np.random.default_rng(20261121)
    seeds = [np.clip(q0,lo,hi), (lo+hi)/2] + [rng.uniform(lo,hi) for _ in range(starts-1)]
    candidates = []
    for index,seed in enumerate(seeds):
        if progress is not None:progress(index+1,len(seeds))
        fits=[optimizer(residual, seed, lo, hi)]
        if task.center_first:
            fits.append(optimizer(lambda x:residual(x,.18),fits[0],lo,hi))
        for x in fits:
            q = dict(state)
            q.update({n: float(v) for n, v in zip(chain.names, x)})
            t = chain.fk(q)
            metrics = task.metrics(t)
            if not metrics['accepted'] or any(np.linalg.norm(x-np.array([c['joints'][n] for n in chain.names])) < .01 for c in candidates):
                continue
            candidates.append({'joints': {n: float(v) for n, v in q.items()}, 'camera_matrix': t.tolist(), 'metrics': metrics,
                               'joint_change_rad': float(np.linalg.norm(x-q0))})
    if task.center_first:
        return sorted(candidates,key=lambda c:(max(0.,c['metrics']['incidence_deg']-task.incidence_tol),c['joint_change_rad']))[:8]
    return sorted(candidates, key=lambda c: c['joint_change_rad'])[:8]


def validate_trajectory(names, points, times, start, goal, limits, tolerance=.01):
    if len(names) != len(set(names)) or set(names) != set(goal) or not points or len(points) != len(times):
        raise ValueError('trajectory joint names/points mismatch')
    data = np.asarray(points, dtype=float)
    ts = np.asarray(times, dtype=float)
    if data.shape != (len(times), len(names)) or not np.isfinite(data).all() or not np.isfinite(ts).all() or ts[0] < 0 or (len(ts) > 1 and np.any(np.diff(ts) <= 0)):
        raise ValueError('nonfinite trajectory or invalid time order')
    for i, name in enumerate(names):
        lo, hi = limits[name]
        if np.any(data[:, i] < lo-1e-8) or np.any(data[:, i] > hi+1e-8):
            raise ValueError('trajectory exceeds limits: '+name)
        if abs(data[0, i]-start[name]) > .03 or abs(data[-1, i]-goal[name]) > tolerance:
            raise ValueError('trajectory start/end mismatch: '+name)
    return data
