"""Geometry and rendered RGB-D for the steel-box-girder inspection specimen (metres)."""
from dataclasses import dataclass
from math import atan2, cos, floor, sin, sqrt

import numpy as np

from inspection.target_geometry import compute_target

FRAME = 'base_link'
WALL_X = .45
FLOOR_Z = -.145
TOP_Z = .465
CRACK_WIDTH = .0015
RIB_CENTERS = ((17, -.15), (18, .45))
DIAPHRAGM_ROWS = 24
ROW_HEIGHT = (TOP_Z - FLOOR_Z) / DIAPHRAGM_ROWS


def clearance_half_width(row_top):
    return .094 + .065 * max(0., (row_top - .342) / .123)


# Use the actual modeled right edge of rib 17's cutout at the crack root.
ROOT_Z = .383
ROOT_ROW = floor((ROOT_Z - FLOOR_Z) / ROW_HEIGHT)
ROOT_Y = RIB_CENTERS[0][1] + clearance_half_width(FLOOR_Z + (ROOT_ROW + 1) * ROW_HEIGHT)
CRACK_YZ = np.array([[0., 0.], [.006, .002], [.0145, .004],
                     [.020, .008], [.022, .011], [.028, .015],
                     [.034, .019]]) + [ROOT_Y, ROOT_Z]
K = np.array([[520., 0., 320.], [0., 520., 240.], [0., 0., 1.]])
IMAGE_SIZE = (640, 480)


@dataclass(frozen=True)
class Plate:
    name: str
    center: tuple
    size: tuple
    roll: float = 0.

    @property
    def rotation(self):
        c, s = cos(self.roll), sin(self.roll)
        return np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])


def plates():
    """Solid plates. The bottom passage and the U-rib clearances are open volumes."""
    yield Plate('bottom', (0., 0., FLOOR_Z - .006), (2.6, 1.75, .012))
    yield Plate('deck', (0., 0., TOP_Z + .008), (2.6, 1.75, .016))
    for side in (-1, 1):
        yield Plate(f'web_{side}', (0., side * .882, .16), (2.6, .014, .61))
    for rib, y in RIB_CENTERS:
        yield Plate(f'rib_{rib}_bottom', (0., y, .342), (2.6, .17, .008))
        for side in (-1, 1):
            dy, dz = side * .065, .119
            yield Plate(f'rib_{rib}_side_{side}', (0., y + side * .1175, .4055),
                        (2.6, sqrt(dy*dy + dz*dz), .008), atan2(dz, dy))
    # Horizontal strips follow the tapered rib profiles and leave the lower
    # access opening clear.
    for row in range(DIAPHRAGM_ROWS):
        z0 = FLOOR_Z + row * ROW_HEIGHT
        z1 = FLOOR_Z + (row + 1) * ROW_HEIGHT
        z = (z0 + z1) / 2
        openings = [(-.68, -.28)] if z0 < .18 else []
        if z1 > .330:
            half_width = clearance_half_width(z1)
            openings += [(y - half_width, y + half_width) for _, y in RIB_CENTERS]
        left = -.875
        for index, (lo, hi) in enumerate(sorted(openings) + [(.875, .875)]):
            if lo > left:
                yield Plate(f'diaphragm_{row:02}_{index}', (WALL_X + .006, (left + lo)/2, z),
                            (.012, lo - left, z1 - z0))
            left = max(left, hi)


def render_capture(camera, geometry):
    """Ray-cast the same solid plates used for MoveIt, then shade the visible crack."""
    width, height = IMAGE_SIZE
    v, u = np.mgrid[:height, :width]
    rays = np.stack(((u-K[0, 2])/K[0, 0], (v-K[1, 2])/K[1, 1],
                     np.ones_like(u)), axis=-1)
    rays = rays @ camera[:3, :3].T
    camera_origin = camera[:3, 3]
    depth = np.full((height, width), np.inf)
    visible_diaphragm = np.zeros(depth.shape, bool)
    rgb = np.full((*depth.shape, 3), (37, 44, 51), dtype=np.uint8)
    for plate in geometry:
        basis = plate.rotation
        direction = rays @ basis
        offset = (camera_origin - plate.center) @ basis
        half = np.asarray(plate.size) / 2
        parallel = np.abs(direction) < 1e-12
        divisor = np.where(parallel, 1., direction)
        a, b = (-half - offset) / divisor, (half - offset) / divisor
        near = np.where(parallel, -np.inf, np.minimum(a, b)).max(axis=-1)
        far = np.where(parallel, np.inf, np.maximum(a, b)).min(axis=-1)
        hit = (~np.any(parallel & (np.abs(offset) > half), axis=-1)
               & (far >= near) & (near > .035) & (near < depth))
        is_diaphragm = plate.name.startswith('diaphragm')
        depth[hit] = near[hit]
        visible_diaphragm[hit] = is_diaphragm
        rgb[hit] = (182, 193, 200) if is_diaphragm else (103, 120, 132)
    depth[~np.isfinite(depth)] = 0.
    yz = camera_origin[1:] + depth[..., None] * rays[..., 1:]
    distance = np.full(depth.shape, np.inf)
    for a, b in zip(CRACK_YZ[:-1], CRACK_YZ[1:]):
        vector = b - a
        along = np.clip((yz-a) @ vector / (vector @ vector), 0., 1.)
        distance = np.minimum(distance, np.linalg.norm(yz-a-along[..., None]*vector, axis=-1))
    front = abs(camera_origin[0] + depth * rays[..., 0] - WALL_X) < 1e-6
    crack = visible_diaphragm & front & (distance <= CRACK_WIDTH / 2)
    rgb[crack] = (25, 19, 16)
    return rgb, depth, visible_diaphragm & front


def detect_crack(rgb):
    """Threshold the black crack in this simulated steel surface."""
    y, x = np.where((rgb[:, :, 0] < 34) & (rgb[:, :, 1] < 30) & (rgb[:, :, 2] < 26))
    if len(x) < 24 or np.ptp(x) < 8:
        raise ValueError('裂缝可见像素不足，调整初始观察位')
    xmin, ymin, xmax, ymax = x.min()-4, y.min()-4, x.max()+4, y.max()+4
    return [int(n) for n in (xmin, ymin, xmax-xmin+1, ymax-ymin+1)], int(len(x))


def make_task(camera, settings):
    rgb, depth, front = render_capture(camera, tuple(plates()))
    target, count = detect_crack(rgb)
    x, y, w, h = target
    size = 22
    center_x = np.clip(x + w//2, size, IMAGE_SIZE[0]-size)
    center_y = np.clip(y + h//2, size, IMAGE_SIZE[1]-size)
    offset = size//2 + 3
    candidates = ((x+w+offset, center_y), (x-offset, center_y),
                  (center_x, y-offset), (center_x, y+h+offset))
    for px, py in candidates:
        if (0 <= px-size//2 and px+size//2 <= IMAGE_SIZE[0]
                and 0 <= py-size//2 and py+size//2 <= IMAGE_SIZE[1]
                and front[py-size//2:py+size//2, px-size//2:px+size//2].all()):
            plane = [int(px-size//2), int(py-size//2), size, size]
            break
    else:
        raise ValueError('裂缝附近没有足够完整的横隔板深度面')
    meta = dict(K=K.tolist(), T_base_camera=camera.tolist(), depth_scale_m=1.,
                alignment_verified=True, transform_verified=True, rectified=True,
                synthetic=True, source='girder_ray_cast', base_frame=FRAME)
    # Keep the full detected crack box for display. The planar task uses the
    # steel-side portion so the adjacent opening cannot corrupt its depth.
    yy, xx = np.where((rgb[y:y+h, x:x+w, 0] < 34))
    while front[y:y+h, x:x+w].mean() < .9:
        patch = front[y:y+h, x:x+w]
        edges = (patch[0].mean(), patch[-1].mean(), patch[:, 0].mean(), patch[:, -1].mean())
        side = int(np.argmin(edges))
        if side < 2:
            y += int(side == 0)
            h -= 1
        else:
            x += int(side == 2)
            w -= 1
        if min(w, h) < 4:
            raise ValueError('孔缘附近无法选出同一板面的成像区域')
    keep = ((xx + target[0] >= x) & (xx + target[0] < x+w)
            & (yy + target[1] >= y) & (yy + target[1] < y+h))
    if keep.sum() < count / 2:
        raise ValueError('板面成像区域未保留足够裂纹像素')
    boxes = {'target': [x, y, w, h], 'plane': plane, 'detected': target}
    task, metrics = compute_target(depth, meta, boxes, settings['imaging'], settings['quality'])
    return task, rgb, depth, boxes, meta, dict(metrics, crack_pixels=count)

OBSERVATION_JOINTS = dict(joint1=0., joint2=.15, joint3=.75, joint4=.65, joint5=0.)


def capture(camera, out, *, draw=False):
    import json
    from pathlib import Path
    from PIL import Image, ImageDraw

    root = Path(__file__).resolve().parents[1]
    settings = json.loads((root/'config/workbench.json').read_text(encoding='utf-8-sig'))
    task, rgb, depth, boxes, meta, metrics = make_task(camera, settings)
    out.mkdir(parents=True, exist_ok=True)
    image = Image.fromarray(rgb)
    image.save(out/'rgb.png')
    np.save(out/'depth_raw.npy', depth.astype(np.float32), allow_pickle=False)
    for name, payload in [('task.json', task), ('capture.json', dict(meta, boxes=boxes, metrics=metrics))]:
        (out/name).write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding='utf-8')
    if draw:
        painter = ImageDraw.Draw(image)
        for name, color in [('detected', '#ff6157'), ('target', '#ffaa48'), ('plane', '#448dff')]:
            x, y, w, h = boxes[name]
            painter.rectangle((x, y, x+w-1, y+h-1), outline=color, width=2)
        image.save(out/'roi.png')
    return task


def install_moveit_scene(bridge):
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject
    from moveit_msgs.srv import ApplyPlanningScene
    from shape_msgs.msg import SolidPrimitive

    req = ApplyPlanningScene.Request()
    req.scene.is_diff = True
    req.scene.robot_state.is_diff = True
    obj = CollisionObject()
    obj.header.frame_id = FRAME
    obj.id = 'inspection_girder'
    obj.operation = CollisionObject.ADD
    for plate in plates():
        shape = SolidPrimitive()
        shape.type = SolidPrimitive.BOX
        shape.dimensions = [float(n) for n in plate.size]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = map(float, plate.center)
        pose.orientation.x = sin(plate.roll / 2)
        pose.orientation.w = cos(plate.roll / 2)
        obj.primitives.append(shape)
        obj.primitive_poses.append(pose)
    old_plate = CollisionObject()
    old_plate.id = 'inspection_demo_plate'
    old_plate.header.frame_id = FRAME
    old_plate.operation = CollisionObject.REMOVE
    req.scene.world.collision_objects = [old_plate, obj]
    if not bridge.call(ApplyPlanningScene, bridge.cfg['scene_service'], req).success:
        raise RuntimeError('MoveIt 拒绝加载钢箱梁碰撞场景')
