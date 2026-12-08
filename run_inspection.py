#!/usr/bin/env python3
"""ROS 2 Humble: camera target -> joint candidates -> MoveIt plan, with audited simulation execution."""
import argparse
import hashlib
import json
import math
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from inspection.core import CameraChain, Task, solve, validate_trajectory

PROGRESS_PATH=None
CANCEL_PATH=None


class CandidatePathRejected(RuntimeError):
    """MoveIt rejected this goal, so a caller may try another safe candidate."""


def check_cancel():
    if CANCEL_PATH is not None and CANCEL_PATH.exists():
        raise InterruptedError('操作已取消；若已提交虚拟轨迹，已请求取消，结果请查看日志。')


def phase(text,**details):
    check_cancel()
    if PROGRESS_PATH is not None:
        save(PROGRESS_PATH,dict(stage=text,time_unix=time.time(),**details))


def save(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix+'.tmp')
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
    tmp.replace(path)


def quaternion(r):
    # Stable rotation-matrix conversion, including rotations close to 180 degrees.
    values, vectors = np.linalg.eigh(np.array([
        [r[0,0]-r[1,1]-r[2,2], r[1,0]+r[0,1], r[2,0]+r[0,2], r[2,1]-r[1,2]],
        [r[1,0]+r[0,1], r[1,1]-r[0,0]-r[2,2], r[2,1]+r[1,2], r[0,2]-r[2,0]],
        [r[2,0]+r[0,2], r[2,1]+r[1,2], r[2,2]-r[0,0]-r[1,1], r[1,0]-r[0,1]],
        [r[2,1]-r[1,2], r[0,2]-r[2,0], r[1,0]-r[0,1], r.trace()]
    ])/3)
    q = vectors[:, np.argmax(values)]
    return q if q[3] >= 0 else -q


def collision_scene_transforms(payload,fixed_model_frames):
    """Keep TF whenever any collision geometry may depend on transforms outside the URDF."""
    transforms=payload['transforms']
    world=payload['world']
    references={obj.get('header',{}).get('frame_id') for obj in world['collision_objects']}
    octomap=world.get('octomap',{})
    if octomap.get('octomap',{}).get('data'):
        references.update((octomap.get('header',{}).get('frame_id'),
                           octomap['octomap'].get('header',{}).get('frame_id')))
    model_relative=not payload['attachments'] and references<=fixed_model_frames
    return ([] if model_relative else transforms),sorted(frame or '<缺失>' for frame in references),model_relative


class Bridge:
    def __init__(self, config):
        import rclpy
        from rclpy.node import Node
        self.rclpy = rclpy
        self.node = Node('inspection_camera_planner')
        self.cfg = config

    def wait(self, future, timeout=25, ignore_cancel=False):
        deadline=time.monotonic()+timeout
        while not future.done() and time.monotonic()<deadline:
            if not ignore_cancel:check_cancel()
            self.rclpy.spin_until_future_complete(self.node,future,timeout_sec=min(.2,max(0.,deadline-time.monotonic())))
        if not future.done():
            raise TimeoutError('ROS request timed out')
        result = future.result()
        if result is None:
            raise RuntimeError('empty ROS response')
        return result

    def call(self, typ, name, req, timeout=25):
        check_cancel()
        client = self.node.create_client(typ, name)
        try:
            if not client.wait_for_service(timeout_sec=min(timeout,5)):
                raise TimeoutError('无法连接 '+name+'。请先启动一套 MoveIt；连接诊断和日志在本次任务目录。')
            try:return self.wait(client.call_async(req), timeout)
            except TimeoutError as error:raise TimeoutError(name+' 等待响应超时；检查规划服务是否正常、是否重复启动。') from error
        finally:
            self.node.destroy_client(client)

    def parameter(self, node, name):
        from rcl_interfaces.srv import GetParameters
        req = GetParameters.Request()
        req.names = [name]
        response = self.call(GetParameters, node+'/get_parameters', req)
        if len(response.values) != 1 or response.values[0].type != 4:
            raise ValueError('missing string parameter: '+node+'/'+name)
        return response.values[0].string_value

    def current(self):
        from sensor_msgs.msg import JointState
        from rclpy.qos import qos_profile_sensor_data
        required = set(self.cfg['joint_names'])
        received = []
        def cb(msg):
            if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
                return
            values = dict(zip(msg.name, msg.position))
            if required <= set(values) and all(math.isfinite(x) for x in values.values()):
                received.append(values)
        sub = self.node.create_subscription(JointState, self.cfg['joint_state_topic'], cb, qos_profile_sensor_data)
        deadline = time.monotonic()+15
        try:
            while not received and time.monotonic() < deadline:
                check_cancel()
                self.rclpy.spin_once(self.node, timeout_sec=.1)
            if not received:
                raise TimeoutError('未收到完整的新关节状态。仿真控制器或状态发布器可能未激活，请按 docs/simulation.md 检查规划环境；本次未执行运动。')
            return {k: float(v) for k, v in received[-1].items()}
        finally:
            self.node.destroy_subscription(sub)

    @staticmethod
    def state(values):
        from moveit_msgs.msg import RobotState
        s = RobotState()
        s.is_diff = True
        s.joint_state.name = list(values)
        s.joint_state.position = [float(x) for x in values.values()]
        return s

    def assert_mock(self, urdf):
        from controller_manager_msgs.srv import ListHardwareComponents
        root = ET.fromstring(urdf)
        plugins = [p.text.strip() for p in root.findall('ros2_control/hardware/plugin')]
        if not plugins or any(p != 'mock_components/GenericSystem' for p in plugins):
            raise RuntimeError('simulation execution requires URDF mock_components/GenericSystem')
        # Parameter names alone are insufficient: verify the live controller manager too.
        response = self.call(ListHardwareComponents, '/controller_manager/list_hardware_components', ListHardwareComponents.Request())
        from rosidl_runtime_py.convert import message_to_ordereddict
        actual = message_to_ordereddict(response)
        components = actual.get('component', [])
        if not components or any(c.get('class_type', c.get('plugin_name')) != 'mock_components/GenericSystem' or c.get('state', {}).get('id') != 3 for c in components):
            raise RuntimeError('live hardware is not exclusively active mock hardware: '+str(actual))
        return actual

    def fk_check(self, chain, values):
        from moveit_msgs.srv import GetPositionFK
        req = GetPositionFK.Request()
        req.header.frame_id = chain.base
        req.fk_link_names = [chain.camera]
        req.robot_state = self.state(values)
        res = self.call(GetPositionFK, self.cfg['fk_service'], req)
        if res.error_code.val != 1 or len(res.pose_stamped) != 1:
            raise RuntimeError('MoveIt camera FK failed')
        pose = res.pose_stamped[0]
        if pose.header.frame_id != chain.base:
            raise ValueError('FK response frame mismatch')
        p, q = pose.pose.position, pose.pose.orientation
        q = np.array([q.x, q.y, q.z, q.w])
        if not np.isfinite(q).all() or abs(np.linalg.norm(q)-1) > 1e-3:
            raise ValueError('invalid MoveIt FK quaternion')
        x, y, z, w = q
        t = np.eye(4)
        t[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                      [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                      [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
        t[:3, 3] = [p.x, p.y, p.z]
        error = float(np.max(np.abs(t-chain.fk(values))))
        if not math.isfinite(error) or error > 1e-5:
            raise RuntimeError('local FK differs from MoveIt FK: '+str(error))
        return t, error

    def valid(self, values):
        from moveit_msgs.srv import GetStateValidity
        req = GetStateValidity.Request()
        req.robot_state = self.state(values)
        req.group_name = ''  # whole robot, not just arm links
        res = self.call(GetStateValidity, self.cfg['validity_service'], req)
        self.last_validity_contacts = [(c.contact_body_1,c.contact_body_2) for c in res.contacts]
        if not res.valid:
            self.node.get_logger().warning('Collision/constraint invalid: '+str(self.last_validity_contacts))
        return res.valid

    def scene_signature(self):
        from moveit_msgs.srv import GetPlanningScene
        from moveit_msgs.msg import PlanningSceneComponents as C
        from rosidl_runtime_py.convert import message_to_ordereddict
        req = GetPlanningScene.Request()
        req.components.components = C.WORLD_OBJECT_GEOMETRY | C.OCTOMAP | C.ALLOWED_COLLISION_MATRIX | C.ROBOT_STATE_ATTACHED_OBJECTS | C.TRANSFORMS
        scene = message_to_ordereddict(self.call(GetPlanningScene, '/get_planning_scene', req).scene)
        # Ignore live joint values/timestamps, but include geometry, attachments, transforms and collision rules.
        payload = {'world':scene['world'], 'acm':scene['allowed_collision_matrix'],
                   'attachments':scene['robot_state']['attached_collision_objects'],
                   'transforms':scene['fixed_frame_transforms']}
        def strip_stamps(value):
            if isinstance(value, dict):
                return {k:strip_stamps(v) for k,v in value.items() if k != 'stamp'}
            if isinstance(value, list):
                return [strip_stamps(v) for v in value]
            return value
        payload=strip_stamps(payload)
        for key in ('transforms','attachments'):
            payload[key].sort(key=lambda item:json.dumps(item,sort_keys=True))
        payload['world']['collision_objects'].sort(key=lambda item:item['id'])
        self.scene_transform_info={}
        fixed_frames=getattr(self,'collision_fixed_frames',None)
        if fixed_frames:
            raw_transforms=payload['transforms']
            payload['transforms'],frames,model_relative=collision_scene_transforms(payload,fixed_frames)
            self.scene_transform_info={'geometry_frames':frames,'model_relative':model_relative,
                                       'reported_transforms':raw_transforms}
        self.scene_component_hashes={key:hashlib.sha256(json.dumps(value,sort_keys=True).encode()).hexdigest()
                                     for key,value in payload.items()}
        return hashlib.sha256(json.dumps(payload,sort_keys=True).encode()).hexdigest()

    def add_plate(self, task):
        from moveit_msgs.srv import ApplyPlanningScene
        from moveit_msgs.msg import CollisionObject
        from shape_msgs.msg import SolidPrimitive
        from geometry_msgs.msg import Pose
        u = task.corners[1]-task.corners[0]
        u /= np.linalg.norm(u)
        v = np.cross(task.normal, u)
        r = np.column_stack([u, v, task.normal])
        obj = CollisionObject()
        obj.id = 'inspection_demo_plate'
        obj.header.frame_id = task.frame
        obj.operation = CollisionObject.ADD
        shape = SolidPrimitive()
        shape.type = SolidPrimitive.BOX
        shape.dimensions = [.14, .10, .006]
        pose = Pose()
        # Point is on the front surface; plate extends away from camera.
        center = task.point-.003*task.normal
        pose.position.x, pose.position.y, pose.position.z = center.tolist()
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = quaternion(r).tolist()
        obj.primitives, obj.primitive_poses = [shape], [pose]
        req = ApplyPlanningScene.Request()
        req.scene.is_diff = True
        req.scene.robot_state.is_diff = True
        req.scene.world.collision_objects = [obj]
        if not self.call(ApplyPlanningScene, self.cfg['scene_service'], req).success:
            raise RuntimeError('failed to apply simulation plate')

    def prepare_tank_mount(self, xml, out):
        """Vendor tank fixed mount is missing from the mecanum-origin SRDF ACM.

        Only this exact adjacent, fixed, chassis pair is eligible. Never disable
        camera, arm, world-object or arbitrary pairs to obtain a successful plan.
        """
        from moveit_msgs.srv import GetPlanningScene, ApplyPlanningScene
        from moveit_msgs.msg import PlanningSceneComponents, AllowedCollisionEntry
        root = ET.fromstring(xml)
        if root.find("link[@name='wheel_link']") is None:
            return
        joint = next((j for j in root.findall('joint') if j.find('child').get('link') == 'wheel_link'), None)
        if joint is None or joint.get('type') != 'fixed' or joint.find('parent').get('link') != 'base_link':
            raise ValueError('tank mount differs from audited fixed joint; manual review required')
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        acm = self.call(GetPlanningScene, '/get_planning_scene', req).scene.allowed_collision_matrix
        before = None
        from rosidl_runtime_py.convert import message_to_ordereddict
        original = message_to_ordereddict(acm)
        # Preserve every pre-existing entry and default-entry rule.
        for name in ('wheel_link', 'base_link'):
            if name not in acm.entry_names:
                size = len(acm.entry_names)
                for row in acm.entry_values:
                    row.enabled.append(False)
                row = AllowedCollisionEntry()
                row.enabled = [False]*(size+1)
                acm.entry_values.append(row)
                acm.entry_names.append(name)
        a, b = [acm.entry_names.index(n) for n in ('wheel_link','base_link')]
        before = bool(acm.entry_values[a].enabled[b])
        acm.entry_values[a].enabled[b] = True
        acm.entry_values[b].enabled[a] = True
        apply = ApplyPlanningScene.Request()
        apply.scene.is_diff = True
        apply.scene.robot_state.is_diff = True
        apply.scene.allowed_collision_matrix = acm
        if not self.call(ApplyPlanningScene, self.cfg['scene_service'], apply).success:
            raise RuntimeError('failed to apply tank fixed-mount ACM correction')
        save(out/'scene_patch.json', {'pair':['wheel_link','base_link'], 'previous_allowed':before,
             'reason':'direct fixed chassis mounting contact, vendor tank SRDF omission',
             'original_acm':original, 'scope':'simulation scene only; manufacturer files unchanged'})

    def markers(self, task, camera_t):
        from visualization_msgs.msg import Marker, MarkerArray
        from geometry_msgs.msg import Point
        from rclpy.qos import QoSProfile, DurabilityPolicy
        pub = self.node.create_publisher(MarkerArray, '/inspection/markers', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        arr = MarkerArray()
        for idx, (label, a, b, color) in enumerate([
            ('target', task.point, task.point+.06*task.normal, [1., .2, .2]),
            ('camera_to_target', camera_t[:3, 3], task.point, [.2, 1., .2])]):
            marker = Marker()
            marker.header.frame_id = task.frame
            marker.ns, marker.id = label, idx
            marker.type, marker.action = Marker.ARROW, Marker.ADD
            marker.pose.orientation.w = 1.
            marker.scale.x, marker.scale.y, marker.scale.z = .003, .007, .012
            marker.color.r, marker.color.g, marker.color.b = color
            marker.color.a = 1.
            marker.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in (a, b)]
            arr.markers.append(marker)
        return pub, arr

    def plan(self, chain, start, goal):
        from moveit_msgs.srv import GetMotionPlan
        from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
        req = GetMotionPlan.Request()
        r = req.motion_plan_request
        r.group_name = self.cfg['group']
        r.pipeline_id = 'ompl'
        r.start_state = self.state(start)
        r.allowed_planning_time = 5.
        r.num_planning_attempts = 3
        r.max_velocity_scaling_factor = .1
        r.max_acceleration_scaling_factor = .1
        constraint = Constraints()
        for name, value in goal.items():
            jc = JointConstraint()
            jc.joint_name, jc.position = name, float(value)
            jc.tolerance_above = jc.tolerance_below = .002
            jc.weight = 1.
            constraint.joint_constraints.append(jc)
        r.goal_constraints = [constraint]
        res = self.call(GetMotionPlan, self.cfg['plan_service'], req).motion_plan_response
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            code=res.error_code.val
            descriptions={
                'START_STATE_IN_COLLISION':'MoveIt 判定起点有碰撞。检查车身、台沿和附近障碍，重新采图后再规划。',
                'GOAL_IN_COLLISION':'MoveIt 判定目标姿态有碰撞。调整初始观察位置或拍摄要求后重采。',
                'TIMED_OUT':'MoveIt 未在限时内找到路径。检查现场间隙，调整初始观察位置后重采。',
                'ROBOT_STATE_STALE':'机器人状态已过期。等待新鲜实测反馈后重新采图。',
                'FRAME_TRANSFORM_FAILURE':'MoveIt 无法取得所需坐标变换。请查看反馈和规划日志。',
                'INVALID_GROUP_NAME':'MoveIt 未识别当前机械臂规划组。请保存本轮结果包。',
            }
            message=next((text for name,text in descriptions.items() if getattr(MoveItErrorCodes,name,None)==code),
                         'MoveIt 未返回可用路径。请保存本轮结果包，查看规划日志。')
            retryable={'GOAL_IN_COLLISION','PLANNING_FAILED','TIMED_OUT','NO_IK_SOLUTION'}
            kind=CandidatePathRejected if any(getattr(MoveItErrorCodes,key,None)==code for key in retryable) else RuntimeError
            raise kind(f'{message}（MoveIt 状态码 {code}）')
        jt = res.trajectory.joint_trajectory
        if res.trajectory.multi_dof_joint_trajectory.points:
            raise ValueError('fixed-base program rejects multi-DOF trajectories')
        validate_trajectory(list(jt.joint_names), [list(p.positions) for p in jt.points],
                            [p.time_from_start.sec+1e-9*p.time_from_start.nanosec for p in jt.points],
                            start, goal, chain.limits)
        # Additional sampled state check. MoveIt remains responsible for path collision checking;
        # finite sampling alone is not a continuous collision proof.
        prev = np.array([start[n] for n in jt.joint_names])
        samples = 0
        for point in jt.points:
            end = np.array(point.positions)
            steps = max(1, int(np.ceil(np.max(np.abs(end-prev))/.03)))
            for alpha in np.linspace(0, 1, steps+1)[1:]:
                values = dict(start)
                values.update(zip(jt.joint_names, prev+alpha*(end-prev)))
                if not self.valid(values):
                    raise CandidatePathRejected('MoveIt 返回的轨迹在复核时存在无效状态；已拒绝该候选路径。')
                samples += 1
            prev = end
        return res, samples

    def preview(self, response, marker_data, seconds):
        from moveit_msgs.msg import DisplayTrajectory
        from rclpy.qos import QoSProfile, DurabilityPolicy
        pub = self.node.create_publisher(DisplayTrajectory, '/display_planned_path', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        msg = DisplayTrajectory()
        msg.trajectory_start = response.trajectory_start
        msg.trajectory = [response.trajectory]
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            check_cancel()
            pub.publish(msg)
            marker_data[0].publish(marker_data[1])
            self.rclpy.spin_once(self.node, timeout_sec=.2)

    def execute_sim(self, urdf, response, start, goal, scene_signature):
        from rclpy.action import ActionClient
        from moveit_msgs.action import ExecuteTrajectory
        self.assert_mock(urdf)
        if self.scene_signature() != scene_signature:
            raise RuntimeError('planning scene changed during preview; replan')
        fresh = self.current()
        if max(abs(fresh[n]-start[n]) for n in start if n in fresh) > .01 or set(start)-set(fresh):
            raise RuntimeError('state changed during planning; replan')
        client = ActionClient(self.node, ExecuteTrajectory, self.cfg['execute_action'])
        if not client.wait_for_server(timeout_sec=15):
            raise TimeoutError('execution action unavailable')
        req = ExecuteTrajectory.Goal()
        req.trajectory = response.trajectory
        # Humble's installed action has only trajectory; newer releases add controller_names.
        # Let MoveIt select the configured controller from the trajectory joint names.
        check_cancel()
        handle = self.wait(client.send_goal_async(req),ignore_cancel=True)
        if not handle.accepted:
            raise RuntimeError('execution goal rejected')
        last = response.trajectory.joint_trajectory.points[-1].time_from_start
        try:
            result = self.wait(handle.get_result_async(), last.sec+last.nanosec*1e-9+20)
        except BaseException:
            self.wait(handle.cancel_goal_async(), 5, ignore_cancel=True)
            raise
        if result.status != 4 or result.result.error_code.val != 1:
            raise RuntimeError('execution failed')
        final = self.current()
        if max(abs(final[n]-goal[n]) for n in goal) > .01:
            raise RuntimeError('mock final state does not match goal')
        return final


def make_demo(chain, state):
    reference = dict(state)
    for name, delta in [('joint1', .12), ('joint2', -.06), ('joint4', .08)]:
        lo, hi = chain.limits[name]
        reference[name] = float(np.clip(reference[name]+delta, lo+.01, hi-.01))
    t = chain.fk(reference)
    point = t[:3, 3]+.22*t[:3, 2]
    corners = [point+a*t[:3, 0]+b*t[:3, 1] for a, b in [(-.025,-.02),(.025,-.02),(.025,.02),(-.025,.02)]]
    return {'schema':'inspection-target-v1', 'frame_id':chain.base,
            'point_m':point.tolist(), 'normal_toward_camera':(-t[:3, 2]).tolist(), 'corners_m':[p.tolist() for p in corners],
            'intrinsics':{'K':[[500.,0.,320.],[0.,500.,240.],[0.,0.,1.]], 'width':640, 'height':480, 'rectified':True, 'source':'synthetic_demo_only'},
            'imaging':{'distance_m':.22,'distance_tolerance_m':.008,'aim_tolerance_deg':3.,'incidence_tolerance_deg':8.,'min_margin_px':15.},
            'source':'constructed_from_known_FK_for_integration_test_not_real_crack', 'reference_joints':reference}


def main():
    global PROGRESS_PATH,CANCEL_PATH
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default='config/simulation.json')
    parser.add_argument('--task')
    target_mode = parser.add_mutually_exclusive_group()
    target_mode.add_argument('--make-demo-task', action='store_true')
    target_mode.add_argument('--girder-observe', action='store_true')
    target_mode.add_argument('--girder', action='store_true')
    parser.add_argument('--inspect', action='store_true')
    parser.add_argument('--prepare-synthetic', action='store_true')
    parser.add_argument('--execute-sim', action='store_true')
    parser.add_argument('--preview-seconds', type=float, default=6.)
    parser.add_argument('--out', default='runs/latest')
    args = parser.parse_args()
    if (args.girder or args.girder_observe) and (args.task or args.inspect or args.prepare_synthetic):
        parser.error('钢箱梁入口需要单独运行')
    if not math.isfinite(args.preview_seconds) or not 0 <= args.preview_seconds <= 300:
        raise ValueError('preview-seconds must be 0..300')
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    result_path = out/'result.json'
    PROGRESS_PATH=out/'progress.json';CANCEL_PATH=out/'cancel.request'
    save(result_path, {'status':'started_not_completed'})
    import rclpy
    rclpy.init()
    bridge = None
    try:
        from inspection.runtime_health import ensure_single_planner,simulation_processes
        phase('检查后台实例与连接')
        save(out/'diagnostics.json',simulation_processes())
        ensure_single_planner()
        cfg = json.loads(Path(args.config).read_text(encoding='utf-8-sig'))
        bridge = Bridge(cfg)
        phase('读取机器人模型与规划服务')
        xml = bridge.parameter('/robot_state_publisher', 'robot_description')
        srdf = bridge.parameter('/move_group', 'robot_description_semantic')
        (out/'runtime_robot.urdf').write_text(xml, encoding='utf-8')
        (out/'runtime_robot.srdf').write_text(srdf, encoding='utf-8')
        group = ET.fromstring(srdf).find(f"group[@name='{cfg['group']}']")
        urdf_joints = {j.get('name'): j for j in ET.fromstring(xml).findall('joint')}
        active = set() if group is None else {j.get('name') for j in group.findall('joint')
                if j.get('name') in urdf_joints and urdf_joints[j.get('name')].get('type') != 'fixed'
                and urdf_joints[j.get('name')].find('mimic') is None}
        if group is None or active != set(cfg['joint_names']):
            raise ValueError('runtime SRDF arm joints differ from config')
        chain = CameraChain(xml, cfg['base_frame'], cfg['camera_frame'])
        if not set(chain.names) <= set(cfg['joint_names']):
            raise ValueError('camera chain includes unplanned joints')
        phase('读取当前关节状态')
        start = bridge.current()
        chain.check_state(start, cfg['joint_names'])
        _, fk_error = bridge.fk_check(chain, start)
        model_hash = hashlib.sha256(xml.encode()).hexdigest()
        report = {'status':'inspected', 'model_sha256':model_hash, 'base_frame':chain.base,
                  'camera_frame':chain.camera, 'camera_joints':chain.names, 'start':start,
                  'local_vs_moveit_fk_max_error':fk_error, 'mode':cfg['mode']}
        if cfg['mode'] == 'simulation':
            report['hardware'] = bridge.assert_mock(xml)
            if not args.inspect:
                bridge.prepare_tank_mount(xml, out)
        elif cfg['mode'] != 'real_plan_only' or args.execute_sim:
            raise ValueError('unsupported mode; real execution not implemented or validated')
        save(out/'inspection.json', report)
        if args.inspect:
            save(result_path, report)
            print(json.dumps(report, indent=2))
            return
        if args.girder or args.girder_observe:
            from inspection.girder_scene import install_moveit_scene, capture, OBSERVATION_JOINTS
            if cfg['mode'] != 'simulation':
                raise ValueError('钢箱梁入口仅使用 mock 仿真')
            install_moveit_scene(bridge)
            if not bridge.valid(start):
                raise ValueError('箱梁场景中的起始姿态有碰撞；请查看 RViz 中的碰撞位置')
            if args.girder_observe:
                goal = dict(OBSERVATION_JOINTS)
                chain.check_state(goal, cfg['joint_names'])
                scene = bridge.scene_signature()
                response, count = bridge.plan(chain, start, goal)
                data = capture(chain.fk(goal), out, draw=True)
                bridge.preview(response, bridge.markers(Task.parse(data), chain.fk(goal)), args.preview_seconds)
                report.update(status='girder_observation_planned', sampled_validity_checks=count)
                if args.execute_sim:
                    measured = bridge.execute_sim(xml, response, start, goal, scene)
                    capture(chain.fk(measured), out, draw=True)
                    report.update(status='girder_observation_executed', final_mock_joints=measured)
                save(result_path, report)
                return
            task_data = capture(chain.fk(start), out/'before', draw=True)
        if args.prepare_synthetic:
            if cfg['mode']!='simulation':raise ValueError('synthetic data requires mock hardware')
            from inspection.synthetic_scene import generate_bundle
            virtual_capture=dict(start)
            virtual_capture.update(joint1=-.25,joint2=.15,joint3=.75,joint4=.65,joint5=0.)
            chain.check_state(virtual_capture,cfg['joint_names'])
            data=make_demo(chain,virtual_capture)
            generate_bundle(out/'bundle',data,chain.fk(virtual_capture))
            bridge.add_plate(Task.parse(data))
            save(result_path,dict(status='synthetic_bundle_ready',bundle=str(out/'bundle'),start=start,virtual_capture_state=virtual_capture,note='synthetic camera pose is a known virtual pose, not current real sensor data'))
            return
        if args.girder:
            pass
        elif args.make_demo_task:
            if cfg['mode'] != 'simulation':
                raise ValueError('synthetic task restricted to mock simulation')
            task_data = make_demo(chain, start)
            save(out/'demo_task.json', task_data)
        elif args.task:
            task_data = json.loads(Path(args.task).read_text(encoding='utf-8-sig'))
        else:
            raise ValueError('provide --task or --make-demo-task')
        task = Task.parse(task_data)
        save(out/'task.json', task_data)
        if task.frame != chain.base:
            raise ValueError('transform target into configured base_frame first')
        if cfg['mode'] == 'simulation' and args.make_demo_task:
            bridge.add_plate(task)
        if not bridge.valid(start):
            raise RuntimeError('current state collides; do not plan from invalid start')
        current_metrics=task.metrics(chain.fk(start))
        if current_metrics['accepted']:
            report.update(status='already_at_target',endpoint_metrics=current_metrics,motion_skipped=True,
                          execution_requested=args.execute_sim,note='Current model pose already satisfies imaging constraints; no trajectory or motion requested.')
            save(result_path,report)
            print(json.dumps({'status':'already_at_target','endpoint_metrics':current_metrics},indent=2))
            return
        solver_cfg = cfg
        if args.girder:
            solver_cfg = json.loads(Path('config/real_planning.json').read_text(encoding='utf-8-sig'))
        candidates = solve(chain, start, task, starts=solver_cfg.get('search_starts',24),progress=lambda i,total:phase('搜索可行拍摄姿态',completed=i,total=total))
        save(out/'candidates.json', {'candidates':candidates, 'collision_checked':False})
        if not candidates:
            raise RuntimeError('no imaging-feasible candidate found; this does not prove global infeasibility')
        fresh = bridge.current()
        if set(start)-set(fresh) or max(abs(fresh[n]-start[n]) for n in start) > .01:
            raise RuntimeError('robot state changed during candidate search; replan')
        scene_signature = bridge.scene_signature()
        failures = []
        for index, candidate in enumerate(candidates):
            phase('碰撞检查与路径规划',candidate=index+1,total=len(candidates))
            goal = {n:candidate['joints'][n] for n in cfg['joint_names']}
            full_goal = dict(start)
            full_goal.update(goal)
            if not bridge.valid(full_goal):
                failures.append({'candidate':index,'reason':'goal collision'})
                continue
            try:
                response, count = bridge.plan(chain, start, goal)
                final = dict(start)
                jt = response.trajectory.joint_trajectory
                final.update(zip(jt.joint_names, jt.points[-1].positions))
                t, fk_error = bridge.fk_check(chain, final)
                metrics = task.metrics(t)
                if not metrics['accepted']:
                    raise ValueError('planned endpoint fails original imaging constraints')
                if args.girder:
                    capture(t, out/'preview', draw=True)
                if bridge.scene_signature() != scene_signature:
                    raise RuntimeError('planning scene changed during planning; replan')
                from rosidl_runtime_py.convert import message_to_ordereddict
                report.update(status='planned_not_executed', task=task_data, endpoint_metrics=metrics,
                              selected_candidate=index, goal=goal, trajectory=message_to_ordereddict(response.trajectory),
                              sampled_validity_checks=count, rejected_candidates=failures,
                              endpoint_fk_crosscheck_error=fk_error,
                              scene_signature=scene_signature,
                              visibility_checked=False, note='no image-quality or visibility proof; collision model and ACM must match real assembly')
                save(result_path, report)
                phase('轨迹预览（不执行）',duration_s=args.preview_seconds)
                bridge.preview(response, bridge.markers(task, t), args.preview_seconds)
                if args.execute_sim:
                    phase('虚拟执行与到位核对')
                    if cfg['mode'] != 'simulation':
                        raise ValueError('real execution is unavailable')
                    measured = bridge.execute_sim(xml, response, start, goal, scene_signature)
                    actual_t, _ = bridge.fk_check(chain, measured)
                    actual_metrics = task.metrics(actual_t)
                    if not actual_metrics['accepted']:
                        raise RuntimeError('mock executed endpoint fails imaging constraints')
                    if args.girder:
                        capture(chain.fk(measured), out/'after', draw=True)
                    report.update(status='simulation_executed_verified', final_mock_joints=measured,
                                  final_mock_metrics=actual_metrics)
                    save(result_path, report)
                print(json.dumps({k:report[k] for k in ['status','camera_joints','endpoint_metrics','sampled_validity_checks']}, indent=2))
                return
            except (ValueError, RuntimeError) as error:
                # Once a plan is accepted/published, execution errors must not trigger another candidate motion.
                if report['status'] != 'inspected':
                    raise
                failures.append({'candidate':index,'reason':str(error)})
        raise RuntimeError('all candidate paths rejected: '+json.dumps(failures))
    except BaseException as error:
        save(result_path, {'status':'failed', 'error':str(error), 'exception':type(error).__name__})
        raise
    finally:
        if result_path.exists():
            try:
                last=json.loads(result_path.read_text(encoding='utf8'))
                save(out/'progress.json',{'stage':'任务结束','status':last.get('status'),'time_unix':time.time()})
            except Exception:pass
        if bridge is not None:
            bridge.node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
