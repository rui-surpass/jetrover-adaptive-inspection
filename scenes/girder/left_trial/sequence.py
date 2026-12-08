"""Run the documented left-bay scene against an isolated MoveIt mock stack."""
import json
from array import array
import os
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT))
import sensor
from alignment import accepts_retake, normal_feasibility, station_candidates
from inspection.core import CameraChain, Task
from inspection.ik_methods import METHODS
from ik_cases import CASES, shift_geometry, trial_pose

# No ROS connection outside the isolated VM-local domain.
if os.environ.get('ROS_DOMAIN_ID') != '76' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
    raise SystemExit('Use run_vm.sh with ROS_DOMAIN_ID=76 and ROS_LOCALHOST_ONLY=1.')

import rclpy
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import Point, Pose, TransformStamped
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import Mesh, MeshTriangle
from tf2_ros import TransformBroadcaster
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image as RosImage
from visualization_msgs.msg import Marker, MarkerArray
from PIL import Image
import run_inspection as legacy


def wait_for_controllers(bridge):
    required={'arm_controller','joint_state_broadcaster'}
    deadline=time.monotonic()+75.
    states={}
    print('Waiting for mock arm and joint states via ROS service')
    while time.monotonic()<deadline:
        try:
            reply=bridge.call(ListControllers,'/controller_manager/list_controllers',
                              ListControllers.Request(),timeout=5)
            states={controller.name:controller.state for controller in reply.controller}
            if all(states.get(name)=='active' for name in required):
                print('Mock arm and joint states are active')
                return
        except TimeoutError:
            pass
        time.sleep(1.)
    raise TimeoutError(f'Mock controller readiness timed out: {states}')


def send_transform(bridge,broadcaster,x,foot_height):
    msg=TransformStamped()
    msg.header.stamp=bridge.node.get_clock().now().to_msg()
    msg.header.frame_id='world'
    msg.child_frame_id='base_footprint'
    msg.transform.translation.x=float(x)
    msg.transform.translation.z=-foot_height
    msg.transform.rotation.w=1.
    broadcaster.sendTransform(msg)


def install_mesh(bridge,model):
    verts, indices=np.unique(model['steel'].reshape(-1,3),axis=0,return_inverse=True)
    mesh=Mesh()
    mesh.vertices=[Point(x=float(x),y=float(y),z=float(z)) for x,y,z in verts]
    mesh.triangles=[MeshTriangle(vertex_indices=list(map(int,t))) for t in indices.reshape(-1,3)]
    pose=Pose()
    pose.orientation.w=1.
    obj=CollisionObject()
    obj.header.frame_id='base_link'
    obj.id='original_left_girder'
    obj.operation=CollisionObject.ADD
    obj.meshes=[mesh]
    obj.mesh_poses=[pose]
    request=ApplyPlanningScene.Request()
    request.scene.is_diff=True
    request.scene.robot_state.is_diff=True
    request.scene.world.collision_objects=[obj]
    if not bridge.call(ApplyPlanningScene,bridge.cfg['scene_service'],request).success:
        raise RuntimeError('MoveIt rejected the original steel mesh')


def display_steel(bridge,model):
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,
                   reliability=ReliabilityPolicy.RELIABLE)
    publisher=bridge.node.create_publisher(MarkerArray,'/left_girder/visuals',qos)
    markers=[]
    for key,color in [('steel',(.34,.55,.73,.32)),('crack',(1.,.25,.11,1.))]:
        triangles=model[key]
        for begin in range(0,len(triangles),5000):
            marker=Marker()
            marker.header.frame_id='base_link'
            marker.ns=f'left_girder_{key}'
            marker.id=begin//5000
            marker.type=Marker.TRIANGLE_LIST
            marker.action=Marker.ADD
            marker.pose.orientation.w=1.
            marker.scale.x=marker.scale.y=marker.scale.z=1.
            marker.color.r,marker.color.g,marker.color.b,marker.color.a=color
            marker.points=[Point(x=float(x),y=float(y),z=float(z))
                           for x,y,z in triangles[begin:begin+5000].reshape(-1,3)]
            markers.append(marker)
    publisher.publish(MarkerArray(markers=markers))
    return publisher


def publish_camera(bridge,publisher,rgb):
    msg=RosImage()
    msg.header.stamp=bridge.node.get_clock().now().to_msg()
    msg.header.frame_id=bridge.cfg['camera_frame']
    msg.height,msg.width=rgb.shape[:2]
    msg.encoding='rgb8'
    msg.step=msg.width*3
    msg.data=array('B',rgb.tobytes())
    publisher.publish(msg)


def scan_from_park(bridge,chain,xml,model,cfg,start,out,events,observation_override=None):
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,
                   reliability=ReliabilityPolicy.RELIABLE)
    camera=bridge.node.create_publisher(RosImage,'/left_girder/rgb',qos)
    search_dir=out/'search'
    search_dir.mkdir()

    def sample(label,joints):
        rgb,_=sensor.image_from_pose(model,chain.fk(joints))
        Image.fromarray(rgb).save(search_dir/f'{label}.png')
        publish_camera(bridge,camera,rgb)
        dark=(rgb[:,:,0]<36)&(rgb[:,:,1]<29)&(rgb[:,:,2]<24)
        y,x=np.where(dark)
        width=rgb.shape[1]
        height=rgb.shape[0]
        in_view=bool(len(x)>=26 and np.ptp(x)>=8 and min(x.min(),y.min(),
                     width-1-x.max(),height-1-y.max())>=15)
        offset=float(np.hypot(x.mean()-width/2,y.mean()-height/2)) if len(x) else None
        events.append(dict(stage='search_frame',label=label,crack_pixels=int(len(x)),
                           in_view=in_view,pixel_off_center=offset,joints=joints))
        print(f'Camera {label}: {len(x)} crack pixels; usable in frame: {bool(in_view)}')
        return in_view and offset is not None and offset>=70

    sample('00_parked',start)
    hold=time.monotonic()+2.
    while time.monotonic()<hold:
        rclpy.spin_once(bridge.node,timeout_sec=.10)
    errors=[]
    observations=[]
    if observation_override is not None:
        observations.append(observation_override)
    else:
        for offset in cfg.get('scan_offsets_rad',(1.20,.97,.82,.70,.50)):
            observation=dict(cfg['park_scan_rad'])
            observation['joint1']+=offset
            observation['joint4']+=cfg.get('scan_wrist_offset_rad',.04)
            observations.append(observation)
    for i,observation in enumerate(observations,1):
        signature=bridge.scene_signature()
        try:
            response,count=bridge.plan(chain,start,observation)
        except (ValueError,RuntimeError) as exc:
            errors.append(str(exc))
            continue
        start=bridge.execute_sim(xml,response,start,observation,signature)
        events.append(dict(stage='turn_to_observe',status='mock_endpoint_read',
                           collision_samples=count,joints=start))
        if sample(f'{i:02}_scan',start):
            return start,camera
    raise RuntimeError(f'Scan did not bring an off-center crack fully into view: {errors}')

def run(bridge,out,events, *, manual, require_normal, station, method="dls", case=None):
    asset=Path(os.environ['LEFT_TRIAL_INPUTS'])
    suffix='_low' if station=='low' else ''
    with np.load(asset/f'geometry{suffix}.npz',allow_pickle=False) as archive:
        model={name:archive[name] for name in ('steel','crack','check_camera')}
    cfg=json.loads((asset/f'scene{suffix}.json').read_text(encoding='utf-8-sig'))
    distance_target=cfg.get('working_distance_m',.49)
    search_distances=cfg.get('adaptive_distances_m',[distance_target,.46,.53])
    print(f'Inspection station: {station}')
    wait_for_controllers(bridge)
    xml=bridge.parameter('/robot_state_publisher','robot_description')
    bridge.assert_mock(xml)
    chain=CameraChain(xml,'base_link','depth_cam_frame')
    expected=np.asarray(model['check_camera'])
    if not np.allclose(chain.fk(cfg.get('reference_scan_rad',cfg['park_scan_rad'])),expected,atol=.002):
        raise RuntimeError('Live model differs from the verified 0.9-scale scene camera')
    retreat=float(cfg.get('park_retreat_m',0.))
    extra_retreat,observation=trial_pose(cfg,station,case) if case else (0.,None)
    retreat+=extra_retreat
    shift_geometry(model,retreat)
    drive_start=float(cfg['start_offset_base_m'][0])+extra_retreat
    if retreat:
        print(f'Parking point is {retreat*1000:.0f} mm earlier than the mesh reference')
    foot=ET.fromstring(xml).find("./joint[@name='base_joint']/origin")
    foot_height=float(foot.get('xyz').split()[2])
    broadcaster=TransformBroadcaster(bridge.node)
    park=[0.]
    def broadcast():
        send_transform(bridge,broadcaster,park[0],foot_height)
    bridge.node.create_timer(.05,broadcast)
    start=bridge.current()
    if not bridge.valid(start):
        bridge.prepare_tank_mount(xml,out)
    for x in np.linspace(drive_start,0.,cfg['drive_checks']):
        park[0]=float(x)
        broadcast()
        rclpy.spin_once(bridge.node,timeout_sec=.05)
        time.sleep(.07)
    events.append(dict(stage='drive_park',status='kinematic_tf_replay',
                       translation_m=abs(drive_start),
                       park_retreat_m=retreat,
                       support_evidence='verified offline original mesh',dynamic_traction=False))
    for _ in range(5):
        rclpy.spin_once(bridge.node,timeout_sec=.05)
    print('Parked. Loading original steel-girder collision geometry')
    install_mesh(bridge,model)
    visualization=display_steel(bridge,model)
    print('Original steel-girder collision geometry loaded')
    if not bridge.valid(start):
        raise RuntimeError('Initial folded arm in collision at park pose')
    start,camera_pub=scan_from_park(bridge,chain,xml,model,cfg,start,out,events,observation_override=observation)
    selector=None
    if manual:
        from select_roi import select
        print('Waiting for the red crack box and the blue steel-plane box')
        def selector(image,evaluate,suggest):
            return select(image,evaluate,suggest,lambda:rclpy.spin_once(bridge.node,timeout_sec=0.))
    if observation and max(abs(start[name]-observation[name]) for name in observation)>.004:
        raise RuntimeError('Mock observation deviates from the benchmark start pose')
    input_pose=chain.fk(observation if observation is not None else start)
    data=sensor.capture(model,input_pose,out/'before',desired_distance=distance_target,
                        select_boxes=selector,alignment=True)
    fresh=bridge.current()
    if any(name not in fresh or abs(fresh[name]-start[name])>.01 for name in start):
        raise RuntimeError('框选时关节状态发生变化，请重新运行并框选新画面。')
    start=fresh
    task=Task.parse(data)
    before=task.metrics(chain.fk(start))
    events.append(dict(stage='crack_detect_and_depth',status='pass',metrics=before,
                       selection_mode='manual' if manual else 'automatic',joints=start))
    feasibility=normal_feasibility(chain,task)
    events.append(dict(stage='normal_feasibility',**feasibility))
    if require_normal and feasibility['proved_unreachable']:
        raise ValueError('当前停车位的机械臂够不到 10° 内的正视拍摄位置。请调整车位或降低目标高度。')
    normal_limit=10. if require_normal else None
    real_cfg=json.loads((ROOT/'config/real_planning.json').read_text(encoding='utf-8-sig'))
    signature=bridge.scene_signature()
    errors=[]
    joint_limit=cfg.get('max_adaptive_joint_delta_rad',float('inf'))
    for distance in search_distances:
        started=time.perf_counter()
        candidates=station_candidates(chain,start,data,task,distance,cfg,
                                      real_cfg['search_starts'],method,allow_raw_seed=case is None)
        events.append(dict(stage='ik_search',distance_m=distance,candidates=len(candidates),
                           duration_ms=(time.perf_counter()-started)*1000.))
        print(f'Adaptive search at {distance:.2f} m: {len(candidates)} candidates')
        if not candidates:
            errors.append(f'{distance:.2f} m: no numerical candidate')
        for candidate in candidates:
            goal=dict(start)
            goal.update(candidate['joints'])
            joint_change=max(abs(goal[n]-start[n]) for n in bridge.cfg['joint_names'])
            if joint_change>joint_limit:
                errors.append(f'Candidate rejected by fine-adjustment bound: {np.degrees(joint_change):.1f}°')
                continue
            expected=task.metrics(chain.fk(goal))
            if not accepts_retake(before,expected,normal_limit,benchmark=case is not None):
                errors.append(f'{distance:.2f} m candidate rejected: aim={expected.get("aim_error_deg")}, '
                              f'incidence={expected.get("incidence_deg")}, distance={expected.get("distance_m")}')
                continue
            events.append(dict(stage='ik_endpoint',status='pass',metrics=expected,
                               joints=goal,candidate_source=candidate['source']))
            started=time.perf_counter()
            try:
                response,count=bridge.plan(chain,start,{n:goal[n] for n in bridge.cfg['joint_names']})
                trajectory=response.trajectory.joint_trajectory
                if any(abs(position-start[name])>joint_limit for waypoint in trajectory.points
                       for name,position in zip(trajectory.joint_names,waypoint.positions)):
                    raise ValueError('MoveIt path exceeds the fine-adjustment joint bound')
                sensor.save_retake(model,chain.fk(goal),out/'predicted')
            except (ValueError,RuntimeError,TimeoutError) as exc:
                errors.append(str(exc))
                events.append(dict(stage='plan_or_predicted_view',status='rejected',reason=str(exc)))
                continue
            events.append(dict(stage='adapt',status='planned',collision_samples=count,search_distance_m=distance,
                               ik_method=method,candidate_source=candidate['source'],
                               plan_validation_ms=(time.perf_counter()-started)*1000.))
            print('Adaptive trajectory preview in RViz. Mock motion follows.')
            bridge.preview(response,bridge.markers(task,chain.fk(goal)),6. if manual else 3.)
            measured=bridge.execute_sim(xml,response,start,goal,signature)
            t=chain.fk(measured)
            after=task.metrics(t)
            after['max_joint_change_deg']=float(np.degrees(
                max(abs(measured[n]-start[n]) for n in bridge.cfg['joint_names'])))
            if not accepts_retake(before,after,normal_limit,benchmark=case is not None):
                events.append(dict(stage='recapture',status='endpoint_rejected',metrics=after,joints=measured))
                raise RuntimeError('终点回读未达到对中和板面角度要求，详见结果日志。')
            sensor.save_retake(model,t,out/'after')
            with Image.open(out/'after/rgb.png') as actual:
                publish_camera(bridge,camera_pub,np.asarray(actual))
            comparison=sensor.save_comparison(out,before,after)
            events.append(dict(stage='recapture',status='pass',metrics=after,joints=measured,
                               image='after/rgb.png',comparison=comparison.name))
            print(f'Adaptive motion and recapture passed (aim {before["aim_error_deg"]:.1f}° to {after["aim_error_deg"]:.1f}°; '
                  f'incidence {before["incidence_deg"]:.1f}° to {after["incidence_deg"]:.1f}°)')
            print(f'Comparison saved: {comparison}')
            return before,after
    raise RuntimeError(f'No executable adaptive plan: {errors}')


def main():
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('out',type=Path)
    parser.add_argument('--auto',action='store_true',help='Use automatic boxes for unattended checks')
    parser.add_argument('--require-normal',action='store_true',help='Require incidence of at most 10 degrees')
    parser.add_argument('--station',choices=('high','low'),default='high')
    parser.add_argument('--ik',choices=METHODS,default='dls')
    parser.add_argument('--ik-case',choices=CASES)
    args=parser.parse_args()
    if args.ik_case and not args.auto:
        parser.error('--ik-case requires --auto to hold the selection method constant')
    out=args.out.resolve()
    out.mkdir(parents=True,exist_ok=True)
    events=[]
    result=dict(status='failed',station=args.station,ik_method=args.ik,ik_case=args.ik_case,events=events)
    rclpy.init()
    bridge=None
    review=None
    try:
        config=json.loads((ROOT/'config/simulation.json').read_text(encoding='utf-8-sig'))
        bridge=legacy.Bridge(config)
        review=run(bridge,out,events,manual=not args.auto,
                   require_normal=args.require_normal or args.station=='low',station=args.station,method=args.ik,case=args.ik_case)
        result['status']='mock_drive_inspect_pass'
    except (InterruptedError,KeyboardInterrupt):
        result['status']='cancelled'
        result['reason']='用户取消本轮仿真'
        print(result['reason'],flush=True)
    except (ValueError,RuntimeError,TimeoutError) as exc:
        result['error']=str(exc)
        print(f'仿真未通过：{exc}',file=sys.stderr,flush=True)
    except Exception as exc:
        result['error']=str(exc)
        raise
    finally:
        (out/'result.json').write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding='utf8')
        if bridge is not None:
            if review and not args.auto:
                from select_roi import show_review
                show_review(out,*review,lambda:rclpy.spin_once(bridge.node,timeout_sec=0.))
            elif not args.ik_case and result['status']!='cancelled' and any(e['stage']=='drive_park' for e in events):
                print('Result saved. Holding the RViz scene for 15 seconds.',flush=True)
                until=time.monotonic()+15.
                while rclpy.ok() and time.monotonic()<until:
                    rclpy.spin_once(bridge.node,timeout_sec=.1)
            bridge.node.destroy_node()
        rclpy.try_shutdown()
    return 1 if result['status']=='failed' else 0


if __name__=='__main__':
    sys.exit(main())
