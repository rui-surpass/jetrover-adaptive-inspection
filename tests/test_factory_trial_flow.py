"""Nominal geometry -> plan -> explicit execution -> measured endpoint, no hardware."""
from contextlib import contextmanager
import json,sys,tempfile,time,unittest
from pathlib import Path
from types import SimpleNamespace as NS,ModuleType
from unittest.mock import Mock,patch
import numpy as np
from PIL import Image
from tools import factory_adaptive_trial as tool
from inspection.robot_control import JointMap
from inspection.target_geometry import compute_target

ROOT=Path(__file__).resolve().parents[1]
CONFIG=json.loads((ROOT/'config/robot.json').read_text(encoding='utf-8'))
XML='<robot name="fixture"><link name="base_link"/><link name="camera"/><joint name="joint1" type="revolute"><parent link="base_link"/><child link="camera"/><axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>'

class FactoryFlowTests(unittest.TestCase):
    def test_tf_churn_ignored_only_for_fixed_model_geometry(self):
        model=tool.ET.fromstring(
            '<robot><link name="base_footprint"/><link name="base_link"/><link name="arm"/>'
            '<joint type="fixed"><parent link="base_footprint"/><child link="base_link"/></joint>'
            '<joint type="revolute"><parent link="base_link"/><child link="arm"/></joint></robot>')
        frames=tool.fixed_collision_frames(model)
        self.assertEqual(frames,{'base_footprint','base_link'})
        t1={'header':{'frame_id':'base_footprint'},'child_frame_id':'camera', 'transform':{'x':.2}}
        t2={'header':{'frame_id':'camera_driver'},'child_frame_id':'camera_v2', 'transform':{'x':.4}}
        scene={'world':{'collision_objects':[{'header':{'frame_id':'base_link'}}]},'attachments':[]}
        def relevant(*transforms):
            return tool.legacy.collision_scene_transforms(dict(scene,transforms=list(transforms)),frames)
        self.assertEqual(relevant(t1),([],['base_link'],True))
        self.assertEqual(relevant(t2),relevant(t1))
        for frame in ('camera','arm',''):
            scene['world']['collision_objects'][0]['header']['frame_id']=frame
            self.assertEqual(relevant(t1)[0],[t1])
            self.assertNotEqual(relevant(t1),relevant(t2))
        scene['world']['collision_objects'][0]['header']['frame_id']='base_link'
        scene['world']['octomap']={'header':{'frame_id':'camera'},'octomap':{'data':[1]}}
        self.assertEqual(relevant(t1)[0],[t1])
        del scene['world']['octomap']
        scene['attachments']=[{'link_name':'gripper'}]
        self.assertEqual(relevant(t1)[0],[t1])

    def test_larger_adaptive_path_checks_intermediate_states_and_limited_speed(self):
        start={'joint1':0.};goal={'joint1':np.deg2rad(40)}
        self.assertEqual(tool.adaptive_duration(start,goal),5)
        for angle,seconds in [(10,2),(30,4),(53.76,7),(60,8)]:
            self.assertEqual(tool.adaptive_duration(start,{'joint1':np.deg2rad(angle)}),seconds)
        with self.assertRaises(ValueError):tool.adaptive_duration(start,{'joint1':np.deg2rad(61)})
        bridge=Mock()
        bridge.valid.return_value=True
        with patch.object(tool.legacy,'check_cancel'):
            self.assertTrue(tool.check_interpolated_path(bridge,start,goal))
            self.assertGreaterEqual(bridge.valid.call_count,41)
            bridge.valid.side_effect=lambda state:abs(np.rad2deg(state['joint1'])-22)>.2
            self.assertFalse(tool.check_interpolated_path(bridge,start,goal))

    def test_observed_boxes_keep_padding_without_occupying_the_entire_grid(self):
        points=np.array([[.190,.045,-.119],[.198,.076,-.116],[.122,-.015,-.115]])
        pixels=np.array([[216,348],[254,356],[40,50]])
        boxes=tool.obstacle_boxes(points,pixels)
        front=boxes[1];center=np.array(front['center_m']);size=np.array(front['size_m'])
        np.testing.assert_allclose(center-size/2,points[:2].min(0)-.01)
        np.testing.assert_allclose(center+size/2,points[:2].max(0)+.01)
        self.assertGreater(center[0]-size[0]/2,.1755)
        self.assertEqual(front['pixel_bounds'],[216,348,254,356])
        self.assertLess(boxes[0]['center_m'][0],.1755)

    def test_depth_unit_encoding_is_not_silently_scaled_twice(self):
        from inspection.camera_model import nominal_depth_scale
        self.assertEqual(nominal_depth_scale('32FC1',.001),1.)
        self.assertEqual(nominal_depth_scale('16UC1',.001),.001)
        with self.assertRaises(ValueError):nominal_depth_scale('mono8',.001)
    def test_factory_geometry_remains_explicitly_unverified(self):
        config=json.loads((ROOT/'config/workbench.json').read_text(encoding='utf-8'))
        meta={'source':'ros_camera','K':[[500,0,320],[0,500,240],[0,0,1]],'depth_scale_m':.001,
              'T_base_camera':np.eye(4).tolist(),'base_frame':'base_link','rectified':False,
              'camera_info':{'D':[0]*5,'distortion_model':'plumb_bob'},'raw_model_verified':False}
        depth=np.full((480,640),400,np.uint16);boxes={'target':[300,220,40,40],'plane':[360,200,80,80]}
        with self.assertRaises(ValueError):compute_target(depth,meta,boxes,config['imaging'],config['quality'])
        task,_=compute_target(depth,meta,boxes,config['imaging'],config['quality'],factory_nominal=True)
        self.assertEqual(task['execution_mode'],'factory_nominal_trial');self.assertFalse(task['calibration_verified'])
        self.assertFalse(task['intrinsics']['raw_model_verified']);self.assertFalse(meta['raw_model_verified'])

    def test_bounded_plan_then_measured_execution_and_missing_evidence_block(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);folder=root/'runs/sessions/fixture';folder.mkdir(parents=True)
            (root/'runs/active_session.json').write_text(json.dumps({'folder':str(folder)}))
            (folder/'session.json').write_text(json.dumps({'status':'ready_capture','startup_checks_passed':True,'heartbeat_unix':time.time()}))
            (root/'config').mkdir();cfg={'base_frame':'base_link','camera_frame':'camera','optical_frame':'optical','joint_names':CONFIG['arm_joints'],'search_starts':2}
            (root/'config/real_planning.json').write_text(json.dumps(cfg));(root/'config/robot.json').write_text(json.dumps(CONFIG))
            start={n:0. for n in CONFIG['joints']};x=.06;z=.4
            task={'schema':'inspection-target-v1','execution_mode':'factory_nominal_trial','frame_id':'base_link','source':'ros_camera',
                'point_m':[x,0,z],'normal_toward_camera':[0,0,-1],
                'corners_m':[[x-.01,-.01,z],[x+.01,-.01,z],[x+.01,.01,z],[x-.01,.01,z]],
                'intrinsics':{'K':[[500,0,320],[0,500,240],[0,0,1]],'width':640,'height':480,'rectified':False,
                              'D':[0]*5,'distortion_model':'plumb_bob','parameter_basis':'factory_nominal_unverified'},
                'imaging':{'distance_unconstrained':True,'aim_tolerance_deg':.5,'incidence_tolerance_deg':8,'min_margin_px':15},
                'provenance':{'capture_unix':time.time(),'optical_frame':'optical','capture_folder':str(folder),
                              'rgb_stamp':10.,'tf_requested_stamp':10.,
                              'measured_joint_state':{'positions':start,'stamp':9.7},'T_base_camera_at_capture':np.eye(4).tolist()}}
            point=np.array([x,0,z]);normal=-point/np.linalg.norm(point)
            u=np.array([z,0,-x])/np.linalg.norm(point);v=np.array([0,1,0])
            task['normal_toward_camera']=normal.tolist()
            task['corners_m']=[(point+a*u+b*v).tolist() for a,b in [(-.01,-.01),(.01,-.01),(.01,.01),(-.01,.01)]]
            path=folder/'task.json';path.write_text(json.dumps(task));out=folder/'plan';out.mkdir()
            arms=[]
            class Arm:
                def __init__(self,*a,**k):self.mapping=JointMap(CONFIG);self.values=dict(start);self.last_command={};arms.append(self)
                @contextmanager
                def motion_scope(self,*a):yield
                def read(self):return dict(self.values)
                def command(self,goal,duration,**k):self.values=dict(goal);self.last_command={'publication_attempted':True,'duration_s':duration}
                def ownership(self):pass
                def health(self,*a):return {'torque_enabled':1}
                def stop(self):pass
                def close(self):pass
            class Bridge:
                plan_calls=0
                scene='before-planning'
                def __init__(self,*a):self.node=NS(destroy_node=lambda:None);self.wait=lambda *a:None
                def parameter(self,*a):return XML
                def fk_check(self,*a):pass
                def valid(self,*a):return True
                def scene_signature(self):return Bridge.scene
                def plan(self,*a):
                    Bridge.plan_calls+=1
                    Bridge.scene='after-planning'
                    if Bridge.plan_calls==2:
                        raise tool.legacy.CandidatePathRejected('候选目标碰撞')
                    return NS(trajectory=NS(joint_trajectory=NS(points=[],joint_names=[]))),0
                def preview(self,*a):pass
                def markers(self,*a):return []
            ros=ModuleType('rclpy');ros.init=lambda:None;ros.ok=lambda:True;ros.shutdown=lambda:None
            msg=ModuleType('trajectory_msgs.msg');msg.JointTrajectoryPoint=lambda:NS(positions=[],time_from_start=NS(sec=0))
            with patch.object(tool,'ROOT',root),patch.object(tool,'RealBridge',Bridge),patch.object(tool,'PhysicalArm',Arm),\
                 patch.object(tool,'visible_obstacles',return_value=[{'id':'inspection_visible_0','pixel_bounds':[20,20,30,30]}]),patch.dict(sys.modules,{'rclpy':ros,'trajectory_msgs':ModuleType('trajectory_msgs'),'trajectory_msgs.msg':msg}),\
                 patch.object(tool.legacy,'phase'),patch.object(tool.legacy,'check_cancel'),patch.object(tool.time,'sleep'):
                missing=dict(task,provenance=dict(task['provenance'],measured_joint_state={}))
                path.write_text(json.dumps(missing))
                with self.assertRaisesRegex(ValueError,'同帧实测关节'):
                    tool.run(NS(task=path,approved_plan=None,out=out))
                path.write_text(json.dumps(task))
                Image.new('RGB',(64,64)).save(folder/'rgb.png')
                def invalid(bridge,*args):
                    bridge.last_validity_contacts=[('base_link','inspection_visible_0')]
                    return False
                with patch.object(Bridge,'valid',invalid),patch.object(tool,'solve') as solver:
                    with self.assertRaisesRegex(tool.StartCollision,'当前车身或履带'):
                        tool.run(NS(task=path,approved_plan=None,out=out))
                    solver.assert_not_called()
                self.assertTrue((out/'start_collision_rgb.png').is_file())
                self.assertFalse((out/'approved_plan.json').exists())
                result=tool.run(NS(task=path,approved_plan=None,out=out))
                self.assertEqual(result['status'],'factory_trial_planned');self.assertIn('joint1角度试验',result['pending_joint_tests'])
                self.assertEqual(result['scene_signature'],'after-planning')
                self.assertEqual(result['maximum_joint_change_deg'],10.)
                self.assertEqual(result['duration_s'],5)
                self.assertGreater(abs(np.degrees(result['goal']['joint1']-start['joint1'])),5.)
                self.assertAlmostEqual(result['endpoint_metrics']['distance_m'],np.hypot(x,z))
                self.assertIsNone(result['endpoint_metrics']['distance_error_m'])
                first=dict(result['goal']);second=dict(first)
                second['joint1']-=np.deg2rad(.24)
                with patch.object(tool,'solve',return_value=[{'joints':first},{'joints':second}]):
                    result=tool.run(NS(task=path,approved_plan=None,out=out))
                checks=json.loads((out/'candidate_checks.json').read_text(encoding='utf-8'))
                self.assertEqual(checks['selected'],2)
                self.assertEqual(checks['rejected'],[{'candidate':1,'reason':'候选目标碰撞'}])
                self.assertAlmostEqual(result['goal']['joint1'],second['joint1'])
                execute=folder/'execute';execute.mkdir()
                with patch.object(Bridge,'scene','changed-obstacle'):
                    with self.assertRaisesRegex(ValueError,'MoveIt碰撞场景改变'):
                        tool.run(NS(task=None,approved_plan=out/'approved_plan.json',out=execute))
                audit=json.loads((execute/'scene_revalidation.json').read_text(encoding='utf-8'))
                self.assertEqual(audit['execution']['scene_signature'],'changed-obstacle')
                with self.assertRaisesRegex(ValueError,'还需先做'):tool.run(NS(task=None,approved_plan=out/'approved_plan.json',out=execute))
                for stop in (False,True):
                    p=folder/'commission'/('stop' if stop else 'step')/'result.json';p.parent.mkdir(parents=True)
                    p.write_text(json.dumps({'schema':'commission-v3','joint':'joint1','stop_test':stop,'motion_requested':True,
                        'status':'stop_evidence_recorded_review_required' if stop else 'first_step_recorded_review_required',
                        'observed_position_change':True,'last_two_reads_stable':True,'stop_evidence':{'stop_evidence_supported':True},
                        'command_evidence':{'driver_receipt':{'serial_write':{'expected_bytes':12,'written_bytes':12}}}}))
                result=tool.run(NS(task=None,approved_plan=out/'approved_plan.json',out=execute))
                self.assertEqual(result['status'],'factory_trial_executed');self.assertTrue(result['endpoint_metrics']['accepted'])
                self.assertAlmostEqual(result['endpoint_metrics']['distance_m'],np.hypot(x,z))
                self.assertFalse(result['calibration_verified']);self.assertTrue(result['requires_fresh_image'])
                self.assertFalse(any(CONFIG['acceptance'].values()))

                # Real workbench defaults: center-first, oblique board and a >10° move at 8°/s.
                task['imaging']['center_first']=True
                task['point_m']=[z*np.tan(np.deg2rad(30.)),0,z]
                task['normal_toward_camera']=[0,0,-1]
                p=np.array(task['point_m']);task['corners_m']=[(p+[a,b,0]).tolist() for a,b in [(-.01,-.01),(.01,-.01),(.01,.01),(-.01,.01)]]
                path.write_text(json.dumps(task))
                result=tool.run(NS(task=path,approved_plan=None,out=out))
                self.assertEqual(result['status'],'factory_trial_planned')
                self.assertGreater(np.degrees(result['goal']['joint1']),29.)
                self.assertGreater(result['endpoint_metrics']['incidence_deg'],8.)
                self.assertEqual(result['duration_s'],4)
                result=tool.run(NS(task=None,approved_plan=out/'approved_plan.json',out=execute))
                self.assertEqual(result['status'],'factory_trial_executed')
                self.assertEqual(arms[-1].last_command['duration_s'],4.)

if __name__=='__main__':unittest.main()
