import copy
import unittest
from pathlib import Path
import numpy as np
from inspection.core import CameraChain, Task, solve, validate_trajectory
from run_inspection import quaternion

XML = '''<robot name="test"><link name="base"/><link name="camera"/><link name="hand"/>
<joint name="slide" type="prismatic"><parent link="base"/><child link="camera"/><axis xyz="1 0 0"/><limit lower="-.2" upper=".2"/></joint>
<joint name="wrist" type="revolute"><parent link="camera"/><child link="hand"/><axis xyz="0 0 1"/><limit lower="-1" upper="1"/></joint></robot>'''


def data():
    return {'schema':'inspection-target-v1','frame_id':'base','point_m':[.1,0,.3],
            'normal_toward_camera':[0,0,-1], 'corners_m':[[.08,-.02,.3],[.12,-.02,.3],[.12,.02,.3],[.08,.02,.3]],
            'intrinsics':{'K':[[200,0,80],[0,200,60],[0,0,1]],'width':160,'height':120,'rectified':True},
            'imaging':{'distance_m':.3,'distance_tolerance_m':.003,'aim_tolerance_deg':1,'incidence_tolerance_deg':2,'min_margin_px':10}}


class CoreTests(unittest.TestCase):
    def setUp(self):
        self.chain = CameraChain(XML, 'base', 'camera')

    def test_non_camera_wrist_preserved(self):
        task = Task.parse(data())
        candidates = solve(self.chain, {'slide':0.,'wrist':.4}, task, 2)
        self.assertTrue(candidates)
        self.assertEqual(candidates[0]['joints']['wrist'], .4)
        self.assertLess(abs(candidates[0]['joints']['slide']-.1), .003)

    def test_unreachable_rejected(self):
        d = data()
        d['point_m'][0] += 2
        d['corners_m'] = (np.array(d['corners_m'])+[2,0,0]).tolist()
        self.assertEqual(solve(self.chain, {'slide':0}, Task.parse(d), 2), [])

    def test_free_distance_reports_fk_distance_and_keeps_imaging_constraints(self):
        d = data()
        d['imaging']['distance_m'] = .65
        self.assertEqual(solve(self.chain, {'slide':0}, Task.parse(d), 2), [])
        d['imaging']['distance_unconstrained'] = True
        with self.assertRaisesRegex(ValueError, '距离不限'):
            Task.parse(d)
        d['execution_mode'] = 'factory_nominal_trial'
        task = Task.parse(d)
        self.assertFalse(task.metrics(self.chain.fk({'slide':0}))['accepted'])
        best = solve(self.chain, {'slide':0}, task, 2)[0]
        self.assertAlmostEqual(best['metrics']['distance_m'], .3, places=5)
        self.assertIsNone(best['metrics']['distance_error_m'])
        d['intrinsics']['K'][0][0] = 10000
        self.assertEqual(solve(self.chain, {'slide':0}, Task.parse(d), 2), [])

    def test_bounded_search_cannot_use_solution_outside_joint_window(self):
        d = data()
        d['execution_mode'] = 'factory_nominal_trial'
        d['imaging']['distance_unconstrained'] = True
        task = Task.parse(d)
        self.assertEqual(solve(self.chain, {'slide':0}, task, 2, joint_window_rad=.05), [])

    def test_center_first_accepts_oblique_frame_but_requires_center_and_front(self):
        d=data()
        d['execution_mode']='factory_nominal_trial'
        d['imaging'].update(distance_unconstrained=True,center_first=True)
        d['normal_toward_camera']=[.5,0,-np.sqrt(.75)]
        p=np.asarray(d['point_m']);u=np.array([np.sqrt(.75),0,.5]);v=np.array([0,1,0])
        d['corners_m']=[(p+a*u+b*v).tolist() for a,b in [(-.02,-.02),(.02,-.02),(.02,.02),(-.02,.02)]]
        task=Task.parse(d)
        self.assertFalse(task.metrics(self.chain.fk({'slide':0}))['accepted'])
        metrics=solve(self.chain,{'slide':0},task,2)[0]['metrics']
        self.assertTrue(metrics['accepted'])
        self.assertGreater(metrics['incidence_deg'],task.incidence_tol)
        self.assertLess(metrics['center_offset_px'],1.)
        d['imaging']['center_first']=False
        self.assertFalse(Task.parse(d).metrics(self.chain.fk({'slide':.1}))['accepted'])
        d['imaging']['center_first']=True
        d['normal_toward_camera']=(-np.asarray(d['normal_toward_camera'])).tolist()
        self.assertFalse(Task.parse(d).metrics(self.chain.fk({'slide':.1}))['accepted'])

    def test_direction_reversed_rejected(self):
        d = data()
        d['normal_toward_camera'] = [0,0,1]
        self.assertEqual(solve(self.chain, {'slide':0}, Task.parse(d), 2), [])

    def test_frame_mismatch(self):
        d = data()
        d['frame_id'] = 'other'
        with self.assertRaises(ValueError):
            solve(self.chain, {'slide':0}, Task.parse(d), 2)

    def test_bad_task_inputs(self):
        for key, value in [('point_m',[float('nan'),0,0]),('normal_toward_camera',[0,0,0]),('corners_m',[[0,0,0]]*4)]:
            d = data()
            d[key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                Task.parse(d)
        for key, value in [('distance_m',-.1),('aim_tolerance_deg',90),('min_margin_px',1000)]:
            d = data()
            d['imaging'][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                Task.parse(d)

    def test_plane_and_polygon_validation(self):
        d = data()
        d['corners_m'][0][2] += .01
        with self.assertRaises(ValueError): Task.parse(d)
        d = data()
        d['corners_m'][1], d['corners_m'][2] = d['corners_m'][2], d['corners_m'][1]
        with self.assertRaises(ValueError): Task.parse(d)

    def test_image_bounds(self):
        d = data()
        d['intrinsics']['K'][0][0] = 10000
        self.assertFalse(Task.parse(d).metrics(np.eye(4))['accepted'])
        d = data()
        d['intrinsics']['rectified'] = False
        with self.assertRaises(ValueError): Task.parse(d)

    def test_invalid_joint_or_missing_frame(self):
        with self.assertRaises(ValueError): self.chain.fk({'slide':1})
        with self.assertRaises(ValueError): self.chain.fk({})
        with self.assertRaises(ValueError): CameraChain(XML,'base','unknown')

    def test_trajectory_rejections(self):
        validate_trajectory(['slide'],[[0],[.1]],[0,1],{'slide':0},{'slide':.1},self.chain.limits)
        for points, times in [([[0],[.1]],[1,0]), ([[0],[float('nan')]],[0,1]), ([[0],[.3]],[0,1]), ([[.1],[.1]],[0,1])]:
            with self.subTest(points=points), self.assertRaises(ValueError):
                validate_trajectory(['slide'],points,times,{'slide':0},{'slide':.1},self.chain.limits)

    def test_quaternion_rotations(self):
        from inspection.core import rotation
        for axis in ([1,0,0],[0,1,0],[0,0,1],[1,2,3]):
            for angle in (0,.4,np.pi):
                r = rotation(axis, angle)
                x,y,z,w = quaternion(r)
                actual = np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                                   [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                                   [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
                np.testing.assert_allclose(actual,r,atol=1e-12)


if __name__ == '__main__':
    unittest.main()
