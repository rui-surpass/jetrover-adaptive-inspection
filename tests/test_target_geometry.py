import copy,json,tempfile,unittest
from pathlib import Path
import numpy as np
from inspection.target_geometry import compute_target,validate_transform
from inspection.synthetic_scene import generate_bundle

class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.profile=json.loads((Path(__file__).parents[1]/'config/workbench.json').read_text())
        self.meta={'source':'synthetic_rgbd','synthetic':True,'K':[[500,0,320],[0,500,240],[0,0,1]],'T_base_camera':np.eye(4).tolist(),'base_frame':'base_link','depth_scale_m':1.,'alignment_verified':True,'rectified':True,'transform_verified':True}
        self.depth=np.full((480,640),.4,np.float32);self.boxes={'target':[300,220,40,40],'plane':[360,200,80,80]}
    def compute(self,d=None,m=None):return compute_target(self.depth if d is None else d,self.meta if m is None else m,self.boxes,self.profile['imaging'],self.profile['quality'])
    def test_plane_center_and_transform(self):
        task,metrics=self.compute();np.testing.assert_allclose(task['point_m'],[-.0004,-.0004,.4],atol=1e-6)
        np.testing.assert_allclose(task['normal_toward_camera'],[0,0,-1]);self.assertLess(metrics['plane_rms_m'],1e-7)
        meta=copy.deepcopy(self.meta);meta['T_base_camera'][0][3]=.2
        task,_=self.compute(m=meta);self.assertAlmostEqual(task['point_m'][0],.1996,places=5)
    def test_invalid_and_unverified(self):
        with self.assertRaises(ValueError):self.compute(d=np.zeros_like(self.depth))
        meta=copy.deepcopy(self.meta);meta['alignment_verified']=False
        with self.assertRaises(ValueError):self.compute(m=meta)
        meta=copy.deepcopy(self.meta);meta['T_base_camera'][0][0]=2
        with self.assertRaises(ValueError):self.compute(m=meta)
    def test_outliers_and_two_faces(self):
        rng=np.random.default_rng(4);d=self.depth.copy();d[200:280,360:440]+=rng.normal(0,.0005,(80,80))
        d[200:210,360:400]=.8
        task,metrics=self.compute(d=d);self.assertLess(abs(task['point_m'][2]-.4),.001)
        d[220:260,300:340]=.6
        with self.assertRaises(ValueError):self.compute(d=d)
    def test_millimetres_and_tilted_plane(self):
        meta=copy.deepcopy(self.meta);meta['depth_scale_m']=.001
        task,_=self.compute(d=np.full((480,640),400,np.uint16),m=meta)
        self.assertAlmostEqual(task['point_m'][2],.4,places=6)
        v,u=np.mgrid[:480,:640];rays=np.stack(((u-320)/500,(v-240)/500,np.ones_like(u)),axis=-1)
        normal=np.array([.15,-.1,-1.]);normal/=np.linalg.norm(normal)
        depth=(normal@np.array([0,0,.4]))/(rays@normal)
        task,_=self.compute(d=depth)
        np.testing.assert_allclose(task['normal_toward_camera'],normal,atol=1e-6)

if __name__=='__main__':unittest.main()
