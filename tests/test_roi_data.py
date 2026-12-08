import json
import tempfile
import unittest
from pathlib import Path
import numpy as np
from inspection.roi_data import normalized_box,save_capture


class RoiTests(unittest.TestCase):
    def test_reverse_clipped_box(self):
        self.assertEqual(normalized_box((90,70),(-5,10),100,80),[0,10,90,60])
        with self.assertRaises(ValueError):normalized_box((0,0),(2,3),100,80)

    def test_save_original_no_fake_depth(self):
        with tempfile.TemporaryDirectory() as d:
            rgb=np.zeros((80,100,3),np.uint8)
            boxes={'target':[10,10,20,20],'plane':[40,10,20,20]}
            p=save_capture(d,rgb,boxes,{'source':'offline_image'})
            m=json.loads((p/'selection.json').read_text(encoding='utf-8'))
            self.assertFalse(m['geometry_ready']);self.assertFalse(m['depth_available'])
            self.assertFalse((p/'depth_raw.npy').exists());self.assertTrue((p/'COMPLETE').exists())
            q=save_capture(d,rgb,boxes,{'source':'synthetic'},np.full((80,100),1000,np.uint16))
            np.testing.assert_array_equal(np.load(q/'depth_raw.npy'),1000)
            self.assertNotEqual(p,q)

    def test_reject_bad_capture(self):
        with tempfile.TemporaryDirectory() as d:
            rgb=np.zeros((80,100,3),np.uint8)
            for boxes,depth in [({'target':[0,0,10,10]},None),
                                ({'target':[0,0,120,10],'plane':[20,20,10,10]},None),
                                ({'target':[0,0,10,10],'plane':[20,20,10,10]},np.zeros((40,50),np.float32))]:
                with self.assertRaises(ValueError):save_capture(d,rgb,boxes,{},depth)


if __name__=='__main__':unittest.main()
