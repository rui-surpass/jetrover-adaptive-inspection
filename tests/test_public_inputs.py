from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from inspection.core import CameraChain, Task, minimize_bounded, solve
from inspection.ik_methods import pseudoinverse, trust_region_reflective
from inspection.vendor_moveit import moveit_resources
from test_core import XML, data


class PublicInputTests(unittest.TestCase):
    def test_three_solvers_on_repository_fixture(self):
        chain = CameraChain(XML, "base", "camera")
        task = Task.parse(data())
        for optimizer in (minimize_bounded, pseudoinverse, trust_region_reflective):
            with self.subTest(optimizer=optimizer.__name__):
                candidates = solve(chain, {"slide": 0.0, "wrist": 0.4}, task, starts=2, optimizer=optimizer)
                self.assertTrue(candidates)
                self.assertAlmostEqual(candidates[0]["joints"]["slide"], 0.1, delta=0.005)

    def test_local_vendor_folder_must_be_complete(self):
        with TemporaryDirectory() as temporary:
            share = Path(temporary)
            with self.assertRaisesRegex(FileNotFoundError, "jetrover.srdf"):
                moveit_resources(share)
            for name in ("config/jetrover.srdf", "config/joint_limits.yaml", "rviz/moveit.rviz"):
                path = share / name
                path.parent.mkdir(exist_ok=True)
                path.touch()
            resources = moveit_resources(share)
            self.assertEqual(resources["srdf"], share / "config/jetrover.srdf")
