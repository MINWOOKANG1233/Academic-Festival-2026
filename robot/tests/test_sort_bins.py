import sys
from pathlib import Path
from types import SimpleNamespace
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sort_bins import bin_path, checked_transport_path
from object_pick import OBJECTS
from level_kinematics import ToolPose

class SortBinTests(unittest.TestCase):
    def test_distant_tin_retreats_before_changing_transport_angle(self):
        start = ToolPose(253.2550092589547, 8.900820442209518, -22.67, -59)
        cycle = SimpleNamespace(profile=OBJECTS['eclipse'], surface_z=-85.67)
        path = bin_path(cycle, start)
        self.assertEqual(len(path), 5)
        self.assertEqual(path[0][0].z, start.z+10)
        retreat = path[1][0]
        self.assertLess(retreat.x, start.x)
        self.assertEqual(retreat.z, start.z+10)
        self.assertLessEqual(abs(retreat.pitch-start.pitch), 6)
        self.assertEqual(retreat.pitch, path[0][0].pitch)
        self.assertEqual((path[-1][0].x, path[-1][0].y), (200, -200))
        checked_transport_path(start, [goal for goal, _ in path])

    def test_valid_direct_path_stays_three_segments(self):
        cycle = SimpleNamespace(profile=OBJECTS['eclipse'], surface_z=-85.67)
        path = bin_path(cycle, ToolPose(210, 0, -22.67, -59))
        self.assertEqual(len(path), 3)
