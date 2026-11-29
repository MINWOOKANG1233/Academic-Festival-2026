import sys
from pathlib import Path
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from fixed_position_demo import make_plan, select_class, sorting_plan
from level_kinematics import pose_from_joints, plan_tool_move

class FixedDemoTests(unittest.TestCase):
    def test_six_station_object_paths_and_return_paths(self):
        home=pose_from_joints({3:169,4:127,5:413,6:500})
        for y in (30,-30):
            for key,height in (('cube',25),('eclipse',53),('tube',77.5)):
                with self.subTest(key=key,y=y):
                    p=make_plan(key,220,y)
                    self.assertAlmostEqual(p.contact.z+85.67,height)
                    self.assertEqual((p.contact.x,p.contact.y),(220,y))
                    self.assertEqual(p.lift.z-p.contact.z,20)
                    for a,b in ((home,p.approach),(p.approach,p.contact),(p.contact,p.lift),(p.lift,p.contact),(p.contact,p.approach)):
                        self.assertTrue(plan_tool_move(a,b))

    def test_all_six_fixed_picks_reach_existing_class_bins(self):
        for y in (30,-30):
            for key,expected in (('cube',(90,-200)),('eclipse',(200,-200)),('tube',(130,150))):
                with self.subTest(key=key,y=y):
                    path=sorting_plan(key,make_plan(key,220,y).lift)
                    self.assertEqual((path[-1][0].x,path[-1][0].y),expected)
                    self.assertIn(len(path),(3,5))

    def test_bad_coordinates_rejected(self):
        for x,y in ((float('nan'),0),(-1,0),(2000,0)):
            with self.subTest(x=x), self.assertRaises(ValueError):make_plan('cube',x,y)

    def test_fixed_classification_needs_no_plane_coordinate(self):
        self.assertEqual(select_class([[20,20,60,80,.9,0]],{0:'cube_block'})[0],'cube')

    def test_multiple_distinct_objects_rejected(self):
        with self.assertRaises(ValueError):
            select_class([[20,20,60,80,.9,0],[160,100,210,180,.8,0]],{0:'cube_block'})

    def test_same_tin_duplicate_collapsed(self):
        self.assertEqual(select_class([[113,54,156,162,.84,0],[114,55,154,112,.69,0]],{0:'candy_tin'})[0],'eclipse')
