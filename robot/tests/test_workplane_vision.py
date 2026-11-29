import sys
from pathlib import Path
import unittest
from PIL import Image, ImageDraw
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from workplane_vision import black_workplane_region, box_on_workplane

class WorkplaneTests(unittest.TestCase):
    def test_bright_object_connected_to_top_background_keeps_side_support(self):
        image=Image.new('RGB',(320,240),(190,150,110))
        draw=ImageDraw.Draw(image)
        draw.rectangle((0,65,319,239),fill=(60,60,60))
        draw.rectangle((130,110,185,220),fill='white')
        draw.line((155,0,155,115),fill='white',width=2)
        region=black_workplane_region(image)
        self.assertIn((150,150),region)
        self.assertNotIn((30,20),region)

    def test_all_classes_inside_mat_and_floor_excluded(self):
        for color in ((240,120,170),(145,90,200),(240,240,230)):
            with self.subTest(color=color):
                image=Image.new('RGB',(320,240),(190,150,110))
                draw=ImageDraw.Draw(image)
                draw.rectangle((0,65,319,239),fill=(60,60,60))
                draw.rectangle((130,110,185,190),fill=color)
                region=black_workplane_region(image)
                self.assertTrue(box_on_workplane((130,110,185,190),region))
                self.assertFalse(box_on_workplane((10,2,70,40),region))
                self.assertNotIn((30,20),region)

    def test_no_black_surface_is_rejected(self):
        with self.assertRaises(ValueError):
            black_workplane_region(Image.new('RGB',(320,240),'white'))
