import unittest
import numpy as np
from oak_xyz import locate

class TestXYZ(unittest.TestCase):
    def setUp(self):
        self.d = np.full((480, 640), 2.0)
        self.p = [500,0,320,0, 0,500,240,0, 0,0,1,0]
        self.box = (270,190,370,290)

    def test_center_hole(self):
        self.d[240,320] = np.nan
        self.assertEqual(locate(self.d,self.box,self.p), (0,0,2))

    def test_axes(self):
        self.assertEqual(locate(self.d,(370,140,470,240),self.p), (.4,-.2,2))

    def test_mixed(self):
        self.d[:,320:] = 4
        self.assertIsNone(locate(self.d,self.box,self.p))

    def test_missing(self):
        self.d[:] = 0
        self.assertIsNone(locate(self.d,self.box,self.p))

    def test_units(self):
        with self.assertRaises(ValueError):
            locate(self.d.astype(np.uint16),self.box,self.p)


