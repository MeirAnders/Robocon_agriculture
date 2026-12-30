import math
import unittest
from types import SimpleNamespace as NS

import numpy as np
from measure import depth_sample, front


class Measurement(unittest.TestCase):
    def test_board(self):
        a = np.arange(-6, 7)*math.pi/180
        r = (.8/np.cos(a)).tolist()
        r[6] = math.inf
        scan = NS(ranges=r, angle_min=a[0], angle_increment=math.pi/180,
                  range_min=.1, range_max=12.)
        self.assertAlmostEqual(front(scan)[0], .8)
        scan.ranges = [0.]*13
        self.assertTrue(math.isnan(front(scan)[0]))

    def test_depth(self):
        z = np.full((80, 100), .8)
        z[40,50] = 0.
        self.assertAlmostEqual(depth_sample(z)[0], .8)
        z[:] = np.nan
        self.assertTrue(math.isnan(depth_sample(z)[0]))

    def test_rod_and_background(self):
        z = np.full((80,100), 1.2)
        self.assertEqual(depth_sample(z, rod_reference=.8)[2], 0)
        z[30:50,50:52] = .81
        self.assertEqual(depth_sample(z, rod_reference=.8)[2], 20)

    def test_border(self):
        with self.assertRaises(ValueError):
            depth_sample(np.zeros((60,80)), u=1)


if __name__ == "__main__":
    unittest.main()
