"""Offline synthetic cases. Run with python3 -B -m unittest -v."""
from types import SimpleNamespace as NS
import unittest

import numpy as np

from bench import pair
from geometry import compare, fence, pixels, stem, transform


def msg(ns):
    return NS(header=NS(stamp=NS(sec=2, nanosec=ns)))


class Bench(unittest.TestCase):
    def setUp(self):
        self.rgb = np.zeros((100, 140, 3), np.uint8)
        self.rgb[:, 68:73, 1] = 130
        self.z = np.ones((100, 140))
        self.z[:, 68:73] = 0.55
        self.p = [550, 0, 70, 0, 0, 550, 50, 0, 0, 0, 1, 0]
        # optical +Z -> base +X, optical +X -> base -Y, +Y -> -Z
        self.camera = transform([0.05, 0, 0.43], [-0.5, 0.5, -0.5, 0.5])
        self.laser = transform([0.05, 0, 0.05], [0, 0, 0, 1])
        a = np.arange(-100, 101)*0.01
        self.scan = NS(angle_min=-1, angle_increment=0.01, range_min=0.05,
                       range_max=8., ranges=0.35/np.cos(a))

    def point(self):
        return stem(self.rgb, self.z, self.p, 70, 50, self.camera)

    def test_fusion(self):
        # At 0.4 rad a good return is ~0.380 m. Inject a 55 mm normal outlier.
        self.scan.ranges[[20, 53, 129, 140]] = [np.nan, np.inf, 0., 0.44]
        n, d = fence(self.scan, self.laser, 0.40)
        result = compare(n, d, self.point(), 0.20, 0.025)
        np.testing.assert_allclose(result, [.4, 0., .6, 0., .43, .2, 0.], atol=1e-7)

    def test_oblique(self):
        angle = np.deg2rad(6)
        self.scan.ranges = (.40-.05*np.cos(angle))/np.cos(np.arange(-100, 101)*.01-angle)
        n, d = fence(self.scan, self.laser, 0.40)
        np.testing.assert_allclose([*n, d], [np.cos(angle), np.sin(angle), .4], atol=1e-7)

    def test_background(self):
        self.z[:] = 1.
        with self.assertRaises(ValueError):
            self.point()

    def test_hole(self):
        self.z[46:55, 70] = 0.
        with self.assertRaises(ValueError):
            self.point()

    def test_two_stems(self):
        self.rgb[:, 78:83, 1] = 120
        with self.assertRaises(ValueError):
            self.point()

    def test_bad_tf_or_offset(self):
        self.camera[0, 3] += 0.10
        with self.assertRaisesRegex(ValueError, 'mismatch'):
            compare(*fence(self.scan, self.laser, .4), self.point(), .20, .025)
        with self.assertRaisesRegex(ValueError, 'bad_tf'):
            transform([0, 0, 0], [0, 0, 0, 0])

    def test_no_fence(self):
        self.scan.ranges[:] = np.inf
        with self.assertRaisesRegex(ValueError, "weak_fence"):
            fence(self.scan, self.laser, .40)

    def test_encodings(self):
        m = NS(encoding="16UC1", width=1, height=2, step=4, is_bigendian=True,
               data=bytes.fromhex('0226ffff03e8ffff'))
        np.testing.assert_allclose(pixels(m, True), [[0.55], [1.]])
        m.encoding, m.data = "32FC1", np.array([.55, 1.], dtype=">f4").tobytes()
        np.testing.assert_allclose(pixels(m, True), [[0.55], [1.]])
        m.encoding, m.data = "bgr8", bytes(range(8))
        np.testing.assert_equal(pixels(m), [[[2, 1, 0]], [[6, 5, 4]]])

    def test_time(self):
        s = msg(0)
        s.time_increment, s.ranges = .001, [0]*101
        _, _, sc, cd = pair(s, [msg(0), msg(52_000_000)], [msg(56_000_000)])
        np.testing.assert_allclose([sc, cd], [2, 4])
        with self.assertRaisesRegex(ValueError, "missing_image"):
            pair(s, [], [])


if __name__ == "__main__":
    unittest.main()
