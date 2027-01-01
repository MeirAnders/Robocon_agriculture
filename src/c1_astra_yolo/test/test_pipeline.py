from dataclasses import replace
from types import SimpleNamespace as NS
import math
import unittest

import numpy as np

from c1_astra_yolo import images
from c1_astra_yolo.check import run
from c1_astra_yolo.fusion import (Result, Target, Tracker, analyse, segments,
                                  depth_check)
from c1_astra_yolo.rig import Camera, optical_transform, from_tf, read_rig
from c1_astra_yolo.sample import scene
from c1_astra_yolo.settings import settings, share
from c1_astra_yolo.timing import Pairer, scan_midpoint, MS
from c1_astra_yolo.vision import Detector, Detection, black_mask, body_ratio
from c1_astra_yolo.view import draw

C = settings()


def hit(x, y=0):
    return Target(x, y, .9, .7, 5, .01)


def fused(*targets):
    return Result('MATCH', targets=list(targets))


class TestClock(unittest.TestCase):
    def setUp(self):
        self.m = Pairer(55, 32, 65)

    def put(self, k, stamp, at=100):
        self.m.add(k, stamp*MS, at*MS, None)

    def test_scan_midpoint_and_fallback(self):
        raw = NS(header=NS(stamp=NS(sec=2, nanosec=1000)), ranges=[1]*101,
                 time_increment=.001, scan_time=.2)
        self.assertEqual(scan_midpoint(raw), 2_050_001_000)
        raw.time_increment = 0.
        self.assertEqual(scan_midpoint(raw), 2_100_001_000)
        raw.scan_time = 0.
        with self.assertRaises(ValueError):
            scan_midpoint(raw)

    def test_delay_and_non_greedy_pair(self):
        self.put('scan', 100)
        self.put('rgb', 100)
        self.put('depth', 144)
        self.assertEqual(self.m.pop(120*MS), (None, ''))
        self.put('rgb', 120, 155)
        pair, problem = self.m.pop(165*MS)
        self.assertFalse(problem)
        self.assertEqual(pair.offsets_ms, (20,24))
        self.assertEqual(self.m.stats(180*MS)['paired_p95_ms'], [20,24])

    def test_never_reuse_rgb_or_depth(self):
        for k in ('scan', 'rgb', 'depth'):
            self.put(k, 100)
        self.assertIsNotNone(self.m.pop(200*MS)[0])
        self.put('scan', 121)
        self.put('rgb', 100)
        self.assertIsNone(self.m.pop(200*MS)[0])
        self.assertEqual(self.m.count['bad_or_old'], 1)

    def test_skew(self):
        for k, stamp in [('rgb',100), ('depth',133), ('scan',100)]:
            self.put(k, stamp)
        self.assertEqual(self.m.pop(200*MS)[1], 'OUT_OF_SYNC')

    def test_superseded_age_and_clock(self):
        self.put('scan', 90)
        for k in ('rgb','scan','depth'):
            self.put(k, 100)
        pair, _ = self.m.pop(190*MS)
        self.assertEqual(pair.scan.stamp, 100*MS)
        self.assertEqual(self.m.count['superseded'], 1)
        self.assertEqual(pair.age_error(10*MS, 190*MS, 350), 'CLOCK_FUTURE')
        self.assertEqual(pair.age_error(500*MS, 200*MS, 350), 'STALE')
        self.assertEqual(pair.age_error(200*MS, 500*MS, 350), 'STALE')
        self.assertFalse(pair.age_error(200*MS, 200*MS, 350))

    def test_buffer_bound_and_zero_stamps(self):
        for i in range(31):
            self.put('rgb', i)
        self.assertEqual(self.m.count['bad_or_old'], 1)
        self.assertEqual(self.m.count['overflow_rgb'], 10)
        self.assertEqual(len(self.m.buffers['rgb']), 20)


class TestImagesAndRig(unittest.TestCase):
    def test_rgb_padded(self):
        rgb = NS(height=1, width=1, step=4, encoding='rgb8', data=bytes([3,2,1,255]))
        self.assertEqual(images.bgr(rgb).tolist(), [[[1,2,3]]])
        rgb.step = 3
        with self.assertRaises(ValueError):
            images.bgr(rgb)

    def test_depth_big_endian_mm_and_float(self):
        raw = NS(height=1,width=1,step=2,is_bigendian=True,encoding='16UC1',
                 data=bytes([4,176]))
        self.assertAlmostEqual(images.metres(raw)[0,0], 1.2, places=5)
        raw.encoding, raw.step, raw.is_bigendian = '32FC1', 4, False
        raw.data = np.array([1.2], '<f4').tobytes()
        self.assertAlmostEqual(images.metres(raw)[0,0], 1.2, places=5)

    def test_frame_size_intrinsics(self):
        msg = NS(width=640,height=480,header=NS(frame_id='rgb'),roi=NS(x_offset=0,y_offset=0),
                 binning_x=0,binning_y=0,k=[0.]*9,d=[0.]*5,distortion_model='plumb_bob')
        for frame, shape, why in [('ir',(480,640),'INFO_FRAME'), ('rgb',(960,640),'INFO_SIZE'),
                                  ('rgb',(480,640),'BAD_INTRINSICS')]:
            with self.assertRaisesRegex(ValueError, why):
                Camera.from_info(msg,frame,shape,None)

    def test_optical_projection(self):
        _, _, _, (_, b) = scene()
        pixels, z = b.project([[1.2, .03, 0.], [1.2, .09, .02], [-.5,0.,0.]])
        np.testing.assert_allclose(pixels[0], [320,240])
        self.assertAlmostEqual(z[0], 1.18)
        self.assertLess(pixels[1,0], 320)
        self.assertLess(pixels[1,1], 240)
        self.assertTrue(np.isnan(pixels[2]).all())

    def test_yaw(self):
        rot, _ = optical_transform([0,0,0,0,0,90])
        np.testing.assert_allclose(rot @ np.array([0.,1.,0.]), [0.,0.,1.],atol=1e-6)

    def test_empty_calibration_rejected(self):
        with self.assertRaisesRegex(ValueError,'RIG_UNSET'):
            read_rig(share()/'config/rig.example.yaml')
        with self.assertRaises(ValueError):
            optical_transform([30,0,0,0,0,0])

    def test_tf_rotation(self):
        q = NS(x=0., y=0., z=math.sqrt(.5), w=math.sqrt(.5))
        rot, t = from_tf(NS(rotation=q, translation=NS(x=1., y=0., z=.3)))
        np.testing.assert_allclose(rot@[1.,0.,0.], [0.,1.,0.], atol=1e-6)
        np.testing.assert_allclose(t, [1.,0.,.3])


class FakeDetector:
    def detect(self, image, mask, regions):
        box = (275,360,430,550)
        return [Detection(box, .86, 'cup', body_ratio(mask, box))]


class TestPerception(unittest.TestCase):
    def setUp(self):
        self.rgb, self.depth, self.scan, self.cams = scene()
        self.detector = FakeDetector()

    def check(self):
        return analyse(self.rgb,self.depth,self.scan,self.cams,self.detector,C)

    def test_real_yolo_photo_and_range(self):
        run()

    def test_colour(self):
        self.assertTrue(black_mask(np.array([[[12,10,25]]], 'uint8'),C)[0,0])
        self.assertFalse(black_mask(np.array([[[90,0,0]]], 'uint8'),C)[0,0])
        self.rgb = np.full_like(self.rgb, 230)
        self.assertEqual(self.check().reason, 'NOT_BLACK')

    def test_no_registration_no_target(self):
        self.cams = None
        self.assertEqual(self.check().reason, 'RIG_UNSET')

    def test_projection_vertical_miss(self):
        self.cams[0].k[1,2] = 140.
        self.assertEqual(self.check().reason,'NO_BODY_HIT')

    def test_wall_speckle_and_nonfinite_ranges(self):
        arr = self.scan.ranges
        arr.fill(float('inf'))
        arr[357:364] = [0.,np.nan,1.2,1.2,99.,-1.,np.inf]
        self.assertEqual(segments(self.scan,C), [])
        self.assertEqual(self.check().reason, 'NO_CLUSTER')

    def test_seam_and_reversed_scans(self):
        for sign in (-1.,1.):
            arr = np.full(720, 2.5)
            arr[:4] = arr[-3:] = 1.2
            scan = replace(self.scan, ranges=arr, angle_min=0.,
                           angle_increment=sign*math.pi/360)
            groups = segments(scan,C)
            self.assertEqual(len(groups),1)
            self.assertEqual(len(groups[0]),7)

    def test_depth_never_blends_into_position(self):
        original = self.check().targets[0]
        self.depth += .04
        shifted = self.check().targets[0]
        self.assertEqual(shifted.distance,original.distance)
        self.assertGreater(shifted.depth_error,.035)

    def test_bearings_through_two_camera_projection(self):
        # Repeat the real YOLO photo with synthetic rigs rotated relative to the
        # laser. This checks the sign of the reported C1 bearing, not just a
        # hand-constructed Target object.
        net = Detector(share()/'models/yolox_nano.onnx', C)
        bases = [cam.transform for cam in self.cams]
        for angle, expected in [(-7., 'RIGHT'), (7., 'LEFT')]:
            a = math.radians(angle)
            rz = np.array([[math.cos(a),-math.sin(a),0.],
                           [math.sin(a),math.cos(a),0.], [0.,0.,1.]])
            cams = [replace(cam, transform=(rot@rz.T,t))
                    for cam,(rot,t) in zip(self.cams,bases)]
            scan = replace(self.scan, ranges=np.roll(self.scan.ranges, round(angle*2)))
            result = analyse(self.rgb,self.depth,scan,cams,net,C)
            action = Tracker(settings(lock_frames=1)).update(result, 100*MS)
            self.assertEqual(action.direction,expected)
            self.assertAlmostEqual(action.target.bearing,angle,places=2)
            self.assertEqual(action.move,0.)

    def test_compare_axial_depth_not_planar_range(self):
        d = np.full((40,40), 1.0)
        uv = np.array([[5,5],[9,5],[13,5]])
        self.assertEqual(depth_check(d,uv,np.ones(3),C)[2], '')
        self.assertEqual(depth_check(d,uv,np.full(3,math.sqrt(2)),C)[2], 'DEPTH_MISMATCH')

    def test_overlay(self):
        res = self.check()
        msg = Tracker(settings(lock_frames=1)).update(res, 100*MS)
        out = draw(self.rgb, res, msg, C, (2.,3.), True)
        self.assertEqual(out.shape, self.rgb.shape)
        self.assertTrue((out != self.rgb).any())


class TestTracking(unittest.TestCase):
    def test_left_right_forward_hold(self):
        for y, turn in [(.20,'LEFT'),(-.20,'RIGHT'),(0.,'FORWARD')]:
            cmd = Tracker(settings(lock_frames=1)).update(fused(hit(1.25,y)), 10)
            self.assertEqual(cmd.direction, turn)
            self.assertAlmostEqual(cmd.move,.35 if y == 0. else 0.)
        cmd = Tracker(settings(lock_frames=1)).update(fused(hit(.8)),10)
        self.assertEqual(cmd.direction,'HOLD')
        self.assertEqual(cmd.move,0.)

    def test_lost_stop_reconfirm(self):
        t = Tracker(C)
        for i in (1,2,3):
            a = t.update(fused(hit(1.4,.02*i)), i*100*MS)
            self.assertEqual(a.target is not None, i == 3)
        ident = a.track_id
        a = t.update(Result('NO_CUP'), 4*100*MS)
        self.assertIsNone(a.target)
        self.assertEqual(a.move,0.)
        self.assertEqual(t.update(fused(hit(1.4)), 5*100*MS).direction, 'STOP')
        for i in (6,7):
            a = t.update(fused(hit(1.38)), i*100*MS)
        self.assertEqual(a.track_id,ident)

    def test_no_jump_and_new_id(self):
        t = Tracker(settings(lock_frames=1))
        a = t.update(fused(hit(1.0)), 100*MS)
        self.assertEqual(t.update(fused(hit(2.0)), 200*MS).reason, 'TRACK_JUMP')
        b = t.update(fused(hit(2.0)), 900*MS)
        self.assertNotEqual(a.track_id,b.track_id)
        self.assertEqual(t.update(fused(hit(2.0)), 900*MS).reason, 'OLD_STAMP')

    def test_ambiguous(self):
        t = Tracker(C)
        self.assertEqual(t.update(fused(hit(1.05),hit(1.2)), 100*MS).reason, 'AMBIGUOUS')
        t.update(fused(hit(1.1)), 200*MS)
        self.assertEqual(t.update(fused(hit(1.2),hit(1.0)), 300*MS).reason, 'AMBIGUOUS')


if __name__ == '__main__':
    unittest.main()
