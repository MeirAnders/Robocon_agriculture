"""Optional ROS 2 Humble serialization test. Does not need a ROS daemon."""
from pathlib import Path
import unittest

import numpy as np
try:
    from rosbags.typesys import get_typestore, Stores, get_types_from_msg
except ImportError:
    get_typestore = None

from c1_astra_yolo.fusion import Tracker
from c1_astra_yolo.pipeline import evaluate, fill_guidance
from c1_astra_yolo.sample import scene, SAMPLE_FRAMES
from c1_astra_yolo.settings import settings, share
from c1_astra_yolo.timing import Pairer, scan_midpoint, MS, ns
from c1_astra_yolo.vision import Detector


@unittest.skipUnless(get_typestore, 'Optional rosbags==0.9.23 is not installed')
class TestCdr(unittest.TestCase):
    def test_sensor_to_guidance_roundtrip(self):
        store = get_typestore(Stores.ROS2_HUMBLE)
        custom = 'c1_astra_msgs/msg/CupGuidance'
        src = Path(__file__).resolve().parents[2] / 'c1_astra_msgs' / 'msg' / 'CupGuidance.msg'
        store.register(get_types_from_msg(src.read_text(encoding='utf-8'), custom))

        def wire(msg):
            kind = msg.__msgtype__
            return store.deserialize_cdr(store.serialize_cdr(msg,kind), kind)

        def header(ms, name):
            stamp = store.types['builtin_interfaces/msg/Time'](1, ms*MS)
            return store.types['std_msgs/msg/Header'](stamp,name)

        color, z, scan, cams = scene()
        laser, rgb, depth = SAMPLE_FRAMES
        ls = wire(store.types['sensor_msgs/msg/LaserScan'](
            header(100,laser), scan.angle_min, np.pi, scan.angle_increment, .1/720, .1,
            scan.range_min, scan.range_max, scan.ranges.astype('float32'), np.array([], 'float32')))
        images, infos = [], []
        for cam, plane, enc, frame, stamp in [
                (cams[0], color, 'bgr8', rgb, 155),
                (cams[1], np.rint(1000*z).astype('<u2'), '16UC1', depth, 152)]:
            hdr = header(stamp, frame)
            msg = store.types['sensor_msgs/msg/Image'](
                hdr,cam.height,cam.width,enc,0,plane.strides[0],plane.view('uint8').ravel())
            images.append(wire(msg))
            roi = store.types['sensor_msgs/msg/RegionOfInterest'](0,0,0,0,False)
            infos.append(wire(store.types['sensor_msgs/msg/CameraInfo'](
                hdr,cam.height,cam.width,'plumb_bob',cam.d,cam.k.ravel(),np.eye(3).ravel(),
                np.column_stack([cam.k,np.zeros(3)]).ravel(),0,0,roi)))
        cfg = settings(lock_frames=1)
        matcher = Pairer(cfg.scan_rgb_ms, cfg.rgb_depth_ms, cfg.wait_ms)
        matcher.add('scan',scan_midpoint(ls),1200*MS,ls)
        for key,msg in zip(('rgb','depth'),images):
            matcher.add(key,ns(msg.header.stamp),1220*MS,msg)
        pair, err = matcher.pop(1270*MS)
        self.assertFalse(err)
        detector = Detector(share()/'models/yolox_nano.onnx',cfg)
        _, res = evaluate(pair,infos,[c.transform for c in cams],'',detector,cfg)
        action = Tracker(cfg).update(res,pair.scan.stamp)
        from dataclasses import fields
        kwargs = {f.name: 0 for f in fields(store.types[custom]) if not f.name.startswith('_')}
        kwargs['header'] = header(150,laser)
        guidance = store.types[custom](**kwargs)
        fill_guidance(guidance,action,pair,True,cfg.standoff_m)
        receive = wire(guidance)
        self.assertTrue(receive.simulated and receive.valid)
        self.assertAlmostEqual(receive.range_m,1.2,places=3)
        self.assertAlmostEqual(receive.scan_rgb_ms,5.,places=2)
        self.assertEqual(receive.direction,'FORWARD')
        self.assertAlmostEqual(receive.move_m,.30,places=3)
        self.assertEqual(receive.header.frame_id,laser)
        infos[0].k = np.zeros(9)
        _, rejected = evaluate(pair,infos,[c.transform for c in cams],'',detector,cfg)
        self.assertEqual(rejected.reason, 'RGB_BAD_INTRINSICS')
