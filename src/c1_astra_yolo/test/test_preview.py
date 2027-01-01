"""Offline regression coverage for the RGB display and timing diagnostics."""
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np

from c1_astra_yolo.fusion import Advice
from c1_astra_yolo.preview import Preview, detect_rgb
from c1_astra_yolo.sample import scene
from c1_astra_yolo.settings import settings, share
from c1_astra_yolo.timing import ClockReport, MS, Pairer
from c1_astra_yolo.view import draw
from c1_astra_yolo.vision import Detector, black_mask


class TestTimes(unittest.TestCase):
    def test_signed_offset(self):
        # Same absolute skew, opposite diagnosis. Preserve the original rejection.
        for sign in (1, -1):
            m = Pairer(55,32,65)
            m.add('scan',2000*MS,0,1)
            m.add('rgb',(2000-sign*589)*MS,0,2)
            m.add('depth',(2000-sign*589+5)*MS,0,3)
            self.assertEqual(m.pop(70*MS), (None, 'OUT_OF_SYNC'))
            report = m.stats(70*MS)
            self.assertEqual(report['nearest_ms'], [589.,5.])
            self.assertEqual(report['signed_nearest_ms'], [sign*589.,-5.])
            self.assertEqual(report['counts']['paired'], 0)

    def test_original_limits_and_defaults(self):
        cfg = settings()
        self.assertEqual((cfg.scan_rgb_ms, cfg.rgb_depth_ms, cfg.max_age_ms), (55.,32.,350.))
        self.assertTrue(cfg.allow_bottle)
        for x,y,accepted in [(55,32,True),(56,32,False),(55,33,False)]:
            m = Pairer(cfg.scan_rgb_ms, cfg.rgb_depth_ms, cfg.wait_ms)
            for key,t in [('scan',1000), ('rgb',1000+x), ('depth',1000+x+y)]:
                m.add(key,t*MS,0,None)
            self.assertEqual(m.pop(66*MS)[0] is not None, accepted)

    def test_receipt_minus_stamp(self):
        d = ClockReport()
        d.observe('scan', 500*MS, 550*MS, 600*MS)
        d.observe('depth', 690*MS, 690*MS, 610*MS)
        for age in (650, 600, 1000):
            d.observe('rgb',1000*MS,1000*MS,(1000+age)*MS)
        r = d.stats()
        self.assertEqual(r['stamp_age_p50_ms'], dict(scan=50.,depth=-80.,rgb=650.))
        self.assertEqual(r['header_age_ms']['scan'],100.)
        self.assertEqual(r['scan_midpoint_offset_ms'],50.)
        self.assertEqual(r['nonincreasing_stamps']['rgb'],2)
        d.observe('depth',0,0,2000*MS)
        self.assertEqual(d.stats()['invalid_stamps']['depth'],1)


class TestPreview(unittest.TestCase):
    def setUp(self):
        self.cfg = settings()
        self.queue = Preview(self.cfg.preview_fps)
        self.net = Detector(share()/'models/yolox_nano.onnx', self.cfg)

    def test_rgb_without_header_or_other_inputs(self):
        color = scene()[0]
        msg = NS(height=color.shape[0],width=color.shape[1],step=color.strides[0],
                 encoding='bgr8',data=color.tobytes())
        self.queue.receive(msg,10*MS)
        frame = self.queue.take(12*MS)
        image, result = detect_rgb(frame.msg,self.net,self.cfg)
        self.assertTrue(self.queue.accept(frame))
        self.assertIn('cup',[b.label for b in result.boxes])
        self.assertFalse(result.targets)
        self.assertFalse(result.accepted)
        decision = Advice('OUT_OF_SYNC')
        out = draw(image,result,decision,self.cfg,None,False)
        self.assertEqual(out.shape,color.shape)
        self.assertTrue(np.any(out[65:] != color[65:]))
        self.assertEqual((decision.direction, decision.move),('STOP',0.))

    def test_keep_newest_only(self):
        self.queue.receive(1,0)
        self.queue.take(0)
        for i in (2,3,4):
            self.queue.receive(i,i*MS)
        self.assertIsNone(self.queue.take(95*MS))
        self.assertEqual(self.queue.take(101*MS).msg,4)
        self.assertEqual(self.queue.replaced,2)

    def test_do_not_overlay_an_old_job(self):
        self.queue.receive(1,0)
        frame = self.queue.take(1)
        self.queue.select(True)
        self.assertFalse(self.queue.accept(frame))
        self.queue.receive(2,100*MS)
        self.assertIsNone(self.queue.take(110*MS))
        self.queue.select(False)
        self.assertFalse(self.queue.accept(frame))
        self.queue.receive(3,130*MS)
        fresh = self.queue.take(131*MS)
        self.assertTrue(self.queue.accept(fresh))
        self.queue.reset()
        self.assertFalse(self.queue.accept(fresh))

    def test_center_retry_maps_box_back_to_original_frame(self):
        image = np.zeros((480,640,3),'uint8')
        mask = black_mask(image,self.cfg)
        with patch.object(self.net, '_view', side_effect=[
                [], [((225.,88.,306.,420.),.6,'bottle')]]) as view:
            boxes = self.net.detect(image,mask)
        self.assertEqual(view.call_count,2)
        self.assertEqual(view.call_args.args[0].shape, (480,480,3))
        self.assertEqual(view.call_args.args[1:],(80,0))
        self.assertEqual((boxes[0].label,boxes[0].black),('bottle',1.0))

    def test_both_classes_and_opt_out(self):
        image = np.zeros((416,416,3),'uint8')
        out = np.zeros((1,3549,85),'float32')
        for col, label in [(10,39),(27,41)]:
            row = out[0, 20*52+col]
            row[2:4] = 2.0
            row[4] = .9
            row[5+label] = .8
        with patch.object(self.net,'net') as net:
            net.forward.return_value = out
            self.assertEqual(set(c for _,_,c in self.net._view(image,0,0)),{'cup','bottle'})
            self.net.cfg.allow_bottle = False
            self.assertEqual(set(c for _,_,c in self.net._view(image,0,0)),{'cup'})
