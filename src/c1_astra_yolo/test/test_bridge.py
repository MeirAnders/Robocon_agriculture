"""Run the tracker callbacks without DDS, with a virtual clock and actual OpenCV.
The ROS-native exchange is covered separately by scripts/check_ros.py on Humble.
"""
from array import array
import importlib.util
import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from c1_astra_yolo.timing import MS


def fake_time(nanoseconds):
    def as_msg():
        secs, nanos = divmod(nanoseconds, 10**9)
        return NS(sec=secs, nanosec=nanos)
    return NS(nanoseconds=nanoseconds, to_msg=as_msg)


class Message:
    def __init__(self):
        self.header = NS(frame_id='',stamp=fake_time(0).to_msg())
        self.data = array('B')
        self.point = NS(x=0., y=0., z=0.)
        self.roi = NS(x_offset=0, y_offset=0)
        self.binning_x = self.binning_y = 0
        self.range_m = self.move_m = 0.
        self.is_bigendian = False


class Transport:
    def __init__(self, name):
        self.now = 10**10
        self.sent = {}
        self.inputs = {}

    def get_clock(self):
        return NS(now=lambda: fake_time(self.now))

    def get_logger(self):
        return NS(warning=lambda *a,**k: None, info=lambda *a: None,
                  error=lambda *a,**k: self.errors.append(a))

    def declare_parameter(self, key, default):
        return NS(value=True if key == 'simulated' else default)

    def create_publisher(self, cls, name, qos):
        self.sent[name] = []
        return NS(publish=self.sent[name].append, get_subscription_count=lambda: 1)

    def create_subscription(self, cls, name, callback, qos):
        self.inputs[name] = callback

    def create_timer(self, *args, **kwargs):
        pass

    def destroy_node(self):
        pass


def load(name):
    path = Path(__file__).resolve().parents[1]/'c1_astra_yolo'/(name+'.py')
    spec = importlib.util.spec_from_file_location('c1_astra_yolo.'+name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class TestBridge(unittest.TestCase):
    def setUp(self):
        types = NS(Image=Message,CameraInfo=Message,LaserScan=Message,String=Message,
                   PointStamped=Message,CupGuidance=Message)
        stub = {'rclpy':NS(ok=lambda:False), 'rclpy.clock':NS(Clock=lambda **kw:None,
                ClockType=NS(STEADY_TIME=1)), 'rclpy.node':NS(Node=Transport),
                'rclpy.qos':NS(qos_profile_sensor_data=0), 'rclpy.time':NS(Time=fake_time)}
        for key in ('geometry_msgs','std_msgs','sensor_msgs','c1_astra_msgs'):
            stub[key+'.msg'] = types
        with patch.dict(sys.modules,stub):
            bridge = load('node')
            self.messages = load('sample_ros').make_messages('none')
            node = self.node = bridge.CupNode()
            bridge.time = NS(monotonic_ns=lambda: node.now)
        self.node.errors = []
        self.addCleanup(self.node.close)

    def send(self, streams, lag_ms=0):
        node = self.node
        for key in streams:
            msg = self.messages[key]
            delay = {'scan':100, 'rgb':45+lag_ms, 'depth':48+lag_ms}[key.split('_')[0]]
            msg.header.stamp = fake_time(node.now-delay*MS).to_msg()
            node.inputs['/demo/input/'+key](msg)
        node.now += 70*MS
        node.loop()
        for task in (node.task, node.rgb_task):
            if task is not None:
                task.result(timeout=12)
        node.now += 10*MS
        node.loop()
        node.publish_stats()
        node.now += 20*MS
        self.assertEqual(node.errors, [])
        return json.loads(node.sent['/demo/cup/sync'][-1].data)

    def assert_preview_stop(self, report):
        self.assertEqual(report['overlay_mode'],'RGB_ONLY')
        self.assertIn('cup',report['labels'])
        self.assertGreater(report['overlay_frames'],0)
        self.assertEqual(self.node.sent['/demo/cup/overlay'][-1].header.frame_id,'sample_rgb_optical')
        self.assertFalse(self.node.sent['/demo/cup/position'])
        for msg in self.node.sent['/demo/cup/guidance']:
            self.assertEqual((msg.direction,msg.valid,msg.move_m,msg.range_m),('STOP',False,0.,0.))

    def test_rgb_only_no_camera_info(self):
        for _ in range(4):
            r = self.send(['rgb'])
        self.assert_preview_stop(r)
        self.assertEqual(r['result'],'WAIT_SCAN_DEPTH')
        self.assertGreaterEqual(r['overlay_frames'],3)

    def test_large_skew_no_motion_still_displays(self):
        for _ in range(5):
            r = self.send(self.messages,595)
        self.assert_preview_stop(r)
        self.assertEqual(r['result'],'OUT_OF_SYNC')
        self.assertEqual(r['counts']['paired'],0)
        self.assertEqual(r['signed_nearest_ms'],[590.,3.])
        self.assertEqual(r['stamp_age_p50_ms'],dict(scan=50.,rgb=640.,depth=643.))

    def test_unset_rig_with_valid_timing(self):
        self.node.rig = None
        r = self.send(self.messages)
        self.assertEqual(r['result'],'RIG_UNSET')
        self.assert_preview_stop(r)

    def test_loss_reverts_to_preview_after_good_range(self):
        for _ in range(4):
            r = self.send(self.messages)
        self.assertEqual(r['result'],'OK')
        self.assertEqual(r['overlay_mode'],'FUSED')
        self.assertTrue(self.node.sent['/demo/cup/guidance'][-1].valid)
        points = len(self.node.sent['/demo/cup/position'])
        for _ in range(7):
            r = self.send(['rgb'])
        self.assertEqual(r['overlay_mode'],'RGB_ONLY')
        self.assertEqual(r['result'],'WAIT_SCAN_DEPTH')
        self.assertEqual(self.node.sent['/demo/cup/guidance'][-1].direction,'STOP')
        self.assertEqual(len(self.node.sent['/demo/cup/position']),points)
