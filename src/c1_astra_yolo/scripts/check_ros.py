"""Run after colcon build and source install/setup.bash. No hardware is accessed."""
import os
import time

# Run on a reserved local demo domain, configurable by the caller.
os.environ['ROS_DOMAIN_ID'] = os.environ.get('CUP_TEST_DOMAIN', '87')
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy
from rclpy.executors import SingleThreadedExecutor
from c1_astra_yolo.sample_ros import Source, make_messages
from c1_astra_yolo.node import CupNode
from c1_astra_msgs.msg import CupGuidance
from sensor_msgs.msg import Image
from std_msgs.msg import String
import json


def main():
    rclpy.init(args=['--ros-args', '-p', 'simulated:=true'])
    executor = SingleThreadedExecutor()
    source = Source()
    node = CupNode()
    probe = rclpy.create_node('cup_smoke_test')
    messages = []
    pictures = []
    probe.create_subscription(CupGuidance,'/demo/cup/guidance', messages.append, 1)
    probe.create_subscription(Image,'/demo/cup/overlay',lambda img: pictures.append(img.width),1)
    reports = []
    probe.create_subscription(String, '/demo/cup/sync',
                              lambda msg: reports.append(json.loads(msg.data)), 1)
    for item in (source, node, probe):
        executor.add_node(item)

    def expect(why, timeout=12):
        messages.clear()
        limit = time.monotonic() + timeout
        while time.monotonic() < limit:
            executor.spin_once(timeout_sec=.05)
            for msg in messages:
                if msg.reason != why:
                    continue
                if not msg.simulated:
                    raise RuntimeError('Unexpected live data')
                if why == 'OK':
                    if not pictures:
                        continue
                    if (not msg.valid or msg.direction != 'FORWARD' or
                            abs(msg.range_m-1.2) > .005 or abs(msg.move_m-.3) > .005):
                        raise RuntimeError(str(msg))
                elif msg.valid or msg.direction != 'STOP' or msg.move_m != 0.:
                    raise RuntimeError(str(msg))
                print('PASS', why, msg.direction, round(msg.move_m, 3))
                return
        raise RuntimeError(f'Expected {why}. Last results: {[m.reason for m in messages[-8:]]}')

    def verify_rgb_only(reason):
        expect(reason)
        pictures.clear()
        reports.clear()
        messages.clear()
        limit = time.monotonic() + 10
        while time.monotonic() < limit:
            executor.spin_once(timeout_sec=.05)
            if any(m.valid or m.direction != 'STOP' or m.move_m != 0. for m in messages):
                raise RuntimeError('Unexpected motion during RGB-only test')
            if (len(pictures) >= 2 and messages and reports and
                    reports[-1].get('overlay_mode') == 'RGB_ONLY' and
                    'cup' in reports[-1].get('labels', [])):
                print('PASS live RGB, STOP,', reason)
                return
        raise RuntimeError('Missing RGB-only overlays or labels')

    try:
        expect('OK')
        for fault, why in [('mismatch','DEPTH_MISMATCH'),('missing','DEPTH_MISSING'),
                           ('wall','NO_CLUSTER'),('none','OK')]:
            source.messages = make_messages(fault)
            expect(why)
        # Keep the raw RGB stream live with a large clock skew. Then remove
        # both other sensors and both CameraInfo streams, without restarting the node.
        source.lags.update(rgb=640, depth=644)
        verify_rgb_only('OUT_OF_SYNC')
        source.messages = {'rgb': source.messages['rgb']}
        verify_rgb_only('WAIT_SCAN_DEPTH')
        source.timer.cancel()
        expect('WAIT_SCAN_RGB_DEPTH')
    finally:
        executor.shutdown()
        source.destroy_node()
        probe.destroy_node()
        node.close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
