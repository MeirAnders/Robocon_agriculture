"""Isolated demonstration input topics. Never publish on hardware topics or /tf."""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan

from .sample import scene, SAMPLE_FRAMES
from .timing import MS


def make_image(array, frame, encoding):
    msg = Image()
    msg.header.frame_id = frame
    msg.height, msg.width = array.shape[:2]
    msg.encoding = encoding
    msg.step = array.strides[0]
    msg.data.frombytes(array.tobytes())
    return msg


def make_info(cam, frame):
    info = CameraInfo()
    info.header.frame_id = frame
    info.width, info.height = cam.width, cam.height
    info.distortion_model = 'plumb_bob'
    info.k = cam.k.ravel().tolist()
    info.r = np.eye(3).ravel().tolist()
    info.p = np.column_stack([cam.k, np.zeros(3)]).ravel().tolist()
    info.d = cam.d.tolist()
    return info


def make_messages(fault):
    img, depth, sweep, cams = scene()
    if fault == 'missing':
        depth.fill(0.)
    elif fault == 'mismatch':
        depth += .4
    elif fault == 'wall':
        sweep.ranges.fill(2.18)
    elif fault not in ('none', 'skew', 'lag', 'rgb'):
        raise ValueError('sample_fault must be none, missing, mismatch, wall, skew, lag or rgb')
    laser, color, dep = SAMPLE_FRAMES
    scan = LaserScan()
    scan.header.frame_id = laser
    scan.angle_min = -math.pi
    scan.angle_max = math.pi
    scan.angle_increment = float(sweep.angle_increment)
    scan.scan_time = .1
    scan.time_increment = .1 / (len(sweep.ranges) - 1)
    scan.range_min, scan.range_max = sweep.range_min, sweep.range_max
    scan.ranges = sweep.ranges.tolist()
    return {'rgb_info': make_info(cams[0], color), 'depth_info': make_info(cams[1], dep),
            'rgb': make_image(img, color, 'bgr8'),
            'depth': make_image(np.rint(1000*depth).astype('<u2'), dep, '16UC1'),
            'scan': scan}


class Source(Node):
    def __init__(self):
        super().__init__('cup_sample_sensors')
        fault = self.declare_parameter('sample_fault', 'none').value
        self.messages = make_messages(fault)
        if fault == 'rgb':
            self.messages = {'rgb': self.messages['rgb']}
        self.out = {k: self.create_publisher(type(m), '/demo/input/'+k, qos_profile_sensor_data)
                    for k, m in self.messages.items()}
        self.lags = {'rgb': 45, 'depth': 48 if fault != 'skew' else 95, 'scan': 100}
        if fault == 'lag':
            self.lags.update(rgb=640, depth=644)
        self.timer = self.create_timer(.1, self.emit)
        self.get_logger().info('SIM: fixed mug photograph + synthetic depth and scan. Fault: ' + fault)

    def emit(self):
        now = self.get_clock().now().nanoseconds
        for key, msg in self.messages.items():
            lag = self.lags[key.split('_')[0]]
            msg.header.stamp = Time(nanoseconds=now - lag * MS).to_msg()
            self.out[key].publish(msg)


def main(args=None):
    from rclpy.executors import ExternalShutdownException
    rclpy.init(args=args)
    node = Source()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
