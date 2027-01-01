"""CUDA-free ROS 2 bridge. Sensor callback and watchdog do not wait for inference."""
from array import array
from concurrent.futures import ThreadPoolExecutor
import json
import time
import traceback

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from c1_astra_msgs.msg import CupGuidance

from .pipeline import evaluate, fill_guidance
from .fusion import Advice, Tracker
from .preview import Preview, detect_rgb
from .rig import Camera, from_tf, optical_transform, read_rig
from .sample import SAMPLE_FRAMES, SAMPLE_POSES
from .settings import defaults, settings, share
from .timing import ClockReport, Pairer, ns, scan_midpoint, MS
from .view import draw
from .vision import Detector


class CupNode(Node):
    def __init__(self):
        super().__init__('cup_tracker')
        params = {k: self.declare_parameter(k, v).value for k, v in defaults().items()}
        cfg = self.cfg = settings(**params)
        self.sim = self.declare_parameter('simulated', False).value
        rig_file = self.declare_parameter('rig_file', '').value
        self.tf_buffer = None
        self.rig = None
        if self.sim:
            self.rig = (SAMPLE_FRAMES, tuple(optical_transform(p) for p in SAMPLE_POSES))
        elif cfg.use_tf:
            if rig_file:
                raise ValueError('Select either use_tf or rig_file')
            from tf2_ros import Buffer, TransformListener
            self.tf_buffer = Buffer()
            self.listener = TransformListener(self.tf_buffer, self)
        else:
            self.rig = read_rig(rig_file)
            if self.rig is None:
                self.get_logger().warning('RIG_UNSET: preview only. Run rig_setup or use measured optical TFs.')
        self.matcher = self.make_pairer()
        self.clock_report = ClockReport()
        self.preview = Preview(cfg.preview_fps)
        self.rgb_task = self.rgb_frame = None
        self.preview_error = ''
        self.overlay_count = 0
        self.overlay_mode = 'WAIT_RGB'
        self.labels = []
        self.last_rgb_arrival = None
        model = share() / 'models/yolox_nano.onnx'
        # cv2.dnn.Net.setInput()/forward() mutate the net. Never share it between workers.
        self.rgb_detector = Detector(model, cfg) if cfg.overlay else None
        self.detector = Detector(model, cfg) if self.rig or self.tf_buffer is not None else None
        self.tracker = Tracker(cfg)
        self.infos = {'rgb': None, 'depth': None}
        self.task = self.current = self.last_good = None
        self.invalidated = False
        self.prev_ros = self.last_publish = 0
        self.last_result = 'WAIT_INPUT'
        self.frame = ''
        self.last_dt = None
        self.pool = ThreadPoolExecutor(max_workers=2, thread_name_prefix='yolox')
        base = '/demo/cup/' if self.sim else '/cup/'
        self.guidance = self.create_publisher(CupGuidance, base+'guidance', 1)
        self.point = self.create_publisher(PointStamped, base+'position', 1)
        self.debug = self.create_publisher(Image, base+'overlay', 1)
        self.stats = self.create_publisher(String, base+'sync', 1)
        for key, cls, topic in [('scan', LaserScan, cfg.scan_topic),
                                ('rgb', Image, cfg.rgb_topic), ('depth', Image, cfg.depth_topic),
                                ('rgb_info', CameraInfo, cfg.rgb_info_topic),
                                ('depth_info', CameraInfo, cfg.depth_info_topic)]:
            self.create_subscription(cls, '/demo/input/' + key if self.sim else topic,
                                     lambda m, k=key: self.receive(k, m), qos_profile_sensor_data)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.tick = self.create_timer(.015, self.loop, clock=steady)
        self.report = self.create_timer(1., self.publish_stats, clock=steady)
        self.get_logger().info('Advisory only. Output ' + base + 'guidance')

    def make_pairer(self):
        c = self.cfg
        return Pairer(c.scan_rgb_ms, c.rgb_depth_ms, c.wait_ms)

    def receive(self, key, msg):
        if key.endswith('_info'):
            self.infos[key[:-5]] = msg
            return
        arrival = time.monotonic_ns()
        rx = self.get_clock().now().nanoseconds
        raw = ns(msg.header.stamp)
        if key == 'rgb' and self.cfg.overlay:
            self.last_rgb_arrival = arrival
            self.preview.receive(msg, arrival)
        if key == 'scan':
            self.frame = msg.header.frame_id
            try:
                stamp = scan_midpoint(msg)
            except ValueError:
                self.clock_report.observe(key, raw, 0, rx)
                self.matcher.count['BAD_SCAN_TIME'] += 1
                self.matcher.last_problem = 'BAD_SCAN_TIME'
                return
        else:
            stamp = raw
        self.clock_report.observe(key, raw, stamp, rx)
        self.matcher.add(key, stamp, arrival, msg)

    def extrinsics(self, pair):
        frames = tuple(s.msg.header.frame_id for s in (pair.scan, pair.rgb, pair.depth))
        if any(not f for f in frames) or len(set(frames)) != 3:
            return None, 'BAD_FRAME'
        if self.rig is not None:
            return (self.rig[1], '') if self.rig[0] == frames else (None, 'RIG_FRAME')
        if self.tf_buffer is None:
            return None, 'RIG_UNSET'
        from tf2_ros import TransformException
        try:
            # This configuration is for rigid mounts only.
            values = [from_tf(self.tf_buffer.lookup_transform(
                name, frames[0], Time(nanoseconds=pair.scan.stamp)).transform)
                      for name in frames[1:]]
            return values, ''
        except (TransformException, ValueError) as e:
            self.get_logger().warning(str(e), throttle_duration_sec=3.)
            return None, 'NO_TF'

    def calibration_status(self, pair):
        # Check information without decoding either image or running a second network.
        for name, image in (('rgb', pair.rgb.msg), ('depth', pair.depth.msg)):
            try:
                Camera.from_info(self.infos[name], image.header.frame_id,
                                 (image.height, image.width), None)
            except ValueError as exc:
                return name.upper() + '_' + str(exc)
        return ''

    def publish(self, advice, pair=None):
        msg = CupGuidance()
        msg.header.stamp = (Time(nanoseconds=pair.scan.stamp).to_msg()
                            if pair else self.get_clock().now().to_msg())
        msg.header.frame_id = pair.scan.msg.header.frame_id if pair else self.frame
        fill_guidance(msg, advice, pair, self.sim, self.cfg.standoff_m)
        self.last_dt = [round(x, 2) for x in pair.offsets_ms] if pair else None
        if msg.valid:
            self.last_good = pair
        else:
            self.last_good = None
        self.guidance.publish(msg)
        if msg.valid:
            point = PointStamped()
            point.header = msg.header
            point.point.x, point.point.y = msg.x_m, msg.y_m
            self.point.publish(point)
        self.last_result = msg.reason
        self.last_publish = time.monotonic_ns()

    def stop(self, reason, pair=None):
        self.preview.select(False)
        self.publish(self.tracker.miss(reason), pair)

    def display(self, image, header, result, advice, offsets):
        # Only draw a C1 range when these exact image pixels passed the fusion pipeline.
        self.labels = [b.label for b in result.boxes if b.black >= self.cfg.min_black_fraction]
        self.overlay_mode = 'RGB_ONLY' if offsets is None else 'FUSED'
        if not self.cfg.overlay or not self.debug.get_subscription_count():
            return
        out = draw(image, result, advice, self.cfg, offsets, self.sim)
        msg = Image()
        msg.header = header
        msg.height, msg.width = out.shape[:2]
        msg.encoding = 'bgr8'
        msg.step = msg.width * 3
        msg.data = array('B', out.tobytes())
        self.debug.publish(msg)
        self.overlay_count += 1

    def preview_tick(self, wall):
        if not self.cfg.overlay:
            return
        if self.rgb_task is not None and self.rgb_task.done():
            frame, job = self.rgb_frame, self.rgb_task
            self.rgb_task = self.rgb_frame = None
            try:
                image, result = job.result()
            except Exception as exc:
                self.preview_error = str(exc)[:120]
                self.get_logger().error('RGB preview: ' + str(exc), throttle_duration_sec=2.)
            else:
                if self.preview.accept(frame):
                    self.preview_error = ''
                    self.display(image, frame.msg.header, result, Advice(self.last_result), None)
        if self.rgb_task is None:
            frame = self.preview.take(wall)
            if frame is not None:
                self.rgb_frame = frame
                self.rgb_task = self.pool.submit(detect_rgb, frame.msg, self.rgb_detector, self.cfg)
        if self.last_rgb_arrival is None or wall-self.last_rgb_arrival > self.cfg.max_age_ms*MS:
            self.overlay_mode = 'WAIT_RGB'
            self.labels = []

    def finish(self):
        pair, job = self.current, self.task
        self.current = self.task = None
        try:
            image, result = job.result()
        except Exception as exc:
            self.get_logger().error(traceback.format_exc(), throttle_duration_sec=2.)
            self.stop(str(exc) if isinstance(exc, ValueError) else 'PROCESSING_ERROR')
            return
        if self.invalidated:
            self.invalidated = False
            self.stop('CLOCK_RESET')
            return
        issue = pair.age_error(self.get_clock().now().nanoseconds, time.monotonic_ns(),
                               self.cfg.max_age_ms)
        if issue:
            self.stop(issue, pair)
            return
        advice = self.tracker.update(result, pair.scan.stamp)
        self.publish(advice, pair)
        self.preview.select(True)
        self.display(image, pair.rgb.msg.header, result, advice, pair.offsets_ms)

    def loop(self):
        wall = time.monotonic_ns()
        now = self.get_clock().now().nanoseconds
        if now < self.prev_ros:
            self.invalidated = self.task is not None
            self.matcher = self.make_pairer()
            self.clock_report = ClockReport()
            self.preview.reset()
            self.last_rgb_arrival = None
            self.tracker.reset()
            self.stop('CLOCK_RESET')
        self.prev_ros = now
        if self.task is not None and self.task.done():
            self.finish()
        if self.last_good and self.last_good.age_error(now, wall, self.cfg.max_age_ms):
            self.stop('STALE')
        if self.task is None:
            pair, problem = self.matcher.pop(wall)
            if problem:
                self.stop(problem)
            elif pair:
                age_error = pair.age_error(now, wall, self.cfg.max_age_ms)
                if age_error:
                    self.stop(age_error)
                else:
                    tf, problem = self.extrinsics(pair)
                    problem = self.calibration_status(pair) or problem
                    if problem:
                        self.stop(problem, pair)
                    else:
                        self.current = pair
                        self.task = self.pool.submit(evaluate, pair, tuple(self.infos.values()), tf,
                                                     '', self.detector, self.cfg)
        if self.last_good is None and wall-self.last_publish > 150 * MS:
            missing = [key for key in ('scan', 'rgb', 'depth') if key not in self.matcher.last_input
                       or wall - self.matcher.last_input[key] > self.cfg.max_age_ms * MS]
            if missing:
                self.stop('WAIT_' + '_'.join(missing).upper())
            elif self.task is not None and self.current.age_error(now, wall, self.cfg.max_age_ms):
                self.stop('STALE')
            elif self.task is None and self.matcher.last_problem in ('OLD_STAMP', 'BAD_SCAN_TIME'):
                self.stop(self.matcher.last_problem)
        self.preview_tick(wall)

    def publish_stats(self):
        obj = self.matcher.stats(time.monotonic_ns())
        obj.update(self.clock_report.stats())
        obj.update(result=self.last_result, dt_ms=self.last_dt, simulated=self.sim,
                   overlay_mode=self.overlay_mode, overlay_frames=self.overlay_count,
                   rgb_only_frames=self.preview.completed, labels=self.labels[:8],
                   preview_error=self.preview_error,
                   info_frames={k: v.header.frame_id if v is not None else ''
                                for k, v in self.infos.items()}, laser_frame=self.frame)
        msg = String()
        msg.data = json.dumps(obj, separators=(',', ':'))
        self.stats.publish(msg)
        ages = obj['stamp_age_p50_ms']
        signed = obj['signed_nearest_ms']
        ordered = [ages.get(name) for name in ('scan', 'rgb', 'depth')]
        self.get_logger().info(f"{self.overlay_mode} {self.labels[:3]} | {self.last_result}"
                               f" | paired {self.matcher.count['paired']}/{self.matcher.count['scan']}"
                               f" | signed_ms {signed} | age50_ms (scan,rgb,depth) {ordered}")

    def close(self):
        if rclpy.ok():
            self.stop('SHUTDOWN')
        self.pool.shutdown(wait=True, cancel_futures=True)
        self.destroy_node()


def main(args=None):
    from rclpy.executors import ExternalShutdownException
    rclpy.init(args=args)
    node = None
    try:
        node = CupNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.close()
        if rclpy.ok():
            rclpy.shutdown()
