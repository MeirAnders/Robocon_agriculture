"""Boundary with ROS messages, also exercised with Humble CDR buffers."""
from . import images
from .fusion import Sweep, analyse
from .rig import Camera


def evaluate(pair, infos, transforms, issue, detector, cfg):
    rgb = images.bgr(pair.rgb.msg)
    depth = images.metres(pair.depth.msg)
    cams = []
    # Validate calibration even in preview, so a missing K is visible before the rig is ready.
    for i, (name, stream, image) in enumerate([('RGB', pair.rgb, rgb), ('DEPTH', pair.depth, depth)]):
        try:
            cams.append(Camera.from_info(infos[i], stream.msg.header.frame_id,
                                         image.shape, transforms[i] if transforms else None))
        except ValueError as exc:
            issue = name + '_' + str(exc)
            break
    msg = pair.scan.msg
    sweep = Sweep(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)
    return rgb, analyse(rgb, depth, sweep, None if issue else cams, detector, cfg, issue)


def fill_guidance(msg, advice, pair, simulated, standoff):
    msg.simulated = simulated
    msg.valid = advice.target is not None
    msg.reason, msg.direction = advice.reason, advice.direction
    msg.standoff_m = float(standoff)
    if pair:
        msg.scan_rgb_ms, msg.rgb_depth_ms = pair.offsets_ms
    if msg.valid:
        target = advice.target
        msg.track_id = advice.track_id
        msg.range_m, msg.bearing_deg = target.distance, target.bearing
        msg.x_m, msg.y_m = target.x, target.y
        msg.range_error_m, msg.move_m = advice.error, advice.move
        msg.score, msg.black_fraction = target.score, target.black
        msg.lidar_hits, msg.depth_error_m = target.hits, target.depth_error
