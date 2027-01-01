from pathlib import Path
from types import SimpleNamespace
import yaml


def share():
    # A source checkout / colcon --symlink-install or a normal installed ROS package.
    root = Path(__file__).resolve().parents[1]
    if (root / 'models' / 'yolox_nano.onnx').is_file():
        return root
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('c1_astra_yolo'))


def defaults():
    with (share() / 'config' / 'tracker.yaml').open(encoding='utf-8') as f:
        return yaml.safe_load(f)['/**']['ros__parameters']


def settings(**params):
    c = SimpleNamespace(**{**defaults(), **params})
    if not (0 < c.preview_fps <= 60 and 0 < c.confidence <= 1 and 0 < c.min_black_fraction <= 1
            and 0 < c.max_brightness <= 255 and 0 <= c.max_chroma <= 255
            and 0 < c.scan_rgb_ms < c.max_age_ms and 0 < c.rgb_depth_ms < c.max_age_ms
            and 0 <= c.wait_ms < c.max_age_ms and 0 < c.min_width < c.max_width
            and 0 < c.min_range <= c.standoff_m <= c.max_range
            and 0 <= c.hold_band_m < c.standoff_m
            and 0 < c.turn_deadband_deg < 90 and 0 < c.min_hits and 0 < c.lock_frames
            and c.forget_s > 0 and c.max_speed > 0 and 0 < c.depth_tolerance
            and c.cluster_jump > 0 and c.zoom_crops >= 0 and c.cv_threads > 0):
        raise ValueError('Invalid tracker parameters')
    return c
