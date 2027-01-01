"""Rigid extrinsics, in forward/left/up and ROS optical coordinates."""
import argparse
from dataclasses import dataclass
from math import sin, cos
from pathlib import Path

import cv2
import numpy as np
import yaml


def optical_transform(pose):
    """Input is an optical centre with a forward-left-up orientation in laser."""
    if len(pose) != 6 or not all(isinstance(v, (int, float)) and
                                 not isinstance(v, bool) for v in pose):
        raise ValueError('BAD_POSE')
    if not np.isfinite(pose).all() or max(abs(x) for x in pose[:3]) > 5:
        raise ValueError('BAD_POSE_UNITS')
    r, p, y = np.deg2rad(pose[3:])
    rx = np.array([[1, 0, 0], [0, cos(r), -sin(r)], [0, sin(r), cos(r)]])
    ry = np.array([[cos(p), 0, sin(p)], [0, 1, 0], [-sin(p), 0, cos(p)]])
    rz = np.array([[cos(y), -sin(y), 0], [sin(y), cos(y), 0], [0, 0, 1]])
    basis = np.array([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]])
    rot = basis @ (rz @ ry @ rx).T
    return rot, -rot @ np.array(pose[:3])


def from_tf(tf):
    q = tf.rotation
    t = tf.translation
    norm = np.linalg.norm([q.x, q.y, q.z, q.w])
    if not 0.99 < norm < 1.01:
        raise ValueError('BAD_QUATERNION')
    x, y, z, w = np.array([q.x, q.y, q.z, q.w]) / norm
    rot = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                    [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                    [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    return rot, np.array([t.x, t.y, t.z], dtype=float)


@dataclass
class Camera:
    width: int
    height: int
    k: np.ndarray
    d: np.ndarray
    transform: tuple

    @classmethod
    def from_info(cls, info, frame, shape, transform):
        if info is None:
            raise ValueError('NO_INFO')
        if not frame or frame != info.header.frame_id:
            raise ValueError('INFO_FRAME')
        if shape[:2] != (info.height, info.width):
            raise ValueError('INFO_SIZE')
        if info.binning_x > 1 or info.binning_y > 1 or info.roi.x_offset or info.roi.y_offset:
            raise ValueError('CROPPED_INFO')
        k = np.asarray(info.k, dtype=np.float64).reshape(3, 3)
        d = np.asarray(info.d, dtype=np.float64)
        if (not np.isfinite(k).all() or not np.isfinite(d).all() or
                k[0, 0] <= 0 or k[1, 1] <= 0 or abs(k[2, 2] - 1) > 1e-5 or
                not 0 < k[0, 2] < info.width or not 0 < k[1, 2] < info.height):
            raise ValueError('BAD_INTRINSICS')
        if (info.distortion_model not in ('plumb_bob', 'rational_polynomial', '')
                or len(d) not in (0, 4, 5, 8, 12, 14)):
            raise ValueError('BAD_DISTORTION')
        return cls(info.width, info.height, k, d, transform)

    def project(self, points):
        """Project laser points into a raw/distorted image, retaining optical Z."""
        rot, trans = self.transform
        xyz = np.asarray(points, dtype=float) @ rot.T + trans
        pixels = np.full((len(xyz), 2), np.nan)
        front = np.isfinite(xyz).all(axis=1) & (xyz[:, 2] > 0.05)
        # Suppress spurious polynomial projections far outside the camera cone.
        front &= (np.max(np.abs(xyz[:, :2]), axis=1) < 1.5 * xyz[:, 2])
        if front.any():
            zero = np.zeros(3)
            pixels[front] = cv2.projectPoints(xyz[front], zero, zero, self.k,
                                              self.d if self.d.size else None)[0].reshape(-1, 2)
        return pixels, xyz[:, 2]


def read_rig(path):
    if not path:
        return None
    with Path(path).expanduser().open(encoding='utf-8') as f:
        rig = yaml.safe_load(f)
    if not isinstance(rig, dict) or rig.get('measured') is not True:
        raise ValueError('RIG_UNSET')
    frames = tuple(rig[k + '_frame'] for k in ('laser', 'rgb', 'depth'))
    if len(set(frames)) != 3 or not all(isinstance(f, str) and f.strip() for f in frames):
        raise ValueError('RIG_FRAMES')
    return frames, tuple(optical_transform(rig[k + '_pose']) for k in ('rgb', 'depth'))


def main():
    ap = argparse.ArgumentParser(description='保存实测位姿，无自动标定或 TF 发布')
    ap.add_argument('--out', default='~/cup_rig.yaml')
    args = ap.parse_args()
    cfg = {'measured': True}
    print('请以实测为准。雷达中心是原点，输入必须与各消息 header.frame_id 一致。')
    for key, default in [('laser', 'laser'), ('rgb', 'astra_rgb_optical_frame'),
                         ('depth', 'camera_depth_optical_frame')]:
        cfg[key + '_frame'] = input(f'{key} frame [{default}]: ').strip() or default
    print('每行依次输入 前、左、上（毫米），roll、下俯角、左偏角（度）。反向为负。')
    for key in ('rgb', 'depth'):
        a = [float(x) for x in input(f'{key} 光心六个数字，用空格分隔: ').split()]
        pose = [x * .001 for x in a[:3]] + a[3:]
        optical_transform(pose)
        cfg[key + '_pose'] = pose
    path = Path(args.out).expanduser()
    with path.open('x', encoding='utf-8') as f:
        yaml.safe_dump(cfg, f, sort_keys=False)
    print('已保存', path, '。请先核对叠加图与独立尺量结果。')
