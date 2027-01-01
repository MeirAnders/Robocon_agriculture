"""ROS Image payloads. Honour strides, encodings and depth byte order."""
import cv2
import numpy as np


def unpack(msg, dtype, channels):
    row = msg.width * channels
    if (msg.height <= 0 or msg.width <= 0 or msg.step < row * dtype.itemsize
            or len(msg.data) != msg.step * msg.height):
        raise ValueError('BAD_IMAGE_LAYOUT')
    return np.ndarray((msg.height, msg.width, channels), dtype=dtype, buffer=msg.data,
                      strides=(msg.step, channels*dtype.itemsize, dtype.itemsize))


def bgr(msg):
    enc = msg.encoding.lower()
    codes = {'rgb8': (3, cv2.COLOR_RGB2BGR), 'bgr8': (3, None),
             'bgra8': (4, cv2.COLOR_BGRA2BGR), 'rgba8': (4, cv2.COLOR_RGBA2BGR),
             'yuv422_yuy2': (2, cv2.COLOR_YUV2BGR_YUY2), 'yuv422': (2, cv2.COLOR_YUV2BGR_UYVY)}
    if enc not in codes:
        raise ValueError('RGB_ENCODING')
    channels, code = codes[enc]
    img = unpack(msg, np.dtype('u1'), channels)
    if enc in ('rgb8', 'rgba8'):
        return np.ascontiguousarray(img[:, :, 2::-1])
    if enc in ('bgr8', 'bgra8'):
        return np.ascontiguousarray(img[:, :, :3])
    if msg.width % 2:
        raise ValueError('BAD_YUV_WIDTH')
    return cv2.cvtColor(img, code)


def metres(msg):
    enc = msg.encoding.upper()
    if enc not in ('16UC1', '32FC1'):
        raise ValueError('DEPTH_ENCODING')
    order = '>' if msg.is_bigendian else '<'
    dtype = np.dtype(order + ('u2' if enc == '16UC1' else 'f4'))
    raw = unpack(msg, dtype, 1)[:, :, 0]
    values = raw.astype(np.float32, copy=False)
    return values * np.float32(.001) if enc == '16UC1' else values
