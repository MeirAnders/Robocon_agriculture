"""An actual photograph and simulated laser/depth, never a hardware calibration."""
import cv2
import numpy as np

from .fusion import Sweep
from .rig import Camera, optical_transform
from .settings import share

SAMPLE_FRAMES = ('sample_laser', 'sample_rgb_optical', 'sample_depth_optical')
SAMPLE_POSES = ([0., .0, .0, .0, .0, .0], [.02, .03, .0, .0, .0, .0])


def scene():
    photo = cv2.imread(str(share() / 'sample' / 'black_mug.jpg'))
    if photo is None or photo.shape != (960, 640, 3):
        raise RuntimeError('Sample photograph missing')
    # A fixed in-view cup with 1.20 m front surface. Different optical centres
    # and image sizes make incorrect same-index depth sampling fail the test.
    a = Camera(640, 960, np.array([[1500.,0,340], [0,1500.,452], [0,0,1.]]),
               np.zeros(5), optical_transform(SAMPLE_POSES[0]))
    b = Camera(640, 480, np.array([[570.,0,320], [0,570.,240], [0,0,1.]]),
               np.zeros(5), optical_transform(SAMPLE_POSES[1]))
    depth = np.full((480,640), 2.16, np.float32)
    depth[205:275, 313:356] = 1.18
    rng = np.full(721, 2.18)
    rng[357:364] = 1.2
    scan = Sweep(rng, -np.pi, np.pi/360, .05, 12.)
    return photo, depth, scan, (a,b)
