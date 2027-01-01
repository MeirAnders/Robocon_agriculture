"""Run genuine YOLO and the numerical pipeline without ROS or attached hardware."""
from dataclasses import replace
import math
import numpy as np

from .fusion import Tracker, analyse
from .sample import scene
from .settings import share, settings
from .vision import Detector


def run():
    cfg = settings()
    net = Detector(share() / 'models/yolox_nano.onnx', cfg)
    img, depth, sweep, cams = scene()
    result = analyse(img, depth, sweep, cams, net, cfg)
    if len(result.targets) != 1:
        raise RuntimeError(f'Expected a single black cup. Got {result.reason}, {result.boxes}')
    tracker = Tracker(cfg)
    for n in range(cfg.lock_frames):
        command = tracker.update(result, (10+n)*100_000_000)
        if n < cfg.lock_frames - 1 and command.direction != 'STOP':
            raise RuntimeError('Premature output')
    obj = command.target
    if (obj is None or command.direction != 'FORWARD' or abs(obj.distance - 1.2) > .005
            or abs(command.move - .3) > .005 or abs(obj.bearing) > .1):
        raise RuntimeError(f'Unexpected guidance {command}')
    print(f'YOLOX cup={obj.score:.3f} black={obj.black:.3f} C1 hits={obj.hits} '
          f'angle={obj.bearing:.2f} deg range={obj.distance:.3f} m '
          f'{command.direction} {command.move:.3f} m')
    trials = [
        ('missing depth', np.zeros_like(depth), sweep, 'DEPTH_MISSING'),
        ('background depth', depth + .4, sweep, 'DEPTH_MISMATCH'),
        ('wall only', depth, replace(sweep, ranges=np.full(721, 2.18)), 'NO_CLUSTER'),
    ]
    for title, d, s, why in trials:
        result = analyse(img, d, s, cams, net, cfg)
        decision = tracker.update(result, 2_000_000_000)
        if decision.reason != why or decision.direction != 'STOP':
            raise RuntimeError(f'{title}: expected {why}, got {decision}')
        print(f'{title}: STOP / {why}')
    print('PASS: photo with simulated range data only. No ROS or hardware needed.')


def main():
    run()


if __name__ == '__main__':
    main()
