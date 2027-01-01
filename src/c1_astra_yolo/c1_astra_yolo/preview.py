"""Arrival-driven display. No scan, header stamp, CameraInfo or depth required."""
from dataclasses import dataclass

from . import images
from .fusion import Result
from .timing import SECOND
from .vision import black_mask


@dataclass
class Frame:
    generation: int
    arrival: int
    msg: object


class Preview:
    """Hold only the newest waiting RGB image. Inference runs on a dedicated net."""
    def __init__(self, fps):
        self.interval = round(SECOND / fps)
        self.next_at = 0
        self.generation = 0
        self.pending = None
        self.fused = False
        self.completed = 0
        self.replaced = 0

    def receive(self, msg, wall_ns):
        if self.pending is not None and not self.fused:
            self.replaced += 1
        self.pending = Frame(self.generation, wall_ns, msg)

    def take(self, now):
        if self.fused or self.pending is None or now < self.next_at:
            return None
        frame, self.pending = self.pending, None
        self.next_at = now + self.interval
        return frame

    def select(self, fused):
        if fused != self.fused:
            self.reset()
            self.fused = fused

    def reset(self):
        # Reject pending completions from an earlier mode or a clock rollback.
        self.generation += 1
        self.next_at = 0
        self.pending = None
        self.fused = False

    def accept(self, frame):
        if self.fused or frame.generation != self.generation:
            return False
        self.completed += 1
        return True


def detect_rgb(msg, detector, cfg):
    image = images.bgr(msg)
    boxes = detector.detect(image, black_mask(image, cfg))
    # A 2-D box is display-only, never a candidate for Tracker.update().
    return image, Result(reason='RGB_ONLY', boxes=boxes)
