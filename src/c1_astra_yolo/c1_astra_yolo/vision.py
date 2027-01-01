"""YOLOX-Nano 416, COCO. No network or torch dependency."""
from dataclasses import dataclass
import hashlib
from pathlib import Path

import cv2
import numpy as np

MODEL_HASH = 'c789161ed43c8269fcd4e67c67eeeb4e80c622da2eb296a20bc6007bd18a0b7d'
COCO = {41: 'cup', 39: 'bottle'}


@dataclass(frozen=True)
class Detection:
    box: tuple
    score: float
    label: str
    black: float


def overlap(a, b):
    x1, y1, x2, y2 = a
    u1, v1, u2, v2 = b
    common = max(0., min(x2, u2) - max(x1, u1)) * max(0., min(y2, v2) - max(y1, v1))
    return common / max(1., (x2-x1)*(y2-y1) + (u2-u1)*(v2-v1) - common)


def black_mask(bgr, cfg):
    hi = np.max(bgr, axis=2)
    lo = np.min(bgr, axis=2)
    return (hi <= cfg.max_brightness) & ((hi - lo) <= cfg.max_chroma)


def body_ratio(mask, box):
    x1, y1, x2, y2 = box
    # Exclude the rim, the handle edges and the table below the mug.
    dx, dy = x2 - x1, y2 - y1
    body = mask[int(y1 + .32*dy):int(y1 + .86*dy), int(x1 + .18*dx):int(x1 + .82*dx)]
    return float(body.mean()) if body.size else 0.


class Detector:
    def __init__(self, model, cfg):
        self.cfg = cfg
        p = Path(model)
        if hashlib.sha256(p.read_bytes()).hexdigest() != MODEL_HASH:
            raise ValueError('Bundled yolox_nano.onnx checksum mismatch')
        cv2.setNumThreads(cfg.cv_threads)
        self.net = cv2.dnn.readNetFromONNX(str(p))
        self.net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
        self.net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
        grid, strides = [], []
        for step in (8, 16, 32):
            for row in range(416 // step):
                for col in range(416 // step):
                    grid.append((col, row))
                    strides.append(step)
        self.cells = np.array(grid, np.float32)
        self.stride = np.array(strides, np.float32)[:, None]

    def _view(self, img, left, top):
        h, w = img.shape[:2]
        scale = 416 / max(h, w)
        ih, iw = max(1, int(h * scale)), max(1, int(w * scale))
        padded = np.full((416, 416, 3), 114, dtype=np.uint8)
        padded[:ih, :iw] = cv2.resize(img, (iw, ih), interpolation=cv2.INTER_LINEAR)
        # 0.1.1rc0 expects BGR 0..255, top-left alignment and undecoded coordinates.
        self.net.setInput(cv2.dnn.blobFromImage(padded))
        out = self.net.forward().reshape(-1, 85)
        classes = (41, 39) if self.cfg.allow_bottle else (41,)
        for cls in classes:
            scores = out[:, 4] * out[:, cls + 5]
            idx = np.flatnonzero(scores >= self.cfg.confidence)
            centres = (out[idx, :2] + self.cells[idx]) * self.stride[idx] / scale
            half = np.exp(np.clip(out[idx, 2:4], -10, 10)) * self.stride[idx] / (2 * scale)
            lo = np.maximum(centres - half, 0)
            hi = np.minimum(centres + half, (w, h))
            for i, a, b in zip(idx, lo, hi):
                if min(b - a) >= 10:
                    box = tuple(float(x) for x in (a[0]+left, a[1]+top, b[0]+left, b[1]+top))
                    yield box, float(scores[i]), COCO[cls]

    def detect(self, image, mask, regions=()):
        candidates = list(self._view(image, 0, 0))
        for x, y, side in regions[:self.cfg.zoom_crops]:
            # If full resolution was sufficient for this cluster, avoid a second pass.
            if any(score >= .55 and a <= x <= c and b <= y <= d and body_ratio(mask, (a,b,c,d))
                   >= self.cfg.min_black_fraction for (a,b,c,d), score, _ in candidates):
                continue
            h, w = image.shape[:2]
            side = min(max(96, int(side)), h, w)
            l = max(0, min(w - side, int(x) - side // 2))
            t = max(0, min(h - side, int(y) - side // 2))
            candidates.extend(self._view(image[t:t+side, l:l+side], l, t))
        # Tall objects often lose their label when the wide shot is letterboxed.
        # Keep off-centre proposals and retry the central square at native aspect.
        h, w = image.shape[:2]
        if self.cfg.center_retry and w != h and not any(
                score >= .55 and body_ratio(mask, box) >= self.cfg.min_black_fraction
                for box, score, _ in candidates):
            side = min(h, w)
            x, y = (w-side)//2, (h-side)//2
            candidates.extend(self._view(image[y:y+side, x:x+side], x, y))
        keep = []
        for box, score, label in sorted(candidates, key=lambda det: -det[1]):
            if all(overlap(box, earlier.box) < .45 for earlier in keep):
                keep.append(Detection(box, score, label, body_ratio(mask, box)))
        return keep
