"""All target coordinates come from C1. RGB identifies, Astra depth can veto."""
from dataclasses import dataclass, field
import math

import numpy as np

from .vision import black_mask


@dataclass
class Sweep:
    ranges: object
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float


@dataclass
class Cluster:
    points: np.ndarray
    rgb: np.ndarray
    uv_depth: np.ndarray
    z_depth: np.ndarray


@dataclass(frozen=True)
class Target:
    x: float
    y: float
    score: float
    black: float
    hits: int
    depth_error: float

    @property
    def distance(self):
        return math.hypot(self.x, self.y)

    @property
    def bearing(self):
        return math.degrees(math.atan2(self.y, self.x))


@dataclass
class Result:
    reason: str
    boxes: list = field(default_factory=list)
    projections: list = field(default_factory=list)
    targets: list = field(default_factory=list)
    accepted: list = field(default_factory=list)


def segments(scan, cfg):
    """Cluster the whole scan BEFORE applying a box. A cropped wall is not a cup."""
    r = np.asarray(scan.ranges, dtype=float)
    if not (r.ndim == 1 and r.size > 2 and np.isfinite([
            scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max]).all()
            and 0 < abs(scan.angle_increment) < math.pi and 0 <= scan.range_min < scan.range_max):
        raise ValueError('BAD_SCAN')
    valid = np.flatnonzero(np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max) & (r > 0))
    if len(valid) < cfg.min_hits:
        return []
    theta = scan.angle_min + valid * scan.angle_increment
    pts = np.column_stack([r[valid] * np.cos(theta), r[valid] * np.sin(theta),
                           np.zeros(len(valid))])
    gaps = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    parts = np.split(pts, np.flatnonzero((gaps > cfg.cluster_jump) | (np.diff(valid) > 2)) + 1)
    # Handle drivers using a 0..2*pi seam at the front.
    if (len(parts) > 1 and abs(abs(scan.angle_increment) * r.size - 2*math.pi)
            <= 2.1*abs(scan.angle_increment) and valid[0] + r.size - valid[-1] <= 2
            and np.linalg.norm(parts[-1][-1] - parts[0][0]) <= cfg.cluster_jump):
        parts[0] = np.concatenate((parts[-1], parts[0]))
        parts.pop()
    candidates = []
    for group in parts:
        if len(group) < cfg.min_hits:
            continue
        mid = np.median(group, axis=0)
        distance = np.linalg.norm(mid)
        if mid[0] <= 0 or not cfg.min_range <= distance <= cfg.max_range:
            continue
        normal = mid[:2] / distance
        width = np.ptp(group[:, :2] @ np.array([-normal[1], normal[0]]))
        thickness = np.ptp(group[:, :2] @ normal)
        if cfg.min_width <= width <= cfg.max_width and thickness <= cfg.max_width:
            candidates.append(group)
    return candidates


def depth_check(depth, uv, expected, cfg):
    """Compare in depth-camera optical Z. Never compare laser radius with raw Z."""
    ok, errors = [], []
    available = 0
    height, width = depth.shape
    for i, ((u, v), z) in enumerate(zip(uv, expected)):
        if not (2 <= u < width-2 and 2 <= v < height-2 and np.isfinite(z) and z > 0):
            continue
        x, y = round(u), round(v)
        window = depth[y-2:y+3, x-2:x+3]
        usable = window[np.isfinite(window) & (window > 0)]
        if usable.size < 8:
            continue
        available += 1
        diff = abs(float(np.median(usable)) - z)
        if diff <= cfg.depth_tolerance:
            ok.append(i)
            errors.append(diff)
    required = max(cfg.min_hits, math.ceil(len(uv) * .55))
    if len(ok) < required:
        return None, 0., 'DEPTH_MISSING' if available < required else 'DEPTH_MISMATCH'
    return ok, float(np.median(errors)), ''


def associate(group, box, mask, depth, cfg):
    u, v = group.rgb.T
    x1, y1, x2, y2 = box.box
    dx, dy = x2 - x1, y2 - y1
    # Require an actual laser intersection inside the body, in BOTH image axes.
    inside = np.flatnonzero((u > x1+.04*dx) & (u < x2-.04*dx)
                            & (v > y1+.10*dy) & (v < y2-.06*dy))
    if len(inside) < max(cfg.min_hits, math.ceil(len(u)*.55)):
        return None, 'NO_BODY_HIT', None
    px = np.ptp(u[inside])
    if not .20 * dx <= px <= 1.1*dx:
        return None, 'WIDTH_MISMATCH', None
    x = np.minimum(np.rint(u[inside]).astype(int), mask.shape[1] - 1)
    y = np.minimum(np.rint(v[inside]).astype(int), mask.shape[0] - 1)
    if np.mean(mask[y, x]) < cfg.min_black_fraction:
        return None, 'HIT_NOT_BLACK', None
    support, err, issue = depth_check(depth, group.uv_depth[inside], group.z_depth[inside], cfg)
    if issue:
        return None, issue, None
    # Use the median of measured C1 returns. Depth is only a consistency gate.
    good = inside[support]
    mx, my = np.median(group.points[good, :2], axis=0)
    target = Target(float(mx), float(my), box.score, box.black, len(good), err)
    return target, '', group.rgb[good]


def analyse(image, depth, scan, cameras, detector, cfg, calibration_error=''):
    mask = black_mask(image, cfg)
    groups, regions = [], []
    result = Result('NO_CUP')
    if cameras is not None:
        rgb_cam, depth_cam = cameras
        for pts in segments(scan, cfg):
            rgb, _ = rgb_cam.project(pts)
            cx, cy = np.median(rgb, axis=0)
            if not (0 <= cx < image.shape[1] and 0 <= cy < image.shape[0]):
                continue
            dp, z = depth_cam.project(pts)
            groups.append(Cluster(pts, rgb, dp, z))
            result.projections.append(rgb)
            if np.isfinite(rgb).all():
                side = max(130., 5.0 * np.ptp(rgb[:, 0]))
                priority = (not mask[int(cy), int(cx)], abs(cx - image.shape[1] / 2))
                regions.append((priority, (cx, cy, side)))
    result.boxes = detector.detect(image, mask, [r for _, r in sorted(regions)])
    if calibration_error or cameras is None:
        result.reason = calibration_error or 'RIG_UNSET'
        return result
    black = [b for b in result.boxes if b.black >= cfg.min_black_fraction]
    if not black:
        result.reason = 'NOT_BLACK' if result.boxes else 'NO_CUP'
        return result
    result.reason = 'NO_CLUSTER' if not groups else 'NO_BODY_HIT'
    ranks = {'NO_BODY_HIT': 0, 'WIDTH_MISMATCH': 1, 'HIT_NOT_BLACK': 2,
             'DEPTH_MISSING': 3, 'DEPTH_MISMATCH': 4}
    for group in groups:
        for box in black:
            hit, reason, valid_pixels = associate(group, box, mask, depth, cfg)
            if hit is not None:
                result.targets.append(hit)
                result.accepted.append(valid_pixels)
                break
            if ranks[reason] > ranks[result.reason]:
                result.reason = reason
    if result.targets:
        result.reason = 'MATCH'
    return result


@dataclass
class Advice:
    reason: str
    direction: str = 'STOP'
    target: Target = None
    track_id: int = 0
    error: float = 0.
    move: float = 0.


class Tracker:
    """A short-lived, single target track with metric gating. Never coasts on loss."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.serial = 0
        self.reset()

    def reset(self):
        self.last = None
        self.when = None
        self.confirmed = 0
        self.velocity = np.zeros(2)

    def miss(self, reason):
        self.confirmed = 0
        self.velocity[:] = 0
        return Advice(reason)

    def update(self, result, stamp_ns):
        cfg = self.cfg
        dt = 0. if self.when is None else (stamp_ns - self.when) * 1e-9
        if self.when is not None and dt <= 0:
            return self.miss('OLD_STAMP')
        if dt > cfg.forget_s:
            self.reset()
        if not result.targets:
            return self.miss(result.reason)
        if self.last is None:
            if len(result.targets) != 1:
                return self.miss('AMBIGUOUS')
            obj = result.targets[0]
            self.serial += 1
        else:
            predicted = self.last + self.velocity * dt
            gated = []
            for candidate in result.targets:
                point = np.array([candidate.x, candidate.y])
                if np.linalg.norm(point-self.last) <= cfg.max_speed*dt + .035:
                    gated.append((np.linalg.norm(point-predicted), candidate))
            gated.sort(key=lambda pair: pair[0])
            if not gated:
                return self.miss('TRACK_JUMP')
            if len(gated) > 1 and gated[1][0] - gated[0][0] < .06:
                return self.miss('AMBIGUOUS')
            obj = gated[0][1]
            if self.confirmed:
                step = (np.array([obj.x, obj.y]) - self.last) / max(dt, .01)
                self.velocity = .5*self.velocity + .5*step
        self.last = np.array([obj.x, obj.y])
        self.when = stamp_ns
        self.confirmed += 1
        if self.confirmed < cfg.lock_frames:
            return Advice('CONFIRMING')
        offset = obj.distance - cfg.standoff_m
        if offset <= cfg.hold_band_m:
            action = 'HOLD'
        elif abs(obj.bearing) > cfg.turn_deadband_deg:
            action = 'LEFT' if obj.bearing > 0 else 'RIGHT'
        else:
            action = 'FORWARD'
        return Advice('OK', action, obj, self.serial, offset, offset if action == 'FORWARD' else 0.)
