"""Stationary bench geometry only. Distances in metres, angles in radians."""
import math
import numpy as np


def transform(t, q):
    """Rigid transform from translation and ROS quaternion (x,y,z,w)."""
    q = np.asarray(q, float)
    if not np.isfinite(t).all() or not abs(np.linalg.norm(q) - 1) < 0.001:
        raise ValueError("bad_tf")
    x, y, z, w = q / np.linalg.norm(q)
    T = np.eye(4)
    T[:3, :3] = [
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    T[:3, 3] = t
    return T


def pixels(msg, depth=False):
    """Respect ROS Image byte order and row padding."""
    enc = msg.encoding.lower()
    if enc not in (("16uc1", "32fc1") if depth else ("rgb8", "bgr8")):
        raise ValueError("unsupported_" + enc)
    dtype = np.dtype((">" if msg.is_bigendian else "<") +
                     {"16uc1": "u2", "32fc1": "f4"}.get(enc, "u1"))
    if msg.step < msg.width * (dtype.itemsize if depth else 3):
        raise ValueError("short_row")
    if depth:
        data = np.ndarray((msg.height, msg.width), dtype, buffer=msg.data,
                          strides=(msg.step, dtype.itemsize))
        return data.astype(float) * (0.001 if enc == "16uc1" else 1.)
    data = np.ndarray((msg.height, msg.width, 3), dtype, buffer=msg.data,
                      strides=(msg.step, 3, 1))
    return data if enc == "rgb8" else data[:, :, ::-1]


def fence(scan, T, expected):
    """Fit the front face of one low fence, in a surveyed window in base_link."""
    if T[2, 2] < math.cos(math.radians(2)):
        raise ValueError("laser_not_level")
    r = np.asarray(scan.ranges, float)
    a = scan.angle_min + np.arange(len(r))*scan.angle_increment
    ok = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max) & (r > 0)
    p = np.stack([r[ok]*np.cos(a[ok]), r[ok]*np.sin(a[ok])], axis=1)
    p = p @ T[:2, :2].T + T[:2, 3]
    p = p[(abs(p[:, 0]-expected) < 0.09) & (abs(p[:, 1]) < 0.40)]
    original = len(p)
    for _ in range(3):
        if (len(p) < max(10, 0.7*original) or np.ptp(p[:, 1]) < 0.24
                or min(p[:, 1]) > -0.06 or max(p[:, 1]) < 0.06):
            raise ValueError("weak_fence")
        _, _, vt = np.linalg.svd(p-p.mean(axis=0), full_matrices=False)
        n = vt[-1] if vt[-1, 0] >= 0 else -vt[-1]
        d = float(np.median(p @ n))
        err = abs(p @ n-d)
        if np.max(err) <= 0.015:
            break
        p = p[err <= 0.015]
    if (n[0] < math.cos(math.radians(15)) or np.max(err) > 0.015
            or np.median(err) > 0.006 or d <= 0):
        raise ValueError("bad_fence_fit")
    return n, d


def stem(rgb, depth, P, u, v, T):
    """A single green, nearly vertical stem on a non-green background.

    Require depth on the narrow core and background separation on both sides.
    P describes rectified, registered, monocular colour pixels.
    """
    fx, fy, cx, cy = P[0], P[5], P[2], P[6]
    if not np.isfinite(P).all() or min(fx, fy) <= 0 or P[3] or P[7]:
        raise ValueError("bad_projection")
    h, w = depth.shape
    if rgb.shape != (h, w, 3) or not (32 <= u < w-32 and 20 <= v < h-20):
        raise ValueError("check_roi_or_registration")
    crop = rgb[v-20:v+21, u-32:u+33].astype(float)
    mask = crop[:, :, 1] > np.maximum(crop[:, :, 0], crop[:, :, 2]) + 20
    rows = []
    for i, line in enumerate(mask):
        y = v-20+i
        edges = np.flatnonzero(np.diff(np.r_[0, line, 0]))
        runs = [(l, r) for l, r in edges.reshape(-1, 2)
                if 2 <= r-l <= 14 and abs((l+r-1)/2-32) <= 16]
        if len(runs) != 1:
            continue
        l, r = runs[0]
        l, r = u-32+l, u-32+r
        mid = (l+r-1)/2
        window = depth[y, int(mid):math.ceil(mid)+1]
        if not (np.isfinite(window) & (window > 0)).all():
            continue
        z = np.median(window)
        if np.ptp(window) > 0.015 or not 0.002 <= (r-l)*z/fx <= 0.009:
            continue
        sides = (depth[y, l-7:l-2], depth[y, r+2:r+7])
        if any(np.count_nonzero(np.isfinite(s) & (s > z+0.03)) < 3 for s in sides):
            continue
        rows.append((mid, y, z))
    if len(rows) < 20:
        raise ValueError("weak_stem_or_depth")
    pts = np.array(rows)
    pts = pts[abs(pts[:, 2]-np.median(pts[:, 2])) <= 0.012]
    if len(pts) < 20 or pts[0, 1] > v-8 or pts[-1, 1] < v+8:
        raise ValueError("unstable_depth")
    slope, center = np.polyfit(pts[:, 1]-v, pts[:, 0], 1)
    residual = abs(pts[:, 0]-center-slope*(pts[:, 1]-v))
    if abs(slope) > 0.30 or np.percentile(residual, 90) > 1.5:
        raise ValueError("nonlinear_stem")
    near = pts[abs(pts[:, 1]-v) <= 3]
    if len(near) < 4:
        raise ValueError("missing_center")
    z = float(np.median(near[:, 2]))
    return (T @ [z*(center-cx)/fx, z*(v-cy)/fy, z, 1])[:3]


def compare(n, d, point, offset, tolerance):
    """Check signed distance from fence front to observed stem surface."""
    gap = float(n @ point[:2]-d)
    if (not np.isfinite([*point, gap, offset, tolerance]).all()
            or point[0] <= 0 or gap <= 0 or abs(gap-offset) > tolerance):
        raise ValueError("fence_stem_mismatch")
    return [d, math.degrees(math.atan2(n[1], n[0])), *point, gap, gap-offset]
