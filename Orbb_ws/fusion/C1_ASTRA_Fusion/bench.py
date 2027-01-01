#!/usr/bin/env python3
"""ROS 2 Humble passive stationary test. No command publishers or services."""
import argparse
import csv
import time
from collections import Counter, deque

import numpy as np
from geometry import compare, fence, pixels, stem, transform


def stamp(msg):
    t = msg.header.stamp
    return t.sec + 1e-9*t.nanosec


def pair(scan, colors, depths):
    if not colors or not depths:
        raise ValueError("missing_image")
    t = stamp(scan) + max(0., scan.time_increment)*(len(scan.ranges)-1)/2
    if stamp(scan) <= 0 or not np.isfinite(t):
        raise ValueError("bad_stamp")
    c = min(colors, key=lambda m: abs(stamp(m)-t))
    d = min(depths, key=lambda m: abs(stamp(m)-stamp(c)))
    return c, d, 1000*abs(t-stamp(c)), 1000*abs(stamp(c)-stamp(d))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scan", default="/scan")
    parser.add_argument("--color", default="/camera/color/image_raw")
    parser.add_argument("--depth", default="/camera/depth/image_raw")
    parser.add_argument("--info", default="/camera/color/camera_info")
    parser.add_argument("--base", default="base_link")
    parser.add_argument("--frames", type=int, default=100)
    parser.add_argument("--timeout", type=float, default=35.)
    parser.add_argument("--csv", help="New file only. Distances m, angles deg, times ms.")
    parser.add_argument("--rectified-registered", action="store_true",
                        help="Enable geometry ONLY on verified rectified RGB + aligned depth")
    parser.add_argument("--fence", type=float, help="Expected base to fence front (m)")
    parser.add_argument("--gap", type=float, help="Surveyed fence to stem surface (m)")
    parser.add_argument("--tol", type=float, default=0.025)
    parser.add_argument("--u", type=int)
    parser.add_argument("--v", type=int)
    a = parser.parse_args()
    fuse = a.rectified_registered
    if a.frames < 1 or not 0 < a.timeout < float("inf"):
        parser.error("positive frames and finite timeout required")
    if fuse and any(x is None or not 0 < x < float("inf") for x in (a.fence, a.gap, a.tol)):
        parser.error("provide positive --fence and --gap, check --tol")
    if not fuse and any(x is not None for x in (a.fence, a.gap, a.u, a.v)):
        parser.error("geometry requires verified --rectified-registered")
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image, LaserScan
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init(args=[])
    node = rclpy.create_node("changle_passive_bench")
    tf = Buffer()
    listener = TransformListener(tf, node) if fuse else None
    colors, depths, infos = deque(maxlen=12), deque(maxlen=12), deque(maxlen=1)
    results, timing = [], []
    reasons, received = Counter(), Counter()
    last = [-1., -1., -1.]

    def matrix(m):
        tr = tf.lookup_transform(a.base, m.header.frame_id, Time.from_msg(m.header.stamp)).transform
        t, q = tr.translation, tr.rotation
        return transform([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])

    def analyze(s):
        c, d, sc, cd = pair(s, colors, depths)
        timing.append([sc, cd])
        if sc > 60 or cd > 20:
            raise ValueError("out_of_sync")
        stamps = [stamp(m) for m in (s, c, d)]
        if any(x <= y for x, y in zip(stamps, last)):
            raise ValueError("reused_or_old_frame")
        last[:] = stamps
        if not infos:
            raise ValueError("missing_camera_info")
        info = infos[-1]
        if not fuse:
            return []
        if not c.header.frame_id or len({m.header.frame_id for m in (c, d, info)}) != 1:
            raise ValueError("optical_frame_mismatch")
        if (info.width, info.height) != (c.width, c.height):
            raise ValueError("info_size_mismatch")
        n, dist = fence(s, matrix(s), a.fence)
        pt = stem(pixels(c), pixels(d, True), info.p,
                  c.width//2 if a.u is None else a.u,
                  c.height//2 if a.v is None else a.v, matrix(c))
        return compare(n, dist, pt, a.gap, a.tol)

    def scan_cb(s):
        before = len(timing)
        try:
            row = analyze(s)
            results.append(row)
            reason = "candidate" if fuse else "paired"
        except TransformException:
            reason, row = "missing_tf", []
        except ValueError as exc:
            reason, row = str(exc), []
        reasons[reason] += 1
        if writer:
            dt = timing[-1] if len(timing) > before else ["", ""]
            writer.writerow([stamp(s), reason, *dt, *(row or [""]*7)])

    def subscribe(cls, name, topic, cb):
        def receive(m):
            received[name] += 1
            if received[name] == 1:
                extra = ""
                if cls is Image:
                    extra = f"{m.width}x{m.height} {m.encoding}"
                if cls is CameraInfo:
                    extra = f"fx(K)={m.k[0]:.1f} fx(P)={m.p[0]:.1f}"
                if cls is LaserScan:
                    extra = f"angle_step={np.degrees(m.angle_increment):.3f}deg dt={m.time_increment:.7f}s"
                print(name, topic, m.header.frame_id, extra)
            cb(m)
        node.create_subscription(cls, topic, receive, qos_profile_sensor_data)

    subscribe(Image, "color", a.color, colors.append)
    subscribe(Image, "depth", a.depth, depths.append)
    subscribe(CameraInfo, "info", a.info, infos.append)
    subscribe(LaserScan, "scan", a.scan, scan_cb)
    out = open(a.csv, "x", newline="", encoding="utf-8") if a.csv else None
    writer = csv.writer(out) if out else None
    names = ["fence_m", "normal_deg", "x_m", "y_m", "z_m", "gap_m", "gap_error_m"]
    if writer:
        writer.writerow(["scan_sec", "state", "scan_rgb_ms", "rgb_depth_ms", *names])
    try:
        end = time.monotonic()+a.timeout
        while rclpy.ok() and time.monotonic() < end and received["scan"] < a.frames:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        if out:
            out.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print("received", dict(received), "states", dict(reasons))
    if timing:
        print("nearest dt P95 ms [scan-rgb, rgb-depth]", np.percentile(timing, 95, axis=0))
    if fuse and results:
        print("candidate median", dict(zip(names, np.round(np.median(results, axis=0), 5).tolist())))
        print("accepted |gap error| P95 mm", np.percentile(abs(np.array(results)[:, -1]), 95)*1000)
    if received["scan"] < a.frames or not results:
        raise SystemExit("Insufficient scans or zero usable samples. Inspect topics, stamps and states.")


if __name__ == "__main__":
    main()
