#!/usr/bin/env python3
"""Read-only, stationary C1 board and ASTRA depth tests, no TF required."""
import argparse
import csv
import math
import time
from pathlib import Path

import numpy as np
from geometry import pixels


def front(scan):
    """Estimate plane distance along laser +X in the central +/-3 degrees."""
    if not scan.ranges or not math.isfinite(scan.angle_increment) or not scan.angle_increment:
        raise ValueError("扫描数据为空或角度步长异常")
    r = np.asarray(scan.ranges, float)
    a = scan.angle_min + np.arange(r.size)*scan.angle_increment
    sector = np.cos(a) >= math.cos(math.radians(3))
    if sector.sum() < 3:
        raise ValueError("前方 ±3° 的采样少于 3 束，检查雷达和扫描范围")
    ok = sector & np.isfinite(r) & (r > 0) & (r >= scan.range_min) & (r <= scan.range_max)
    fraction = float(ok.sum()/sector.sum())
    x = float(np.median(r[ok]*np.cos(a[ok]))) if fraction >= 0.5 else math.nan
    return x, fraction, None


def depth_sample(z, u=None, v=None, rod_reference=None):
    h, w = z.shape
    u = w//2 if u is None else u
    v = h//2 if v is None else v
    dx, dy = (40, 20) if rod_reference is not None else (10, 10)
    if not (dx <= u < w-dx and dy <= v < h-dy):
        raise ValueError("取样窗口超出深度图，检查 --u 和 --v")
    roi = z[v-dy:v+dy+1, u-dx:u+dx+1]
    good = np.isfinite(roi) & (roi > 0)
    fraction = float(good.mean())
    if rod_reference is None:
        return (float(np.median(roi[good])) if fraction >= .5 else math.nan,
                fraction, None)
    # Diagnostic only. A count in the known range does not classify a stem.
    hit = good & (abs(roi-rod_reference) <= 0.025)
    return math.nan, fraction, int(hit.any(axis=1).sum())


def summary(rows, reference):
    print(f"窗口内有效采样比例均值 {np.mean([r[2] for r in rows]):.1%}")
    if rows[0][3] is not None:
        n = sum(r[3] >= 15 for r in rows)
        print(f"目标距离附近（±25 mm）至少 15 行有回波的帧 {n}/{len(rows)}")
        print("请与空场对比。这只能说明距离窗口内有回波，不能证明识别了主茎。")
        return
    x = np.array([r[1] for r in rows])
    x = x[np.isfinite(x)]
    print(f"有效测距帧 {len(x)}/{len(rows)}")
    if len(x):
        print(f"距离中位数 {np.median(x):.4f} m，帧间标准差 {np.std(x)*1000:.1f} mm")
        if reference is not None:
            errors = (x-reference)*1000
            print(f"相对尺量中位偏差 {np.median(errors):+.1f} mm，绝对误差 P95 "
                  f"{np.percentile(abs(errors),95):.1f} mm（仅有效帧）")
    else:
        print("无有效测距，检查目标是否覆盖窗口、量程、朝向及深度编码。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["laser", "depth", "rod"])
    parser.add_argument("--ref", type=float, help="尺量真值，单位 m")
    parser.add_argument("--frames", type=int, default=100)
    parser.add_argument("--timeout", type=float, default=35.)
    parser.add_argument("--topic")
    parser.add_argument("--u", type=int)
    parser.add_argument("--v", type=int)
    parser.add_argument("--csv", type=Path)
    a = parser.parse_args()
    if a.frames < 1 or not 0 < a.timeout < math.inf:
        parser.error("帧数或时间设置错误")
    if a.ref is not None and not 0 < a.ref < math.inf:
        parser.error("--ref 必须为正数，单位米")
    if a.mode == "rod" and a.ref is None:
        parser.error("rod 需要 --ref 指定试杆距离，空场与有杆使用相同的值")
    if a.csv and a.csv.exists():
        parser.error("CSV 已存在，请换文件名")
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, LaserScan
    laser = a.mode == "laser"
    topic = a.topic or ("/scan" if laser else "/camera/depth/image_raw")
    rows, frames = [], set()

    def accept(m):
        frames.add(m.header.frame_id)
        if len(frames) > 1:
            raise ValueError("坐标系发生变化，检查是否有多个发布者")
        if not rows:
            print(topic, "frame_id =", m.header.frame_id,
                  f"{len(m.ranges)} 束" if laser else f"{m.width}x{m.height} {m.encoding}",
                  flush=True)
        if laser:
            result = front(m)
        else:
            result = depth_sample(pixels(m, True), a.u, a.v, a.ref if a.mode=="rod" else None)
        ns = m.header.stamp.sec*10**9 + m.header.stamp.nanosec
        rows.append((ns, *result))

    rclpy.init(args=[])
    node = rclpy.create_node("c1_astra_distance_check")
    try:
        node.create_subscription(LaserScan if laser else Image, topic, accept, qos_profile_sensor_data)
        end = time.monotonic() + a.timeout
        while rclpy.ok() and len(rows) < a.frames and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.2)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if not rows:
        raise SystemExit(f"没有收到 {topic}，检查驱动、话题名和 QoS")
    if rows[0][0] <= 0 or any(b[0] <= p[0] for p,b in zip(rows,rows[1:])):
        print("警告：时间戳为零、重复或倒退，本次仅供排查。")
    summary(rows, a.ref)
    if a.csv:
        with a.csv.open("x", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["stamp_ns","range_m","valid_fraction","rows_near_ref","mode","ref_m"])
            writer.writerows([*row,a.mode,a.ref] for row in rows)
        print("已保存", a.csv)
    if len(rows) < a.frames:
        raise SystemExit(f"超时，仅收到 {len(rows)}/{a.frames} 帧。")
    if a.mode != "rod" and not any(math.isfinite(row[1]) for row in rows):
        raise SystemExit("零有效帧")


if __name__ == "__main__":
    main()
