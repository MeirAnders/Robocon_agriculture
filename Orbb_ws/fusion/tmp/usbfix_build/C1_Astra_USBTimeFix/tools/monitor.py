"""Read-only diagnostic for the C1 + Astra Cup V2 /cup/sync topic."""
import json
import sys
import time
from statistics import median

TOPICS = ("/cup/sync", "/scan", "/rgb/image_raw", "/camera/depth/image_raw")


def number(value):
    return "--" if value is None else f"{value:+.1f}"


def check(row):
    if "signed_nearest_ms" not in row or "stamp_age_p50_ms" not in row:
        raise ValueError("读到旧版 /cup/sync，先关闭旧 tracker，启动 V2。")
    if row.get("simulated"):
        raise ValueError("已收到模拟数据，请检查实机话题。")


def count(row):
    counts = row["counts"]
    return counts.get("paired", 0), counts.get("scan", 0)


def line(row):
    paired, scan = count(row)
    ages = row["stamp_age_p50_ms"]
    dt = row.get("signed_nearest_ms") or (None, None)
    age_text = " / ".join(number(ages.get(k)) for k in ("scan", "rgb", "depth"))
    return (f"累计 {paired}/{scan}  时间戳年龄中位数 {age_text} ms  "
            f"候选差 {number(dt[0])} / {number(dt[1])} ms  {row.get('result', '--')}")


def assess(rows):
    if len(rows) < 3:
        return 2, "样本不足。保持 sensors 和 V2 preview 运行，并检查 ROS_DOMAIN_ID。"
    for row in rows:
        check(row)
    for first, second in zip(rows, rows[1:]):
        p, n = count(first)
        q, m = count(second)
        if q < p or m < n or q - p > m - n + 5:
            return 2, "计数回退或跳变。请检查重复 tracker 或中途重启，重新采样。"
    before, start = count(rows[0])
    after, end = count(rows[-1])
    new, scans = after - before, end - start
    rx = rows[-1].get("last_rx_ms", {})
    stale = [k for k in ("scan", "rgb", "depth") if rx.get(k) is None or rx[k] > 350]
    if stale or scans <= 0:
        return 2, "缺少近期传感器数据 " + ", ".join(stale or ["scan"])
    rgb_ages = [row["stamp_age_p50_ms"].get("rgb") for row in rows]
    rgb_ages = [a for a in rgb_ages if a is not None]
    if not rgb_ages:
        return 2, "未取得有效的 RGB 时间戳。"
    if scans < 5 or new > scans + 5:
        return 2, "有效新扫描不足或计数异常，等待输入稳定后再测。"
    summary = (f"本段新增配对 {new}，新增扫描 {scans}。"
               f"各次 RGB 中位数的中位数为 {number(median(rgb_ages))} ms。")
    if new == 0:
        return 1, summary + "\n仍没有配对。保留 STOP，检查帧缓存、驱动时间源和虚拟机时钟。"
    last = rows[-1].get("result", "")
    if count(rows[-1])[0] == count(rows[-3])[0] or last in (
            "STALE", "CLOCK_FUTURE", "OUT_OF_SYNC", "CLOCK_RESET"):
        return 1, summary + f"\n有过配对，最后状态为 {last}，尚不稳定。请保留整段输出。"
    if last == "RIG_UNSET":
        return 0, summary + "\n配对在增长。当前预览未加载相机与雷达外参，仍不能测距。"
    if "_INFO" in last or last in ("NO_TF", "RIG_FRAME", "BAD_FRAME"):
        return 0, summary + f"\n配对在增长。请先检查相机标定和坐标系，当前状态 {last}。"
    return 0, summary + f"\n配对在增长，最后状态 {last}。本检查只验证时间配对，不授权运动。"


def main():
    import rclpy
    from std_msgs.msg import String
    rclpy.init(args=[])
    node = rclpy.create_node("cup_timefix_verify")
    rows = []

    def receive(msg):
        row = json.loads(msg.data)
        check(row)
        print(line(row), flush=True)
        rows.append(row)

    node.create_subscription(String, "/cup/sync", receive, 5)
    print("只读采样。三路依次为 C1 中点、RGB、深度。候选差依次为 C1−RGB、RGB−深度。")
    start = time.monotonic()
    try:
        while rclpy.ok() and time.monotonic() - start < 14 and len(rows) < 11:
            rclpy.spin_once(node, timeout_sec=0.3)
            if time.monotonic() - start > 2:
                for topic in TOPICS:
                    if node.count_publishers(topic) > 1:
                        raise ValueError(f"{topic} 有多个发布者，请关闭重复进程后再测。")
        publishers = {t: node.count_publishers(t) for t in TOPICS}
        print("发布者数量", publishers)
        if any(v != 1 for v in publishers.values()):
            raise ValueError("四个话题各应有一个发布者，请检查相机、雷达及 V2 tracker。")
        code, message = assess(rows)
        print(message)
        return code
    except (KeyError, ValueError, TypeError) as e:
        print(f"无法完成验证。{e}", file=sys.stderr)
        return 2
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
