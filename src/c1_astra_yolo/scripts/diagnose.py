"""Show the most useful V2 timing fields without dumping image data."""
import argparse
import json
import time


def describe(obj):
    if 'signed_nearest_ms' not in obj:
        return '收到旧版 /cup/sync。请先停止旧 tracker，再启动 V2。'
    mode = obj.get('overlay_mode', '---')
    counts = obj.get('counts', {})
    ages = obj.get('stamp_age_p50_ms', {})
    gaps = obj.get('signed_nearest_ms')
    rx = obj.get('last_rx_ms', {})
    lines = [
        f"图像 {mode}  识别 {obj.get('labels', [])}  状态 {obj.get('result')}"
        f"  配对 {counts.get('paired',0)}/{counts.get('scan',0)}",
    ]
    names = [('scan','C1 中点'), ('rgb','RGB'), ('depth','深度')]
    def signed(v):
        return '无数据' if v is None else f'{v:+.1f}'
    lines.append('接收时刻减消息时间的中位数（ms）  ' +
                 '  '.join(f'{k} {signed(ages.get(i))}' for i,k in names))
    if gaps:
        lines.append(f'候选时间差（ms）  C1−RGB {signed(gaps[0])}  RGB−深度 {signed(gaps[1])}')
    lines.append('距上次入队（ms）  ' + '  '.join(f"{k} {rx.get(i,'无数据')}" for i,k in names))
    if obj.get('preview_error'):
        lines.append('RGB 处理异常 ' + obj['preview_error'])
    return '\n'.join(lines)


def main():
    import rclpy
    from std_msgs.msg import String
    parser = argparse.ArgumentParser()
    parser.add_argument('--sample', action='store_true')
    opts = parser.parse_args()
    topic = '/demo/cup/sync' if opts.sample else '/cup/sync'
    rclpy.init(args=[])
    node = rclpy.create_node('cup_timing_reader')
    seen = []

    def show(msg):
        obj = json.loads(msg.data)
        seen.append(obj)
        print(describe(obj), flush=True)
        print(flush=True)

    node.create_subscription(String, topic, show, 2)
    deadline = time.monotonic() + 9.
    try:
        while rclpy.ok() and time.monotonic() < deadline and len(seen) < 5:
            rclpy.spin_once(node, timeout_sec=.25)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if not seen:
        raise SystemExit(f'未收到 {topic}。确认 V2 跟踪节点仍在运行，两终端 ROS_DOMAIN_ID 相同。')


if __name__ == '__main__':
    main()
