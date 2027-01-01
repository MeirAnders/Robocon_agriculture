#!/usr/bin/env python3
"""ROS 2 Humble. Passive stamp audit for C1 + usb_cam + ASTRA. No TF or motion."""
import argparse
from collections import Counter
from math import ceil
import time


def p95(values):
    if not values:
        return '-'
    return f'{sorted(values)[ceil(.95*len(values))-1]/1e6:.2f}'


def estimate(data, wait_ms):
    """Replay receipt order. Every entry is (monotonic receipt ns, header ns, offset ns)."""
    counters = Counter()
    last = (0, 0, 0)
    gaps = [[], []]
    for at, start, offset in data['scan']:
        limit = at + wait_ms*1_000_000
        def available(key):
            return [s for t,s,_ in data[key] if t <= limit][-12:]
        colors, depths = available('color'), available('depth')
        if not colors or not depths:
            counters['missing_image'] += 1
            continue
        center = start + offset
        c = min(colors, key=lambda s: abs(center-s))
        d = min(depths, key=lambda s: abs(c-s))
        if min(start, c, d) <= 0:
            counters['bad_stamp'] += 1
            continue
        x, y = abs(center-c), abs(c-d)
        gaps[0].append(x)
        gaps[1].append(y)
        if x > 60_000_000 or y > 20_000_000:
            reason = ('both_over' if min(x-60_000_000, y-20_000_000)>0
                      else 'scan_rgb_over' if x > 60_000_000 else 'rgb_depth_over')
        elif any(a<=b for a,b in zip((start,c,d),last)):
            reason = 'old_or_reused'
        elif not available('info'):
            reason = 'missing_info'
        else:
            reason = 'paired'
            last = (start,c,d)
        counters[reason] += 1
    return counters, gaps


def selftest():
    ms = 1_000_000
    def row(at, stamp, offset=0):
        return (at*ms, stamp*ms, offset*ms)
    data = dict(scan=[row(100,50,50)],color=[row(10,10),row(155,100)],
                depth=[row(15,15),row(175,110)],info=[row(15,15)])
    assert estimate(data,0)[0]['scan_rgb_over']==1
    assert estimate(data,100)[0]['paired']==1
    data['scan'].append(row(101,51,50))
    assert estimate(data,100)[0]['old_or_reused']==1
    data['depth'] = [row(155,150)]
    assert estimate(data,100)[0]['rgb_depth_over']==2
    data['color'] = []
    assert estimate(data,100)[0]['missing_image']==2
    assert p95([ms*i for i in range(1,21)])=='19.00'
    print('Offline checks OK')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--self-test',action='store_true')
    ap.add_argument('--frames',type=int,default=200)
    ap.add_argument('--scan',default='/scan')
    ap.add_argument('--color',default='/rgb/image_raw')
    ap.add_argument('--depth',default='/camera/depth/image_raw')
    ap.add_argument('--info',default='/rgb/camera_info')
    args = ap.parse_args()
    if args.self_test:
        return selftest()
    if args.frames<1:
        ap.error('frames must be positive')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, CameraInfo, LaserScan
    rclpy.init(args=[])
    node = rclpy.create_node('astra_passive_stamp_audit')
    types = dict(scan=LaserScan,color=Image,depth=Image,info=CameraInfo)
    data = {name:[] for name in types}
    def receive(key,msg):
        t = time.monotonic_ns()
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        offset = 0
        if key=='scan':
            offset = round(max(0.,msg.time_increment)*(len(msg.ranges)-1)*5e8)
        if not data[key]:
            if key=='info':
                detail = f'fx(K)={msg.k[0]:.2f} fy(K)={msg.k[4]:.2f} fx(P)={msg.p[0]:.2f}'
            elif key=='scan':
                detail = f'scan midpoint offset={offset/1e6:.2f}ms'
            else:
                detail = f'{msg.width}x{msg.height} {msg.encoding}'
            print(key,getattr(args,key),msg.header.frame_id,detail,flush=True)
        data[key].append((t,stamp,offset))
    try:
        for key,cls in types.items():
            node.create_subscription(cls,getattr(args,key),lambda msg,k=key:receive(k,msg),
                                     qos_profile_sensor_data)
        print('Waiting up to 15s for all streams, then warming up 2s...',flush=True)
        deadline = time.monotonic()+15
        while time.monotonic()<deadline and not all(data.values()):
            rclpy.spin_once(node,timeout_sec=.1)
        if not all(data.values()):
            raise SystemExit('Missing: '+', '.join(k for k in data if not data[k]))
        warm_end = time.monotonic()+2
        while time.monotonic()<warm_end:
            rclpy.spin_once(node,timeout_sec=.1)
        data['scan'].clear()
        print('Collecting',args.frames,'scans...',flush=True)
        deadline = time.monotonic()+max(15,args.frames*.25)
        while len(data['scan'])<args.frames and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
        if len(data['scan'])<args.frames:
            raise SystemExit(f"Only {len(data['scan'])}/{args.frames} scans")
        end_ns=data['scan'][args.frames-1][0]+100_000_000
        while time.monotonic_ns()<end_ns:
            rclpy.spin_once(node,timeout_sec=.02)
        data['scan']=data['scan'][:args.frames]
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    t0,t1=data['scan'][0][0],data['scan'][-1][0]
    for k,stream in data.items():
        rows = [r for r in stream if t0<=r[0]<=t1]
        dt = [b[1]-a[1] for a,b in zip(rows,rows[1:])]
        print(f'{k}: n={len(rows)} header_gap_p95_ms={p95(dt)} nonincreasing={sum(x<=0 for x in dt)}')
    for wait in [0,100]:
        counts,gaps=estimate(data,wait)
        print(f'wait={wait}ms paired={counts["paired"]}/{args.frames}',dict(counts))
        print('P95 ms: scan-rgb',p95(gaps[0]),'rgb-depth',p95(gaps[1]))
    print('Receipt-order comparison only. No calibration or physical sync verified.')


if __name__=='__main__':
    main()
