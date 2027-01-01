#!/usr/bin/env python3
"""Stationary 2D laser to ASTRA plane calibration. No TF or motion publishers."""
import argparse
import math
import time
from pathlib import Path
import numpy as np


def rot(angles):
    cr, cp, cy = np.cos(angles)
    sr, sp, sy = np.sin(angles)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def rpy(R):
    return np.array([math.atan2(R[2,1], R[2,2]),
                     math.atan2(-R[2,0], np.hypot(R[0,0], R[1,0])),
                     math.atan2(R[1,0], R[0,0])])


def robust_fit(points, min_count, width, tol):
    """Orthogonal plane (3D) or line (2D) fit to a majority, centred board."""
    p = points[np.isfinite(points).all(axis=1)]
    total = len(p)
    for _ in range(4):
        if len(p) < max(min_count, .78*total):
            raise ValueError("板面点不足或背景太多，请让板覆盖中央取样区")
        _, s, vh = np.linalg.svd(p-p.mean(axis=0), full_matrices=False)
        n = vh[-1]
        d = np.median(p@n)
        e = abs(p@n-d)
        if np.max(e) <= tol:
            break
        p = p[e <= tol]
    if (s[-2]/np.sqrt(len(p)) < width or np.max(e) > tol
            or np.median(e) > tol*.55 or abs(d) < .12):
        raise ValueError("板太窄、倾斜过大或拟合不稳定")
    return (n if d > 0 else -n), abs(d), p


def scan_points(m):
    r = np.array(m.ranges, dtype=float)
    a = m.angle_min + np.arange(len(r))*m.angle_increment
    window = np.cos(a) >= np.cos(np.deg2rad(10))
    good = window & np.isfinite(r) & (r >= m.range_min) & (r <= m.range_max) & (r > 0)
    if good.sum() < max(12, .75*window.sum()):
        raise ValueError("雷达正前方 ±10° 回波不足")
    return np.stack([r[good]*np.cos(a[good]), r[good]*np.sin(a[good])], axis=1)


def cloud_points(m):
    flat = m.height == 1 and m.header.frame_id.endswith('_optical_frame')
    if (m.height < 10 and not flat) or m.width < 10:
        raise ValueError("请使用有序深度点云，或光学坐标下的无序点云")
    fields = {f.name:f for f in m.fields}
    roi = (slice(int(.38*m.height), int(.62*m.height), 3),
           slice(int(.38*m.width), int(.62*m.width), 3))
    if flat:
        roi = (slice(None), slice(None))
    xyz = []
    for k in 'xyz':
        if k not in fields or fields[k].datatype != 7:
            raise ValueError("需要 FLOAT32 的 x,y,z 点云字段")
        view = np.ndarray((m.height,m.width), '>f4' if m.is_bigendian else '<f4',
                          buffer=m.data, offset=fields[k].offset,
                          strides=(m.row_step,m.point_step))
        xyz.append(view[roi].ravel())
    p = np.stack(xyz, axis=1).astype(float)
    if flat:
        z = p[:,2]
        p = p[(z > .1) & (abs(p[:,0]) < .13*z) & (abs(p[:,1]) < .10*z)]
        if len(p) < 120:
            raise ValueError("点云光轴附近可用点太少")
        p = p[::max(1,len(p)//1600)]
    ok = np.isfinite(p).all(axis=1) & (np.linalg.norm(p,axis=1) > .1)
    if ok.sum() < .65*len(p):
        raise ValueError("相机中央深度不足，检查工作距离、反光和遮挡")
    return p[ok]


def in_root(tf, points):
    q, t = tf.rotation, tf.translation
    v = np.array([q.x,q.y,q.z])
    if abs(v@v+q.w*q.w-1) > .001:
        raise ValueError("无效 TF 四元数")
    return points+2*np.cross(v, np.cross(v,points)+q.w*points)+[t.x,t.y,t.z]


def observe(a):
    import rclpy
    from rclpy.time import Time
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan, PointCloud2
    from tf2_ros import Buffer, TransformListener, TransformException
    rclpy.init(args=[])
    node = rclpy.create_node('c1_astra_board_observer')
    buf = Buffer()
    listener = TransformListener(buf, node)
    scans, clouds = [], []
    stamps = [0,0]
    frame = set()

    def receive(i, m):
        t = m.header.stamp.sec*10**9+m.header.stamp.nanosec
        if t <= stamps[i]:
            return
        stamps[i] = t
        if i == 0 and len(scans) < 8:
            if m.header.frame_id != a.laser:
                raise ValueError("实际雷达帧为 "+m.header.frame_id+"，请核对 --laser")
            scans.append(scan_points(m))
        elif i == 1 and len(clouds) < 8:
            frame.add(m.header.frame_id)
            clouds.append(cloud_points(m))

    try:
        node.create_subscription(LaserScan,a.scan,lambda m:receive(0,m),qos_profile_sensor_data)
        node.create_subscription(PointCloud2,a.cloud,lambda m:receive(1,m),qos_profile_sensor_data)
        end = time.monotonic()+15
        tr = None
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node,timeout_sec=.2)
            if len(scans) == len(clouds) == 8:
                if len(frame) != 1 or not next(iter(frame)):
                    raise ValueError("点云坐标系不稳定")
                try:
                    # Rigid driver-internal transform only, never use the unknown extrinsic.
                    tr = buf.lookup_transform(a.camera,next(iter(frame)),Time()).transform
                    break
                except TransformException:
                    pass
        if tr is None:
            raise ValueError(f"超时 scan={len(scans)} cloud={len(clouds)}，查话题和 {a.camera} 到 {frame} 的 TF")
        print(f"取样 {a.laser} 和 {next(iter(frame))}，点云已变换到 {a.camera}")
        for group, tol in [(scans,.015),(clouds,.018)]:
            centers = [np.median(np.linalg.norm(p,axis=1)) for p in group]
            if np.ptp(centers) > tol:
                raise ValueError("帧间距离变化过大，固定设备和板面后重试")
        n,d,_ = robust_fit(in_root(tr,np.vstack(clouds)),300,.024,.015)
        _,_,line = robust_fit(np.vstack(scans),80,.053,.02)
        return n,d,np.column_stack([line,np.zeros(len(line))])
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def residual(pose, obs):
    R,t = pose
    n,d,p = obs
    normal = R@n
    delta = p-t
    return delta@normal-d, np.column_stack([
        np.broadcast_to(-normal, p.shape), np.cross(normal, delta)])


def report(pose, obs, label):
    e,_ = residual(pose,obs)
    mm = e*1000
    print(f"{label}  有符号中位 {np.median(mm):+.1f} mm  绝对误差 P95 {np.percentile(abs(mm),95):.1f} mm")
    return np.percentile(abs(mm),95)


def solve(pose, observations):
    if len(observations) < 8:
        raise ValueError("至少要 8 个不同板姿，包含左右转和向前后倾斜")
    R,t = pose
    for step in range(25):
        rows = []
        for obs in observations:
            e,J = residual((R,t),obs)
            w = np.sqrt(np.minimum(1., .015/np.maximum(abs(e),1e-8))/len(e))
            rows.append(np.column_stack([J,-e])*w[:,None])
        A = np.vstack(rows)
        x,_,rank,s = np.linalg.lstsq(A[:,:6],A[:,6],rcond=1e-6)
        if rank < 6 or s[0]/s[-1] > 150:
            raise ValueError("约束不足。增加不同距离、左右斜放、上沿前后倾斜的板姿")
        if np.linalg.norm(x[3:]) > .4 or np.linalg.norm(x[:3]) > .30:
            raise ValueError("修正量过大，检查初值、板面与 TF 方向")
        R,t = rot(x[3:])@R,t+x[:3]
        if np.linalg.norm(x) < 1e-7:
            return R,t
    raise ValueError("未收敛，请复核板面数据与初始方向")


def show(pose, a):
    R,t = pose
    r,p,y = rpy(R)
    print('xyz (mm)',np.round(1000*t,2),'rpy (deg)',np.round(np.rad2deg([r,p,y]),3))
    print('ros2 run tf2_ros static_transform_publisher '
          f'--x {t[0]:.6f} --y {t[1]:.6f} --z {t[2]:.6f} '
          f'--roll {r:.7f} --pitch {p:.7f} --yaw {y:.7f} '
          f'--frame-id {a.laser} --child-frame-id {a.camera}')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('mode',choices=['init','sample','check','solve','show'])
    ap.add_argument('values',nargs='*',type=float,help='init only: x y z (mm) roll pitch yaw (degrees)')
    ap.add_argument('--folder',type=Path,default=Path('session'))
    ap.add_argument('--laser',default='laser')
    ap.add_argument('--camera',default='camera_link')
    ap.add_argument('--scan',default='/scan')
    ap.add_argument('--cloud',default='/camera/depth/points')
    a = ap.parse_args()
    init = a.folder/'initial.txt'
    if a.mode=='init':
        if len(a.values)!=6 or not np.isfinite(a.values).all():
            ap.error('init 需要 6 个实测数，单位 mm 和度')
        a.folder.mkdir(parents=True,exist_ok=True)
        with init.open('x',encoding='utf8') as f:
            print(a.laser,a.camera,*a.values,file=f)
    elif a.values:
        ap.error('只有 init 接收 6 个初值')
    if not init.exists():
        ap.error('请先用 init 建立本次标定初值')
    laser,camera,*values = init.read_text(encoding='utf8').split()
    if (laser,camera) != (a.laser,a.camera):
        ap.error('请保持本组采集坐标系一致')
    v = np.array(values,dtype=float)
    pose = rot(np.deg2rad(v[3:])),v[:3]/1000
    if a.mode in ('init','show'):
        show(pose,a)
    elif a.mode in ('sample','check'):
        obs = observe(a)
        if report(pose,obs,'初始外参') > 180:
            raise ValueError('误差超过 180 mm，检查两者是否看到同一块板、单位及轴向')
        from datetime import datetime
        path = a.folder/(a.mode+datetime.now().strftime('_%Y%m%d_%H%M%S_%f.npz'))
        np.savez(path,n=obs[0],d=obs[1],p=obs[2])
        print('保存',path)
    else:
        def load(kind):
            result = []
            for path in sorted(a.folder.glob(kind+'_*.npz')):
                with np.load(path,allow_pickle=False) as z:
                    result.append((z['n'],float(z['d']),z['p']))
            return result
        train,check = load('sample'),load('check')
        fit = solve(pose,train)
        print('拟合板姿数',len(train),'独立检查数',len(check))
        for i,o in enumerate(train):
            report(fit,o,f'拟合 {i+1}')
        before,after = [],[]
        for i,o in enumerate(check):
            before.append(report(pose,o,f'留出 {i+1} 初值'))
            after.append(report(fit,o,f'留出 {i+1} 拟合'))
        if len(check)<3 or np.median(after)>=np.median(before) or max(after) > 25:
            print('留出数据不足、没有改善或某组 P95 超过 25 mm。保留初值，复核采样。')
            return
        print('候选外参。先复核物理尺寸与独立误差，程序不会发布或修改 TF。')
        show(fit,a)


if __name__=='__main__':
    try:
        main()
    except FileExistsError:
        raise SystemExit('该目录已有初值，请用 show 查看，重新标定用 --folder 新目录')
    except ValueError as exc:
        raise SystemExit(str(exc))
