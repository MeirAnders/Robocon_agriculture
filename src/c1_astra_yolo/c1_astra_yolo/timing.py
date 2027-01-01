"""One-to-one, bounded, approximate pairing. All stamp arithmetic uses integers."""
from collections import Counter, deque
from dataclasses import dataclass
import math
from statistics import median

MS = 1_000_000
SECOND = 1_000_000_000


def ns(stamp):
    return int(stamp.sec) * SECOND + int(stamp.nanosec)


def scan_midpoint(scan):
    start = ns(scan.header.stamp)
    count = len(scan.ranges)
    span = scan.time_increment * (count - 1)
    if not (math.isfinite(span) and span > 0):
        span = scan.scan_time
    if start <= 0 or count < 2 or not math.isfinite(span) or not (0 < span <= 0.5):
        raise ValueError('BAD_SCAN_TIME')
    return start + round(span * SECOND / 2)


@dataclass
class Record:
    stamp: int
    arrival: int  # monotonic
    msg: object


@dataclass
class Match:
    scan: Record
    rgb: Record
    depth: Record

    @property
    def offsets_ms(self):
        return (abs(self.scan.stamp - self.rgb.stamp) / MS,
                abs(self.depth.stamp - self.rgb.stamp) / MS)

    def age_error(self, now, wall, max_ms):
        records = (self.scan, self.rgb, self.depth)
        if any(r.stamp - now > 20 * MS for r in records):
            return 'CLOCK_FUTURE'
        if any(max(now - r.stamp, wall - r.arrival) > max_ms * MS for r in records):
            return 'STALE'
        return ''


class Pairer:
    def __init__(self, scan_rgb_ms, rgb_depth_ms, wait_ms):
        self.a = round(scan_rgb_ms * MS)
        self.b = round(rgb_depth_ms * MS)
        self.wait = round(wait_ms * MS)
        self.buffers = {k: deque(maxlen=20 if k != 'scan' else 5)
                        for k in ('scan', 'rgb', 'depth')}
        self.used = dict.fromkeys(self.buffers, 0)
        self.count = Counter()
        self.last_input = {}
        self.last_problem = 'WAIT_INPUT'
        self.recent = deque(maxlen=100)
        self.nearest_ms = None
        self.signed_nearest_ms = None

    def add(self, key, stamp, arrival, msg):
        self.count[key] += 1
        if stamp <= self.used[key] or stamp <= 0:
            self.count['bad_or_old'] += 1
            self.last_problem = 'OLD_STAMP'
            return
        q = self.buffers[key]
        if any(e.stamp == stamp for e in q):
            self.count['duplicate'] += 1
            return
        if len(q) == q.maxlen:
            self.count['overflow_' + key] += 1
        q.append(Record(stamp, arrival, msg))
        self.last_input[key] = arrival

    def pop(self, wall):
        scans, rgb, depths = (self.buffers[k] for k in ('scan', 'rgb', 'depth'))
        # Allow late images. Under load discard all but the newest ready scan.
        ready = [s for s in scans if wall - s.arrival >= self.wait]
        if not ready:
            return None, ''
        scan = max(ready, key=lambda s: s.stamp)
        pending = [s for s in scans if s.stamp > scan.stamp]
        self.count['superseded'] += len(scans) - len(pending) - 1
        scans.clear()
        scans.extend(pending)
        self.used['scan'] = scan.stamp
        best = None
        best_cost = None
        nearest = None
        for c in rgb:
            dx = abs(c.stamp - scan.stamp)
            for d in depths:
                dy = abs(d.stamp - c.stamp)
                cost = (max(dx / self.a, dy / self.b), dx + dy)
                if nearest is None or cost < nearest[0]:
                    nearest = (cost, scan.stamp - c.stamp, c.stamp - d.stamp)
                if dx <= self.a and dy <= self.b and (best is None or cost < best_cost):
                    best, best_cost = Match(scan, c, d), cost
        self.signed_nearest_ms = (None if nearest is None else
                                  [round(v / MS, 2) for v in nearest[1:]])
        self.nearest_ms = (None if nearest is None else
                           [abs(x) for x in self.signed_nearest_ms])
        if best is None:
            reason = 'NO_RGB' if not rgb else 'NO_DEPTH' if not depths else 'OUT_OF_SYNC'
            self.count[reason] += 1
            self.last_problem = reason
            return None, reason
        for key in ('rgb', 'depth'):
            stamp = getattr(best, key).stamp
            self.used[key] = stamp
            q = self.buffers[key]
            pending = [r for r in q if r.stamp > stamp]
            q.clear()
            q.extend(pending)
        self.count['paired'] += 1
        self.recent.append(best.offsets_ms)
        self.last_problem = ''
        return best, ''

    def stats(self, wall):
        ages = {key: round((wall - v) / MS, 1) for key, v in self.last_input.items()}
        p95 = [round(sorted(col)[math.ceil(0.95 * len(col)) - 1], 2)
               for col in zip(*self.recent)]
        counts = dict(self.count)
        counts.setdefault('paired', 0)
        return dict(counts=counts, last_rx_ms=ages, nearest_ms=self.nearest_ms,
                    signed_nearest_ms=self.signed_nearest_ms,
                    paired_p95_ms=p95, last_sync_problem=self.last_problem)


class ClockReport:
    """Receipt ROS time minus stamp. Never rewrite stamps or correct measured data."""
    def __init__(self):
        self.windows = {name: deque(maxlen=60) for name in ('scan','rgb','depth')}
        self.header_age = {}
        self.prev = {}
        self.nonincreasing = Counter()
        self.invalid = Counter()
        self.offset = None

    def observe(self, key, raw_ns, stamp_ns, rx_ros_ns):
        if raw_ns <= 0 or stamp_ns <= 0 or rx_ros_ns <= 0:
            self.invalid[key] += 1
            return
        if key in self.prev and raw_ns <= self.prev[key]:
            self.nonincreasing[key] += 1
        self.prev[key] = raw_ns
        self.header_age[key] = round((rx_ros_ns - raw_ns)/MS, 2)
        self.windows[key].append((rx_ros_ns - stamp_ns)/MS)
        if key == 'scan':
            self.offset = round((stamp_ns - raw_ns)/MS, 2)

    def stats(self):
        return dict(header_age_ms=self.header_age.copy(),
                    scan_midpoint_offset_ms=self.offset,
                    stamp_age_ms={k: round(v[-1], 2) for k, v in self.windows.items() if v},
                    stamp_age_p50_ms={k: round(median(v), 2) for k, v in self.windows.items() if v},
                    nonincreasing_stamps=dict(self.nonincreasing),
                    invalid_stamps=dict(self.invalid))
