#!/usr/bin/env python3
"""ros2 bag kayitlarini egitim tablosuna (CSV) cevirir.

Her DVL olcumu bir satirdir. Girdiler yalnizca o ana kadar gelen olcumlerden
hesaplanir (gelecege bakilmaz), yani arac uzerinde de ayni sekilde uretilebilir.

Eksenler base_link, FLU: x ileri, y sol, z yukari. DVL hizi (FRD) FLU'ya
cevrilir ve DVL'nin montaj yeri icin duzeltilir: v_base = v_dvl - w x r.

Kullanim: ros2 run auv_dvl_learning bag_to_csv ~/dvl_data/kayit1 [~/dvl_data/kayit2 ...]
"""

import argparse
import bisect
import csv
import math
import os

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

IMU = '/imu0'
DVL = '/waterlinked_dvl_driver/velocity_report'
PWM = '/thrusters/pwm'
BAT = '/battery/status'
DEPTH = '/sim/depth/pose'
TRUTH = '/odom'
NEEDED = (IMU, DVL, PWM, BAT, DEPTH)

COLUMNS = (['t', 'dt', 'ax', 'ay', 'az', 'gx', 'gy', 'gz', 'roll', 'pitch']
           + [f'pwm{i}' for i in range(1, 9)]
           + ['voltage', 'current', 'z', 'z_rate', 'altitude', 'valid',
              'u', 'v', 'w', 'u_true', 'v_true', 'w_true', 'yaw'])


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()
             if t.name in NEEDED + (TRUTH,)}
    data = {name: [] for name in NEEDED + (TRUTH,)}
    while reader.has_next():
        name, raw, _ = reader.read_next()
        if name in types:
            m = deserialize_message(raw, types[name])
            data[name].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m))
    for rows in data.values():
        rows.sort(key=lambda r: r[0])
    return data


class Series:
    """Zaman sirali (t, deger listesi)."""

    def __init__(self, rows, extract):
        self.t = [r[0] for r in rows]
        self.v = [extract(r[1]) for r in rows]

    def last(self, t, max_age):
        i = bisect.bisect_right(self.t, t) - 1
        return self.v[i] if i >= 0 and t - self.t[i] <= max_age else None

    def mean(self, t0, t1, max_age=0.3):
        """(t0, t1] ortalamasi; aralik bossa t1'den onceki son deger."""
        a, b = bisect.bisect_right(self.t, t0), bisect.bisect_right(self.t, t1)
        if a == b:
            return self.last(t1, max_age)
        return [sum(col) / (b - a) for col in zip(*self.v[a:b])]

    def slope(self, t0, t1):
        """(t0, t1] araligina uydurulan dogrunun egimi."""
        a, b = bisect.bisect_right(self.t, t0), bisect.bisect_right(self.t, t1)
        if b - a < 3:
            return 0.0
        ts, vs = self.t[a:b], [v[0] for v in self.v[a:b]]
        tm, vm = sum(ts) / len(ts), sum(vs) / len(vs)
        den = sum((q - tm) ** 2 for q in ts)
        return sum((q - tm) * (v - vm) for q, v in zip(ts, vs)) / den if den > 0 else 0.0


def imu_values(m):
    a, g, q = m.linear_acceleration, m.angular_velocity, m.orientation
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x ** 2 + q.y ** 2))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return [a.x, a.y, a.z, g.x, g.y, g.z, roll, pitch]



def imu_yaw(m):
    q = m.orientation
    return [math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))]


def convert(path, out_dir, dvl_offset, min_depth):
    data = read_bag(path)
    missing = [n for n in NEEDED if not data[n]]
    if missing:
        print(f'{path}: ATLANDI, veri yok: {", ".join(missing)}')
        return

    imu = Series(data[IMU], imu_values)
    yaw = Series(data[IMU], imu_yaw)
    # Arm edilmeden once ArduSub 0 gonderebilir; durgun deger 1500'dur.
    pwm = Series(data[PWM], lambda m: [v if v > 0 else 1500.0 for v in m.position[:8]])
    bat = Series(data[BAT], lambda m: [m.voltage, m.current])
    dep = Series(data[DEPTH], lambda m: [m.pose.pose.position.z])
    tru = Series(data[TRUTH], lambda m: [m.twist.twist.linear.x, m.twist.twist.linear.y,
                                         m.twist.twist.linear.z])
    rx, ry, rz = dvl_offset
    rows, prev, tilted = [], None, 0
    for t, m in data[DVL]:
        t0, prev = prev, t
        if t0 is None or not 0.0 < t - t0 < 1.0:
            continue
        i, p, b, z = imu.mean(t0, t), pwm.mean(t0, t), bat.last(t, 1.0), dep.mean(t0, t)
        if None in (i, p, b, z) or z[0] > -min_depth:
            continue
        if math.cos(i[6]) * math.cos(i[7]) < 0.7:   # ~45 dereceden fazla yatik
            tilted += 1
            continue
        gx, gy, gz = i[3:6]
        u = m.velocity.x - (gy * rz - gz * ry)      # FRD -> FLU: y ve z ters
        v = -m.velocity.y - (gz * rx - gx * rz)
        w = -m.velocity.z - (gx * ry - gy * rx)
        valid = bool(m.beam_velocities_valid) and all(map(math.isfinite, (u, v, w)))
        rows.append([t, t - t0, *i, *p, *b, z[0], dep.slope(t - 0.5, t), m.altitude,
                     int(valid), *((u, v, w) if valid else ('', '', '')),
                     *(tru.last(t, 0.1) or ('', '', '')), (yaw.last(t, 0.1) or [''])[0]])

    name = os.path.basename(os.path.normpath(path))
    out = os.path.join(out_dir or os.path.dirname(os.path.normpath(path)), name + '.csv')
    with open(out, 'w', newline='') as f:
        wr = csv.writer(f)
        wr.writerow(COLUMNS)
        wr.writerows([f'{c:.6f}' if isinstance(c, float) else c for c in r] for r in rows)

    good = [r for r in rows if r[COLUMNS.index('valid')]]
    print(f'{out}\n  {len(rows)} satir, {sum(r[1] for r in rows) / 60:.1f} dk, '
          f'gecerli DVL %{100 * len(good) / max(len(rows), 1):.0f}')
    if tilted > 0.02 * (len(rows) + tilted):
        print(f'  UYARI: {tilted} satirda arac devrikti (atildi). Bu kaydi kullanmayin.')
    if not good:
        return
    volts = [r[COLUMNS.index('voltage')] for r in good]
    print(f'  gerilim {min(volts):.1f} .. {max(volts):.1f} V')
    for ax in 'uvw':
        k, kt = COLUMNS.index(ax), COLUMNS.index(ax + '_true')
        vals = [r[k] for r in good]
        text = f'  {ax}: {min(vals):+.2f} .. {max(vals):+.2f} m/s'
        diff = [r[k] - r[kt] for r in good if r[kt] != '']
        if diff:
            text += f', Gazebo ile fark (RMS) {math.sqrt(sum(d * d for d in diff) / len(diff)):.3f}'
        print(text)


def main():
    ap = argparse.ArgumentParser(description='ros2 bag -> egitim CSV')
    ap.add_argument('bags', nargs='+')
    ap.add_argument('-o', '--out', default='', help='cikti klasoru (varsayilan: bag yani)')
    ap.add_argument('--dvl-offset', nargs=3, type=float, default=[0.0, 0.0, -0.111],
                    metavar=('X', 'Y', 'Z'), help='base_link icinde DVL yeri [m]')
    ap.add_argument('--min-depth', type=float, default=0.3, help='bundan sig satirlari at [m]')
    a = ap.parse_args()
    for b in a.bags:
        convert(os.path.expanduser(b), os.path.expanduser(a.out), a.dvl_offset, a.min_depth)


if __name__ == '__main__':
    main()
