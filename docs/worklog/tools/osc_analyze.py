# -*- coding: utf-8 -*-
"""通用：某 mlog 输出目录的振荡频率/包络分析。
用法: python osc_analyze.py <out_dir> <t0_s> <t1_s> [bins]
"""
import csv, math, sys
from pathlib import Path

OUT = Path(sys.argv[1])
T0, T1 = float(sys.argv[2]), float(sys.argv[3])
BINS = float(sys.argv[4]) if len(sys.argv) > 4 else 0.1

def load(name):
    with open(OUT / name, newline='') as f:
        rows = list(csv.reader(f))
    hdr = rows[0]
    out = []
    for r in rows[1:]:
        try:
            out.append([float(x) for x in r])
        except ValueError:
            continue
    return hdr, out

hdr, imu = load('mlog_msg_8_IMU.csv')
MI = {c: i for i, c in enumerate(hdr)}

def seg(ax):
    return [(r[MI['timestamp']]/1000, r[MI[ax]]) for r in imu
            if T0 <= r[MI['timestamp']]/1000 <= T1]

def peak_freq(s):
    ts = [p[0]-s[0][0] for p in s]
    ys = [p[1] for p in s]
    fs = len(ys)/(ts[-1]-ts[0])
    mean = sum(ys)/len(ys)
    w = [0.5-0.5*math.cos(2*math.pi*i/(len(ys)-1)) for i in range(len(ys))]
    x = [(y-mean)*wi for y,wi in zip(ys,w)]
    N = len(x)
    best_f, best_p = 0, -1
    for k in range(int(1*N/fs), int(20*N/fs)+1):
        re = sum(x[n]*math.cos(2*math.pi*k*n/N) for n in range(N))
        im = sum(x[n]*math.sin(2*math.pi*k*n/N) for n in range(N))
        p = re*re+im*im
        if p > best_p:
            best_p, best_f = p, k*fs/N
    return best_f, fs

print('window: %.2f-%.2f s' % (T0, T1))
for ax in ('gyr_x', 'gyr_y', 'gyr_z'):
    s = seg(ax)
    f, _ = peak_freq(s)
    print('%s: dom=%.2f Hz  peak=%.2f rad/s  rms=%.2f' % (
        ax, f, max(abs(y) for _, y in s),
        math.sqrt(sum(y*y for _, y in s)/len(s))))

print('\nbins (%.1fs):' % BINS)
s = seg('gyr_x')
bins = {}
for t, y in s:
    bins.setdefault(int(t/BINS), []).append(y)
for b in sorted(bins):
    v = bins[b]
    print('t=%.2f  gyr_x [%+.2f %+.2f]  pk=%.2f' % (
        b*BINS, min(v), max(v), max(abs(x) for x in v)))
