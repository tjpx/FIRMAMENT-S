# -*- coding: utf-8 -*-
"""通用 mlog 参数/时间线/守卫效果/振荡分析。"""
import csv, math, sys, struct
from pathlib import Path

BIN = Path(sys.argv[1]) if len(sys.argv) > 1 else Path('.analysis/mlog3.bin')
CASE = sys.argv[2] if len(sys.argv) > 2 else 'mlog3_out'
OUT = Path('.analysis') / CASE

# ---------- params from header ----------
data = BIN.read_bytes()
off = 0
version, ts, max_name_len, max_desc_len, max_model_len = struct.unpack_from("<HIHHH", data, off)
off += struct.calcsize("<HIHHH") + max_desc_len + max_model_len
num_bus = data[off]; off += 1
for _ in range(num_bus):
    off += max_name_len
    off += 1
    nelem = data[off]; off += 1
    off += nelem * (max_name_len + 4)
num_group = data[off]; off += 1
TSize = {0:1,1:1,2:2,3:2,4:4,5:4,6:4,7:8}
TName = {0:"i8",1:"u8",2:"i16",3:"u16",4:"i32",5:"u32",6:"f32",7:"f64"}
groups = {}
for g in range(num_group):
    gname = data[off:off+max_name_len].split(b"\0")[0].decode(errors="ignore")
    off += max_name_len
    pnum = struct.unpack_from("<I", data, off)[0]; off += 4
    groups[gname] = []
    for k in range(pnum):
        pn = data[off:off+max_name_len].split(b"\0")[0].decode(errors="ignore")
        off += max_name_len
        ptype = data[off]; off += 1
        sz = TSize.get(ptype, 0)
        fmt = {0:"<b",1:"<B",2:"<h",3:"<H",4:"<i",5:"<I",6:"<f",7:"<d"}.get(ptype)
        v = struct.unpack_from(fmt, data, off)[0]; off += sz
        groups[gname].append((pn, TName.get(ptype, "?"), v))

print('=== params of interest ===')
keys = ('MC_ROLLRATE_P','MC_PITCHRATE_P','MC_ROLLRATE_I','MC_PITCHRATE_I','MC_ROLLRATE_D',
        'MC_RATE_I_MIN','MC_RATE_I_MAX','MC_RATE_D_MIN','MC_RATE_D_MAX','MC_HOVER_THRO',
        'MC_SAFE_COL_LIMIT_EN','MC_SAFE_MOTOR_STOP_EN','MC_LAND_LOCK_THRO','MC_LOST_RETURN_EN',
        'AIRFRAME','MC_RATE_XY_LIM')
for gname, params in groups.items():
    for pn, tn, v in params:
        if pn in keys:
            print('%-12s %-4s %s = %s' % (gname, tn, pn, v))

def load(name):
    p = OUT / name
    if not p.exists():
        return [], []
    with open(p, newline='') as f:
        rows = list(csv.reader(f))
    hdr = rows[0]
    out = []
    for r in rows[1:]:
        try:
            out.append([float(x) for x in r])
        except ValueError:
            continue
    return hdr, out

hdr_fms, fms = load('mlog_msg_9_FMS_Out.csv')
hdr_ctrl, ctrl = load('mlog_msg_14_Control_Out.csv')
hdr_pilot, pilot = load('mlog_msg_13_Pilot_Cmd.csv')
hdr_ins, ins = load('mlog_msg_0_INS_Out.csv')
hdr_imu, imu = load('mlog_msg_8_IMU.csv')

FI = {c: i for i, c in enumerate(hdr_fms)}
CI = {c: i for i, c in enumerate(hdr_ctrl)}
PI = {c: i for i, c in enumerate(hdr_pilot)}
II = {c: i for i, c in enumerate(hdr_ins)}
MI = {c: i for i, c in enumerate(hdr_imu)}

print('\n=== mode/status timeline ===')
prev = None
for r in fms:
    cur = (int(r[FI['status']]), int(r[FI['state']]), int(r[FI['ctrl_mode']]), int(r[FI['mode']]))
    if cur != prev:
        print('t=%7.2f status=%d state=%d ctrl_mode=%d mode=%d thr=%.0f' % (
            r[FI['timestamp']]/1000, *cur, r[FI['throttle_cmd']]))
        prev = cur

print('\n=== throttle vs motors (10Hz) ===')
for r_f, r_c in zip(fms, ctrl):
    t = r_f[FI['timestamp']]
    thr = r_f[FI['throttle_cmd']]
    m = [r_c[CI['actuator_cmd[%d]' % i]] for i in range(4)]
    mean = sum(m)/4
    print('t=%6.2f thr=%4.0f motors=[%4.0f %4.0f %4.0f %4.0f] mean=%5.0f off=%+5.0f' % (
        t/1000, thr, m[0], m[1], m[2], m[3], mean, mean-thr))

print('\n=== pilot ===')
prev = None
for r in pilot:
    cur = (int(r[PI['mode']]), int(r[PI['cmd_1']]))
    if cur != prev:
        print('t=%6.2f mode=%d cmd_1=%d stick_thr=%.2f roll=%.2f pitch=%.2f yaw=%.2f' % (
            r[PI['timestamp']]/1000, *cur, r[PI['stick_throttle']], r[PI['stick_roll']],
            r[PI['stick_pitch']], r[PI['stick_yaw']]))
        prev = cur

print('\n=== INS (10Hz) ===')
for r in ins[::2]:
    print('t=%6.2f phi=%6.1f theta=%6.1f p=%6.2f q=%6.2f r=%6.2f vd=%6.2f h=%.2f' % (
        r[II['timestamp']]/1000, math.degrees(r[II['phi']]), math.degrees(r[II['theta']]),
        r[II['p']], r[II['q']], r[II['r']], r[II['vd']], r[II['h_R']]))

# gyro stats per 100ms
print('\n=== gyro min/max per 100ms ===')
bins = {}
for r in imu:
    t = r[MI['timestamp']]
    b = int(t // 100)
    for ax in ('gyr_x','gyr_y','gyr_z'):
        k = (b, ax)
        v = r[MI[ax]]
        if k not in bins: bins[k] = [v, v]
        bins[k][0] = min(bins[k][0], v); bins[k][1] = max(bins[k][1], v)
for b in sorted({k[0] for k in bins}):
    print('%6.2f  ' % (b/10) + '  '.join('%s [%+.2f %+.2f]' % (ax, bins[(b,ax)][0], bins[(b,ax)][1]) for ax in ('gyr_x','gyr_y','gyr_z')))
